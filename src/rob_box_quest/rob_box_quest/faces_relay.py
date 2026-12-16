"""Лица для экрана «ЛИЦА» на мостике (ADR-0135, #6033): список и снимки у владельца лиц ``/perception/people``.

Владелец данных — ``FaceStore`` на Vision Pi (``vision_face_node``, служба ``People.srv`` — та же, что у пульта
Telegram). Консоль площадки спрашивает ``OP_LIST`` (сегодня, все или без имени — страницами по 30, #6051) и
``OP_PHOTO`` (лучший снимок лица), ``OP_SIMILAR`` без коллажа (кнопка «ПОХОЖИЕ»), а склейку дублей ``OP_MERGE``
передаёт, когда оператор подтвердил её на экране («ОДИН ЧЕЛОВЕК», #6051). Ответы уходят шлему событиями ``face_list`` /
``face_photo`` / ``face_similar`` / ``face_merge``. Служба стоит в
белом списке шлюза робота (``docker/main/config/site_gateway/whitelist.yaml``): без строки там вызов с площадки ответа
не получает.

Вызов не держит цикл сервера: обработчик команды (``server/faces_cmd.py``) зовёт :meth:`FacesRelay.request_list`,
:meth:`FacesRelay.request_photo` или :meth:`FacesRelay.request_merge` и сразу возвращается; ответ приходит в поток ROS и
уходит шлему через ``reply``. На запрос ровно один ответ — что раньше: ответ службы или срок :data:`CALL_TIMEOUT_S`
(у склейки — :data:`MERGE_TIMEOUT_S`; ``reason: "timeout"``).

Отдельный класс, а не методы ``QuestNode``: класс-бюджет ADR-0145.
"""

from __future__ import annotations

import base64
import json
import re
import threading
import time
from typing import Any, Callable, Optional

#: Операции ``People.srv`` (зеркало констант .srv: модуль грузится и без ROS-типов).
OP_LIST = 0
OP_PHOTO = 1
OP_SIMILAR = 3
OP_MERGE = 4
#: ``OP_SIMILAR`` с этим фильтром — только кандидаты, без коллажа (``people_service.SIMILAR_LIST_ONLY``).
SIMILAR_LIST_ONLY = "list"
#: Фильтры списка: экран листает «сегодня» и «вся база»; «без имени» — список, который открыл ТАРС (``people_list``).
FILTERS = ("today", "all", "unnamed")
#: Страница владельца — код в фильтре ``<фильтр>@<смещение>`` (``people_service.split_page``, #6051), ``.srv`` тот же.
PAGE_SEPARATOR = "@"
#: Смещение страницы не больше: шесть цифр, как принимает владелец.
OFFSET_MAX = 999_999
#: Источников склейки за раз не больше (``face_merge.MERGE_MAX`` у владельца): цель и до 12 записей.
MERGE_SOURCES_MAX = 12
#: Срок ответа службы, с: дольше — шлему «timeout» (служба на роботе молчит или её нет в белом списке шлюза).
CALL_TIMEOUT_S = 8.0
#: Срок ответа на склейку, с: владелец сначала копирует записи в бэкап на SD-карте Vision Pi.
MERGE_TIMEOUT_S = 20.0
#: Вызовов в полёте не больше: шлем листает страницы со снимками, а служба на роботе одна.
MAX_IN_FLIGHT = 4
#: Снимок для экрана не шире, px: ячейка сетки уже 300 px — меньше байт по Wi-Fi и меньше заливка в шлеме.
PHOTO_MAX_WIDTH = 256
#: Id лица: 8 и больше шестнадцатеричных знаков (как у владельца, ``people_service._ID_RE``).
_ID_RE = re.compile(r"[0-9a-f][0-9a-f-]{7,35}")

Reply = Callable[[dict], None]


def _now_ms() -> int:
    return int(time.time() * 1000)


def _int(value: Any) -> Optional[int]:
    """Целое из JSON владельца; ``bool`` и прочее — ``None``."""
    return value if isinstance(value, int) and not isinstance(value, bool) else None


def face_list_event(ok: bool, reason: str, data: Any, flt: str, offset: int = 0) -> dict:
    """Событие ``face_list`` по ответу ``OP_LIST``; ``data`` — разобранный ``data_json`` владельца.

    ``offset`` — смещение запроса: шлем по нему понимает, к какой странице ответ (в том числе отказ).
    """
    event: dict = {"type": "face_list", "ok": bool(ok), "filter": flt, "people": [], "offset": offset,
                   "ts_ms": _now_ms()}
    if not ok:
        event["reason"] = reason or "unknown"
        return event
    payload = data if isinstance(data, dict) else {}
    people = payload.get("people")
    event["people"] = [row for row in people if isinstance(row, dict)] if isinstance(people, list) else []
    for key in ("total", "shown", "offset"):
        value = _int(payload.get(key))
        if value is not None:
            event[key] = value
    return event


def face_merge_event(target_id: str, ok: bool, reason: str, data: Any) -> dict:
    """Событие ``face_merge`` по ответу ``OP_MERGE``: сколько влилось, имя цели, id влитых — или отказ."""
    event: dict = {"type": "face_merge", "ok": bool(ok), "target_id": target_id, "ts_ms": _now_ms()}
    if not ok:
        event["reason"] = reason or "merge_failed"
        return event
    payload = data if isinstance(data, dict) else {}
    merged = _int(payload.get("merged"))
    if merged is not None:
        event["merged"] = merged
    name = payload.get("name")
    if isinstance(name, str) and name:
        event["name"] = name
    ids = payload.get("merged_ids")
    if isinstance(ids, list):
        event["merged_ids"] = [item for item in ids if isinstance(item, str)]
    return event


def face_similar_event(person_id: str, ok: bool, reason: str, data: Any) -> dict:
    """Событие ``face_similar`` по ответу ``OP_SIMILAR``: кандидаты на склейку (строки владельца) или отказ."""
    event: dict = {"type": "face_similar", "ok": bool(ok), "person_id": person_id, "candidates": [],
                   "ts_ms": _now_ms()}
    if not ok:
        event["reason"] = reason or "unknown"
        return event
    payload = data if isinstance(data, dict) else {}
    name = payload.get("name")
    if isinstance(name, str) and name:
        event["name"] = name
    candidates = payload.get("candidates")
    if isinstance(candidates, list):
        event["candidates"] = [row for row in candidates if isinstance(row, dict) and isinstance(row.get("id"), str)]
    return event


def merge_refusal(target_id: str, source_ids: Any) -> str:
    """Причина отказа склейки до вызова службы (пусто — форма годится): id как у владельца, без дублей и цели."""
    if not _ID_RE.fullmatch(target_id):
        return "bad_id"
    if not isinstance(source_ids, list) or not 0 < len(source_ids) <= MERGE_SOURCES_MAX:
        return "bad_ids"
    if not all(isinstance(item, str) and _ID_RE.fullmatch(item) for item in source_ids):
        return "bad_ids"
    if len(set(source_ids)) != len(source_ids):
        return "bad_ids"
    return "same_person" if target_id in source_ids else ""


def _clean_id(value: Any) -> str:
    return str(value or "").strip().lower() if isinstance(value, str) else ""


def face_photo_event(person_id: str, ok: bool, reason: str, data: Any, jpeg: bytes) -> dict:
    """Событие ``face_photo``: снимок лица base64 (JPEG) или отказ с причиной владельца."""
    event: dict = {"type": "face_photo", "ok": bool(ok and jpeg), "person_id": person_id, "ts_ms": _now_ms()}
    if not event["ok"]:
        event["reason"] = reason or "no_snapshot"
        return event
    name = data.get("name") if isinstance(data, dict) else None
    if isinstance(name, str) and name:
        event["name"] = name
    event["jpeg_b64"] = base64.b64encode(jpeg).decode("ascii")
    return event


def _data(response: Any) -> Any:
    """``data_json`` ответа службы; битый — ``None``."""
    try:
        return json.loads(getattr(response, "data_json", "") or "{}")
    except (TypeError, ValueError):
        return None


def _shrink_photo(jpeg: bytes) -> bytes:
    """Снимок не шире :data:`PHOTO_MAX_WIDTH` (cv2 консоли); не вышло — как есть."""
    if not jpeg:
        return jpeg
    try:
        from .server.stream_size import JpegResizer  # noqa: PLC0415 — cv2 грузится только при первом снимке

        return JpegResizer().resize(jpeg, PHOTO_MAX_WIDTH).payload
    except Exception:  # noqa: BLE001 — снимок без уменьшения лучше, чем без снимка
        return jpeg


def _people_type() -> Any:
    """Тип ``People.srv``; в образе без пакета сообщений — ``None`` (экран честно скажет «нет службы»)."""
    try:
        from rob_box_perception_msgs.srv import People  # noqa: PLC0415

        return People
    except ImportError:
        return None


class FacesRelay:
    """Вызовы ``/perception/people`` для шлема: список и снимок; один ответ на запрос, срок, предел вызовов."""

    def __init__(
        self,
        node: Any,
        *,
        people_type: Any = None,
        shrink: Callable[[bytes], bytes] = _shrink_photo,
        timer: Callable[..., Any] = threading.Timer,
    ) -> None:
        self._people = people_type if people_type is not None else _people_type()
        # Имя службы — строкой в вызове: тест белого списка шлюза (tests/unit/docker/test_site_gateway.py) ищет её так.
        self._client: Optional[Any] = (
            node.create_client(self._people, "/perception/people") if self._people is not None else None
        )
        self._shrink = shrink
        self._timer = timer
        self._lock = threading.Lock()
        self._in_flight = 0
        # Склейка меняет базу лиц: строка в журнале узла — кто что склеил и чем кончилось (журнал консоли площадки).
        self._logger = node.get_logger() if hasattr(node, "get_logger") else None

    def request_list(self, flt: str, reply: Reply, offset: int = 0) -> None:
        """``OP_LIST`` с фильтром из :data:`FILTERS`, страница с ``offset`` (у владельца ``all@30``) → ``face_list``."""
        if flt not in FILTERS:
            reply(face_list_event(False, "bad_filter", None, flt, 0))
            return
        if _int(offset) is None or not 0 <= offset <= OFFSET_MAX:
            reply(face_list_event(False, "bad_offset", None, flt, 0))
            return
        owner_filter = f"{flt}{PAGE_SEPARATOR}{offset}" if offset else flt
        self._call(
            {"op": OP_LIST, "filter": owner_filter},
            lambda response: face_list_event(response.ok, response.reason, _data(response), flt, offset),
            lambda reason: face_list_event(False, reason, None, flt, offset),
            reply,
        )

    def request_similar(self, person_id: Any, reply: Reply) -> None:
        """``OP_SIMILAR`` без коллажа по id лица → ``face_similar`` (кнопка «ПОХОЖИЕ» экрана «ЛИЦА»)."""
        pid = _clean_id(person_id)
        if not _ID_RE.fullmatch(pid):
            reply(face_similar_event(pid, False, "bad_id", None))
            return
        self._call(
            {"op": OP_SIMILAR, "person_id": pid, "filter": SIMILAR_LIST_ONLY},
            lambda response: face_similar_event(pid, response.ok, response.reason, _data(response)),
            lambda reason: face_similar_event(pid, False, reason, None),
            reply,
        )

    def request_merge(self, target_id: Any, source_ids: Any, reply: Reply) -> None:
        """``OP_MERGE``: ``source_ids`` вливаются в ``target_id`` → ``face_merge``.

        Цель — в ``person_id``, источники — через запятую в ``filter`` (так принимает владелец, ``.srv`` не меняли).
        Склейку подтвердил оператор на экране «ЛИЦА»; здесь — только форма запроса. Бэкап записей делает владелец.
        """
        target = _clean_id(target_id)
        sources = [_clean_id(item) for item in source_ids] if isinstance(source_ids, list) else source_ids
        refusal = merge_refusal(target, sources)
        if refusal:
            reply(face_merge_event(target, False, refusal, None))
            return
        self._note(f"quest: face_merge {target} <- {','.join(sources)}")

        def answered(event: dict) -> None:
            outcome = f"merged={event.get('merged')}" if event["ok"] else f"refused={event.get('reason')}"
            self._note(f"quest: face_merge {target}: {outcome}")
            reply(event)

        self._call(
            {"op": OP_MERGE, "person_id": target, "filter": ",".join(sources)},
            lambda response: face_merge_event(target, response.ok, response.reason, _data(response)),
            lambda reason: face_merge_event(target, False, reason, None),
            answered,
            timeout_s=MERGE_TIMEOUT_S,
        )

    def _note(self, line: str) -> None:
        if self._logger is not None:
            self._logger.info(line)

    def request_photo(self, person_id: str, reply: Reply) -> None:
        """``OP_PHOTO`` по id лица → ``face_photo`` (снимок уменьшен до :data:`PHOTO_MAX_WIDTH`)."""
        pid = str(person_id or "").strip().lower()
        if not _ID_RE.fullmatch(pid):
            reply(face_photo_event(pid, False, "bad_id", None, b""))
            return
        self._call(
            {"op": OP_PHOTO, "person_id": pid},
            lambda response: face_photo_event(
                pid, response.ok, response.reason, _data(response), self._shrink(bytes(response.jpeg))
            ),
            lambda reason: face_photo_event(pid, False, reason, None, b""),
            reply,
        )

    def _take_slot(self) -> bool:
        with self._lock:
            if self._in_flight >= MAX_IN_FLIGHT:
                return False
            self._in_flight += 1
            return True

    def _call(
        self,
        fields: dict,
        on_response: Callable[[Any], dict],
        on_failure: Callable[[str], dict],
        reply: Reply,
        timeout_s: float = CALL_TIMEOUT_S,
    ) -> None:
        if self._client is None:
            reply(on_failure("unavailable"))
            return
        if not self._take_slot():
            reply(on_failure("busy"))
            return
        answered = threading.Event()

        def finish(event: dict) -> bool:
            with self._lock:
                if answered.is_set():
                    return False
                answered.set()
                self._in_flight -= 1
            reply(event)
            return True

        future = self._client.call_async(self._people.Request(**fields))

        def expire() -> None:
            if finish(on_failure("timeout")):
                forget = getattr(self._client, "remove_pending_request", None)
                if forget is not None:
                    forget(future)

        timer = self._timer(timeout_s, expire)
        timer.daemon = True
        timer.start()

        def done(completed: Any) -> None:
            timer.cancel()
            try:
                response = completed.result()
            except Exception:  # noqa: BLE001 — сбой вызова = честный отказ шлему
                response = None
            finish(on_failure("call_failed") if response is None else on_response(response))

        future.add_done_callback(done)
