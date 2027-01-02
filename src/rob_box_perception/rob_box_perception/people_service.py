#!/usr/bin/env python3
"""people_service.py - лица для пульта Telegram: список, снимок, имя (issue #4469, ADR-0148).

Владелец данных - ``FaceStore`` на Vision Pi; здесь решает код, а не модель: id проверяется по существующим записям,
имя - узкой схемой, отказ несёт причину из словаря :data:`REASONS`. Тулы ``mcp_server`` (Sound Pi) только зовут сервис
``/perception/people`` (``rob_box_perception_msgs/srv/People``) и строят фразу об исходе из его ответа.

Модуль не знает про ROS: ``vision_face_node`` оборачивает :meth:`PeopleService.handle` в сервис, тесты идут на
``FaceStore`` во временной папке.
"""

from __future__ import annotations

import json
import re
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

from .face_candidates import candidate_groups
from .face_collage import TARGET_MARK, Tile, build_collage
from .face_forget import VOICE_PREFIX, forget_by_voice
from .face_misses import MissJournal, default_journal_path
from .face_merge import MERGE_MAX, SIMILAR_K_MAX, merge_people, similar_people
from .face_store import MODE_EXHIBITION, FaceStore, best_snapshot_bytes, card_snapshot_bytes

#: Потолок снимка в ответе: байты идут через zenoh между Pi, большое пережимается на Vision.
PHOTO_MAX_BYTES = 200 * 1024

#: Значения ``People.srv`` ``op`` (зеркало констант .srv: модуль не импортирует ROS-типы).
OP_LIST, OP_PHOTO, OP_SET_NAME, OP_SIMILAR, OP_MERGE, OP_COLLAGE, OP_CARD, OP_FORGET = 0, 1, 2, 3, 4, 5, 6, 7

#: Фильтр списка - перечисление, а не свободный текст; кроме поиска по имени ``name:<часть имени или клички>``
#: (rob_box_project#5895: «найди Васю» у ТАРС и на экране «ЛИЦА» - по всей базе, а не по 30 последним).
FILTERS = ("all", "unnamed", "today")
NAME_FILTER_PREFIX = "name:"
#: Кандидаты на склейку по всей базе - группы похожих лиц (вкладка «КАНДИДАТЫ» экрана «ЛИЦА», rob_box_project#6103):
#: те же строки списка страницами, плюс ``group``, ``similarity``, ``same_name``; ``.srv`` не меняется.
CANDIDATES_FILTER = "candidates"
#: Сколько лиц в одном ответе: сообщение Telegram ограничено 4096 знаками.
LIST_MAX = 30
#: Страница списка - ``<фильтр>@<смещение>`` (``all@30``, ``today@60``, ``name:вася@30``; rob_box_project#6051): экран
#: «ЛИЦА» листает всю базу, а не 30 свежих. Смещение - номер первой строки страницы, страница - те же :data:`LIST_MAX`.
#: Без ``@`` - первая страница, как раньше; ``.srv`` не меняется (поле ``filter`` уже несёт код ``name:``).
PAGE_SEPARATOR = "@"
_OFFSET_RE = re.compile(r"\d{1,6}")
#: Длина имени и допустимые знаки: буквы любого алфавита, цифры, пробел, точка, дефис, апостроф.
NAME_MAX = 40
_NAME_RE = re.compile(r"[^\W_](?:[\w .'\-]*[^\W_.'\- ])?", re.UNICODE)
#: Id: 8 и больше шестнадцатеричных знаков (дефисы полного uuid допускаются).
_ID_RE = re.compile(r"[0-9a-f][0-9a-f\-]{7,35}")

REASONS = (
    "bad_filter", "bad_id", "bad_name", "person_not_found", "ambiguous_id", "exhibition_mode", "no_snapshot",
    "bad_op", "store_error", "bad_ids", "same_person", "merge_failed", "collage_failed", "no_collage",
    "ambiguous_name", "no_card",
)
#: Сколько последних коллажей держит владелец (по одному на искомое лицо): бот забирает картинку отдельным
#: запросом ``OP_COLLAGE``, и это ровно тот коллаж, номера которого получил тул (пересчёт дал бы другой порядок).
COLLAGES_KEPT = 8


@dataclass(frozen=True)
class Reply:
    """Ответ сервиса: ``ok``, причина отказа и данные (JSON-совместимые)."""

    ok: bool
    reason: str = ""
    data: Any = field(default_factory=dict)
    jpeg: bytes = b""


def _refuse(reason: str) -> Reply:
    return Reply(False, reason, {})


def fit_jpeg(raw: bytes, limit: int = PHOTO_MAX_BYTES) -> Optional[bytes]:
    """Снимок не больше ``limit`` байт: влезает - как есть; иначе уменьшаем и пережимаем (cv2). Не вышло - ``None``."""
    if len(raw) <= limit:
        return raw
    try:
        import cv2  # noqa: PLC0415 - тяжёлая зависимость только для редкого большого снимка
        import numpy as np  # noqa: PLC0415

        img = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
        for _ in range(4):
            for quality in (85, 70, 55):
                ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])
                if ok and len(buf) <= limit:
                    return bytes(buf)
            img = cv2.resize(img, None, fx=0.75, fy=0.75, interpolation=cv2.INTER_AREA)
    except Exception:  # noqa: BLE001 - битый снимок или нет cv2: честный отказ, не обрезанный файл
        return None
    return None


def day_start(now: float) -> float:
    """Начало локальных суток ``now`` (секунды epoch)."""
    local = time.localtime(now)
    return time.mktime((local.tm_year, local.tm_mon, local.tm_mday, 0, 0, 0, 0, 0, -1))


def valid_name(name: str) -> bool:
    """Имя годится: 1..:data:`NAME_MAX` знаков из узкого набора, без переводов строки и управляющих знаков."""
    return 0 < len(name) <= NAME_MAX and bool(_NAME_RE.fullmatch(name))


def _iso(ts: float) -> Optional[str]:
    return datetime.fromtimestamp(ts, tz=timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ") if ts else None


def _row(person: Dict[str, Any]) -> Dict[str, Any]:
    ts = float(person.get("last_encounter_ts") or 0.0)
    return {
        "id": str(person["person_id"])[:8],
        "name": person.get("name"),
        "epithet": person.get("epithet"),
        # приметы (раздел «внешность» описания персонажа, FaceStore.people()['look']) - описать человека без имени
        "look": person.get("look"),
        # «последняя встреча по лицу»: не last_seen шва «Знакомый» (ADR-0106), счётчик самого хранилища
        "last_encounter": _iso(ts),
        "last_encounter_ts": ts,
        "encounters": int(person.get("encounter_count") or 0),
        "voice_linked": bool(person.get("speaker_id") or person.get("unnamed_voice")),
        "has_snapshot": bool(person.get("has_snapshot")),
    }


def split_page(flt: str) -> "tuple[str, int] | None":
    """Фильтр и смещение страницы: ``all@30`` - (``all``, 30), без ``@`` - смещение 0; после ``@`` не число - ``None``
    (отказ ``bad_filter``: смещение не угадывается)."""
    base, sep, tail = flt.rpartition(PAGE_SEPARATOR)
    if not sep:
        return flt, 0
    if not _OFFSET_RE.fullmatch(tail):
        return None
    return base, int(tail)


def page_reply(people: List[Dict[str, Any]], offset: int, head: Dict[str, Any]) -> Reply:
    """Страница уже отсортированного списка: строки ``offset .. offset + LIST_MAX``, ``total`` - сколько всего."""
    rows = [_row(p) for p in people[offset:offset + LIST_MAX]]
    return Reply(True, "", {"people": rows, "total": len(people), "shown": len(rows), "offset": offset, **head})


def candidates_reply(store: FaceStore, offset: int = 0) -> Reply:
    """Кандидаты на склейку страницей (``candidates@<смещение>``): группы похожих лиц (``face_candidates``), в группе -
    сначала кого встречали чаще (останется при склейке), затем по сходству; ``groups`` - сколько групп всего."""
    groups = candidate_groups(store)
    people = {p["person_id"]: p for p in store.people()}
    rows: List[Dict[str, Any]] = []
    for number, members in enumerate(groups, 1):
        ordered = sorted(members, key=lambda m: (-int(people.get(m.person_id, {}).get("encounter_count") or 0),
                                                 -m.similarity, m.person_id))
        for member in ordered:
            person = people.get(member.person_id)
            if person is None:
                continue  # запись исчезла между чтениями (склеили)
            row = _row(person)
            row.update({"group": number, "similarity": round(member.similarity, 3), "same_name": member.same_name})
            rows.append(row)
    page = rows[offset:offset + LIST_MAX]
    return Reply(True, "", {"people": page, "total": len(rows), "shown": len(page), "offset": offset,
                            "filter": CANDIDATES_FILTER, "groups": len(groups)})


def name_search_reply(people: List[Dict[str, Any]], query: str, offset: int = 0) -> Reply:
    """Поиск по имени и кличке (часть, без регистра) по всей базе: ``name:<запрос>`` в фильтре ``OP_LIST``. Пустой или
    длиннее :data:`NAME_MAX` запрос - ``bad_filter``. Свежие встречи первыми, страница - :data:`LIST_MAX` строк."""
    needle = " ".join(str(query or "").split()).lower()
    if not needle or len(needle) > NAME_MAX:
        return _refuse("bad_filter")
    found = [p for p in people
             if needle in str(p.get("name") or "").lower() or needle in str(p.get("epithet") or "").lower()]
    found.sort(key=lambda p: float(p.get("last_encounter_ts") or 0.0), reverse=True)
    return page_reply(found, offset, {"filter": "name", "query": needle})


class PeopleService:
    """Операции пульта над ``FaceStore``; ``clock`` подменяется в тестах."""

    def __init__(self, store: FaceStore, clock: Callable[[], float] = time.time,
                 backup_root: Optional[Path] = None, misses_path: Optional[Path] = None) -> None:
        self._store = store
        self._clock = clock
        root = Path(store._root)
        #: Бэкап слияний - рядом с каталогом лиц, а не внутри: ``FaceStore`` читает подкаталоги корня как записи.
        self._backup_root = Path(backup_root) if backup_root is not None else root.with_name(root.name + "_backup")
        #: Журнал промахов узнавания (#4469 п. 2): каждая склейка дописывает строки; путь из конфига ноды.
        self._misses = MissJournal(Path(misses_path) if misses_path else default_journal_path(root))
        self._collages: Dict[str, bytes] = {}

    def handle(self, op: int, filter: str = "", person_id: str = "", name: str = "") -> Reply:
        """Выполнить операцию ``op`` (``OP_*``); неизвестная - отказ ``bad_op``."""
        if op == OP_LIST:
            return self._list(filter or "all")
        if op == OP_PHOTO:
            return self._photo(person_id)
        if op == OP_SET_NAME:
            return self._set_name(person_id, name)
        if op == OP_SIMILAR:
            return self._similar(person_id)
        if op == OP_COLLAGE:
            return self._collage(person_id)
        if op == OP_CARD:
            return card_reply(self._store, person_id)  # функция модуля: класс не раздуваем (class_budget)
        if op == OP_FORGET:
            return forget_reply(self._store, person_id, self._backup_root)
        if op == OP_MERGE:
            return self._merge(person_id, filter)  # id источников - в поле ``filter`` (через запятую), .srv не меняем
        return _refuse("bad_op")

    def _list(self, raw_filter: str) -> Reply:
        page = split_page(raw_filter)
        if page is None:
            return _refuse("bad_filter")
        flt, offset = page
        if flt.startswith(NAME_FILTER_PREFIX):
            return name_search_reply(self._store.people(), flt[len(NAME_FILTER_PREFIX):], offset)
        if flt == CANDIDATES_FILTER:
            return candidates_reply(self._store, offset)
        if flt not in FILTERS:
            return _refuse("bad_filter")
        people = self._store.people()
        if flt == "unnamed":
            people = [p for p in people if p.get("name") is None]
        elif flt == "today":
            since = day_start(self._clock())
            people = [p for p in people if float(p.get("last_encounter_ts") or 0.0) >= since]
        people.sort(key=lambda p: float(p.get("last_encounter_ts") or 0.0), reverse=True)
        return page_reply(people, offset, {"filter": flt})

    def _resolve(self, query: str) -> "str | Reply":
        """Полный id записи по префиксу или отказ: id проверяется по существующим записям (ADR-0148)."""
        q = (query or "").strip().lower()
        if not _ID_RE.fullmatch(q):
            return _refuse("bad_id")
        found = [p["person_id"] for p in self._store.people() if str(p["person_id"]).startswith(q)]
        if not found:
            return _refuse("person_not_found")
        if len(found) > 1:
            return _refuse("ambiguous_id")
        return str(found[0])

    def _photo(self, query: str) -> Reply:
        if self._store.mode == MODE_EXHIBITION:  # снимки лиц режим выставки наружу не отдаёт (ADR-0123)
            return _refuse("exhibition_mode")
        full = self._resolve(query)
        if isinstance(full, Reply):
            return full
        raw = best_snapshot_bytes(self._store, full)
        jpeg = fit_jpeg(raw) if raw else None
        if not jpeg:
            return _refuse("no_snapshot")
        person = next((p for p in self._store.people() if p["person_id"] == full), {})
        # имя и кличка - от владельца (FaceStore): подпись снимка строит тул по ним, а не по пустому ответу (#4505)
        return Reply(True, "", {"id": full[:8], "size": len(jpeg), "name": person.get("name"),
                                "epithet": person.get("epithet")}, jpeg)

    def _set_name(self, query: str, name: str) -> Reply:
        clean = " ".join((name or "").split())
        if not valid_name(clean):
            return _refuse("bad_name")
        full = self._resolve(query)
        if isinstance(full, Reply):
            return full
        before = next((p.get("name") for p in self._store.people() if p["person_id"] == full), None)
        if not self._store.attach_name(full, clean):
            return _refuse("person_not_found")  # запись исчезла между проверкой и записью
        stored = next((p.get("name") for p in self._store.people() if p["person_id"] == full), None)
        return Reply(True, "", {"id": full[:8], "name": stored, "previous_name": before})

    def _similar(self, query: str) -> Reply:
        """Кандидаты на склейку и коллаж (его картинку забирает ``OP_COLLAGE``): сходство считает код (``face_merge``)."""
        if self._store.mode == MODE_EXHIBITION:  # снимки лиц режим выставки наружу не отдаёт (ADR-0123)
            return _refuse("exhibition_mode")
        full = self._resolve(query)
        if isinstance(full, Reply):
            return full
        found = similar_people(self._store, full, SIMILAR_K_MAX)
        person = next((p for p in self._store.people() if p["person_id"] == full), {})
        head = {"id": full[:8], "name": person.get("name"), "candidates": []}
        if not found:
            return Reply(True, "", head)
        tiles = [Tile(TARGET_MARK, full[:8], None, best_snapshot_bytes(self._store, full))]
        tiles += [Tile(str(n), c.person_id[:8], c.similarity, best_snapshot_bytes(self._store, c.person_id))
                  for n, c in enumerate(found, 1)]
        raw = build_collage(tiles)
        jpeg = fit_jpeg(raw) if raw else None
        if not jpeg:
            return _refuse("collage_failed")
        self._collages.pop(full, None)
        self._collages[full] = jpeg
        while len(self._collages) > COLLAGES_KEPT:
            self._collages.pop(next(iter(self._collages)))
        head["candidates"] = [{"n": n, "id": c.person_id[:8], "name": c.name, "similarity": round(c.similarity, 3),
                               "same_name": c.same_name} for n, c in enumerate(found, 1)]
        head["size"] = len(jpeg)
        return Reply(True, "", head)

    def _collage(self, query: str) -> Reply:
        """Последний коллаж этого лица байтами: тот, чьи номера получил тул (``OP_SIMILAR``)."""
        full = self._resolve(query)
        if isinstance(full, Reply):
            return full
        jpeg = self._collages.get(full)
        if not jpeg:
            return _refuse("no_collage")
        return Reply(True, "", {"id": full[:8], "size": len(jpeg)}, jpeg)

    def _merge(self, target_query: str, ids: str) -> Reply:
        """Склейка ``ids`` (8 знаков через запятую) в ``target``: id проверяются по записям, бэкап - до операции."""
        parts = [part.strip() for part in (ids or "").split(",") if part.strip()]
        if not parts or len(parts) > MERGE_MAX:
            return _refuse("bad_ids")
        target = self._resolve(target_query)
        if isinstance(target, Reply):
            return target
        sources: List[str] = []
        for part in parts:
            full = self._resolve(part)
            if isinstance(full, Reply):
                return full
            sources.append(full)
        if target in sources:
            return _refuse("same_person")
        if len(set(sources)) != len(sources):
            return _refuse("bad_ids")
        outcome = merge_people(self._store, target, sources, self._backup_root, self._clock, self._misses)
        if outcome is None or outcome.merged == 0:
            return _refuse("merge_failed")
        for pid in (target, *sources):
            self._collages.pop(pid, None)  # слитых записей нет, коллаж этого лица устарел
        return Reply(True, "", {"id": target[:8], "merged": outcome.merged, "name": outcome.name,
                                "gallery": outcome.gallery, "backup": outcome.backup_dir,
                                "merged_ids": [i[:8] for i in outcome.merged_ids]})


def _card_head(store: FaceStore, full: str) -> Dict[str, Any]:
    """Сводка карточки из записи владельца: бот строит подпись по ней, не по диску."""
    person = next((p for p in store.people() if p["person_id"] == full), {})
    ts = float(person.get("last_encounter_ts") or 0.0)
    return {
        "id": full[:8],
        "name": person.get("name"),
        "epithet": person.get("epithet"),
        "encounters": int(person.get("encounter_count") or 0),
        "last_encounter": _iso(ts),
        "last_encounter_ts": ts,
        "has_snapshot": bool(person.get("has_snapshot")),
    }


def _resolve_card(store: FaceStore, query: str) -> "str | Reply":
    """Полный id карточки: hex — как у снимка; иначе точное имя без регистра (так ``/face`` принимает оба)."""
    q = (query or "").strip()
    if _ID_RE.fullmatch(q.lower()):
        found = [p["person_id"] for p in store.people() if str(p["person_id"]).startswith(q.lower())]
        if not found:
            return _refuse("person_not_found")
        if len(found) > 1:
            return _refuse("ambiguous_id")
        return str(found[0])
    if not q:
        return _refuse("bad_id")
    named = [p["person_id"] for p in store.people() if (p.get("name") or "").casefold() == q.casefold()]
    if not named:
        return _refuse("person_not_found")
    if len(named) > 1:
        return _refuse("ambiguous_name")
    return str(named[0])


def card_reply(store: FaceStore, query: str) -> Reply:
    """Коллаж снимков одного лица (``OP_CARD``): байты владельца, не путь и не коллаж «похожих».

    Нет ни одного снимка — ``no_snapshot`` и пустой jpeg (сводка в data всё же есть: бот строит отказ из причины,
    картинку не выдумывает). Собрать сетку не вышло — ``no_card``. Режим выставки снимки наружу не отдаёт.
    """
    if store.mode == MODE_EXHIBITION:
        return _refuse("exhibition_mode")
    full = _resolve_card(store, query)
    if isinstance(full, Reply):
        return full
    head = _card_head(store, full)
    shots = card_snapshot_bytes(store, full)
    if not shots:
        return Reply(False, "no_snapshot", head)
    tiles = [Tile(str(n), full[:8], None, raw) for n, raw in enumerate(shots, 1)]
    jpeg = fit_jpeg(build_collage(tiles) or b"")
    if not jpeg:
        return Reply(False, "no_card", head)
    head["size"] = len(jpeg)
    return Reply(True, "", head, jpeg)


def forget_reply(store: FaceStore, whose: str, backup_root: Path) -> Reply:
    """«Забудь меня» (``OP_FORGET``): лица, связанные с голосом ``voice:<speaker_id>``, стёрты вместе с копиями. Работает
    во всех режимах (ADR-0123 §5). Связанных лиц нет - успех с пустым списком: стирать нечего."""
    query = (whose or "").strip()
    if not query.startswith(VOICE_PREFIX) or len(query) == len(VOICE_PREFIX):
        return _refuse("bad_id")
    return Reply(True, "", {"ids": forget_by_voice(store, query[len(VOICE_PREFIX):], backup_root)})


def serve(service: PeopleService, request: Any, response: Any) -> Any:
    """Колбэк ROS-сервиса ``People``: запрос -> :meth:`PeopleService.handle` -> поля ответа. Исключение хранилища -
    отказ ``store_error``, а не тишина клиента."""
    try:
        reply = service.handle(int(request.op), str(request.filter), str(request.person_id), str(request.name))
    except Exception as exc:  # noqa: BLE001 - клиент получает честную причину, нода не падает
        reply = Reply(False, "store_error", {"error": f"{type(exc).__name__}: {exc}"[:200]})
    response.ok, response.reason = reply.ok, reply.reason
    response.jpeg = list(reply.jpeg)
    response.data_json = json.dumps(reply.data, ensure_ascii=False)
    return response


__all__ = ["CANDIDATES_FILTER", "FILTERS", "LIST_MAX", "NAME_MAX", "OP_CARD", "OP_COLLAGE", "OP_FORGET", "OP_LIST",
           "OP_MERGE", "OP_PHOTO", "OP_SET_NAME", "OP_SIMILAR", "PAGE_SEPARATOR", "PeopleService", "REASONS", "Reply",
           "PHOTO_MAX_BYTES", "candidates_reply", "card_reply", "day_start", "fit_jpeg", "forget_reply", "serve",
           "split_page", "valid_name"]
