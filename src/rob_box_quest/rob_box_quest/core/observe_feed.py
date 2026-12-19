"""Панель «НАБЛЮДЕНИЕ» мостика: итог «понаблюдай» и решающая мозаика кадров (#6158).

Робот (узел ``observe_node`` на Vision Pi, #6160, #6163) после наблюдения публикует итог в
``/perception/observe/result`` (``std_msgs/String``, JSON) и решающую мозаику — вырезки вокруг человека или места по
секундам — в ``/perception/observe/mosaic`` (``sensor_msgs/CompressedImage``, JPEG до 150 КБ, ``header.frame_id`` — id
наблюдения, он же имя папки архива на роботе). Итог::

    {"request_id": "…", "ok": true, "reason": "", "question": "Курит ли человек?", "answer": "yes",
     "at_s": 22.0, "evidence": "Виден дым у лица.", "frames": 17, "batches": 2, "kinds": ["crop"],
     "decisive_batch": 1, "id": "20261217T211300Z_scene", "mosaic": "/data/…", "video": "/data/…", "dir": "/data/…"}

Здесь итог проверяется и уходит клиентам событием ``observe_result``, мозаика — событием ``observe_mosaic`` (base64);
последние итоги и последняя мозаика держатся, чтобы клиент, вошедший позже, получил их снимком ``observe_snapshot``.

Безопасность. На шлем — только поля итога по белому списку. Пути файлов на Vision Pi (``mosaic``, ``video``, ``dir``,
``best_jpeg``) не пересылаются: вместо ролика — признак ``video`` (ролик есть; его забирает бот ТГ сервисом
``/perception/observe/clip``). Вопрос и объяснение модели — текст, с обрезкой. Код причины и id — только похожие на
код и имя папки; иное отбрасывается целиком.

Отдельный модуль, а не методы ``QuestNode``: класс-бюджет ADR-0145.
"""

from __future__ import annotations

import base64
import json
import math
import re
import time
from collections import deque
from typing import Any, Callable, Iterable, Optional

#: Итогов в памяти для вошедшего позже: экран показывает последний и короткую историю.
KEEP_RESULTS = 5
#: Мозаика не больше, байт: робот ужимает до 150 КБ (``observe_node.MOSAIC_MAX_BYTES``), больше — не наша.
MOSAIC_MAX_BYTES = 160 * 1024
QUESTION_MAX = 200
EVIDENCE_MAX = 400
#: Ответы модели (``observe.ANSWER_*`` на роботе).
ANSWERS = frozenset({"yes", "no", "unclear"})
#: Id наблюдения — имя папки архива: ``<UTC>_<слово>`` (``observe_runner.Archive``).
_ID_RE = re.compile(r"\d{8}T\d{6}Z_\w{1,24}")
_REASON_RE = re.compile(r"[a-z][a-z0-9_]{0,39}")
_JPEG_SOI = b"\xff\xd8"


def _text(value: Any, limit: int) -> str:
    if not isinstance(value, str):
        return ""
    clean = " ".join(value.split())
    return clean if len(clean) <= limit else clean[: limit - 1].rstrip() + "…"


def _count(value: Any) -> int:
    return value if isinstance(value, int) and not isinstance(value, bool) and 0 <= value < 100_000 else 0


def _seconds(value: Any) -> Optional[float]:
    """Секунда наблюдения, на которой решилось (``at_s``); не число или вне часа — ``None``."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return round(float(value), 1) if math.isfinite(value) and 0 <= value < 3600 else None


def _observation_id(value: Any) -> Optional[str]:
    return value if isinstance(value, str) and _ID_RE.fullmatch(value) else None


def parse_observe_result(raw: Any, now: float) -> tuple[Optional[dict[str, Any]], Optional[str]]:
    """JSON итога → событие ``observe_result`` и замечание для журнала (``None`` — замечаний нет)."""
    try:
        data = json.loads(raw) if isinstance(raw, (str, bytes)) else None
    except ValueError:
        data = None
    if not isinstance(data, dict):
        return None, "итог не JSON-объект"
    reason = data.get("reason")
    answer = data.get("answer")
    event: dict[str, Any] = {
        "type": "observe_result",
        "id": _observation_id(data.get("id")),
        "ok": data.get("ok") is True,
        "reason": reason if isinstance(reason, str) and _REASON_RE.fullmatch(reason) else "",
        "question": _text(data.get("question"), QUESTION_MAX),
        "answer": answer if answer in ANSWERS else None,
        "at_s": _seconds(data.get("at_s")),
        "evidence": _text(data.get("evidence"), EVIDENCE_MAX),
        "frames": _count(data.get("frames")),
        "batches": _count(data.get("batches")),
        "video": isinstance(data.get("video"), str) and bool(data.get("video")),
        "ts_ms": int(now * 1000),
    }
    if event["ok"] and event["answer"] is None:
        return None, f"итог без ответа: answer={answer!r}"
    return event, None


def observe_mosaic_event(msg: Any, now: float) -> tuple[Optional[dict[str, Any]], Optional[str]]:
    """``CompressedImage`` мозаики → событие ``observe_mosaic`` (JPEG base64) и замечание для журнала."""
    header = getattr(msg, "header", None)
    observation_id = _observation_id(getattr(header, "frame_id", None))
    if observation_id is None:
        return None, "мозаика без id наблюдения в header.frame_id"
    data = bytes(getattr(msg, "data", b"") or b"")
    if not data.startswith(_JPEG_SOI):
        return None, f"мозаика {observation_id} не JPEG"
    if len(data) > MOSAIC_MAX_BYTES:
        return None, f"мозаика {observation_id} больше {MOSAIC_MAX_BYTES // 1024} КБ ({len(data) // 1024} КБ)"
    return {
        "type": "observe_mosaic",
        "id": observation_id,
        "jpeg_b64": base64.b64encode(data).decode("ascii"),
        "ts_ms": int(now * 1000),
    }, None


class ObserveRelay:
    """Связка тем «понаблюдай» с клиентами мостика: колбэки подписок и таймера (ADR-0145 — вне QuestNode)."""

    def __init__(
        self,
        broadcast: Callable[[dict[str, Any]], Any],
        session_ids: Callable[[], Iterable[Any]],
        log_warning: Callable[[str], Any],
        now: Callable[[], float] = time.time,
    ) -> None:
        self._broadcast = broadcast
        self._session_ids = session_ids
        self._log_warning = log_warning
        self._now = now
        self._results: deque[dict[str, Any]] = deque(maxlen=KEEP_RESULTS)
        self._mosaic: Optional[dict[str, Any]] = None
        self._sessions: frozenset = frozenset()
        self._last_note: Optional[str] = None

    def _note(self, note: Optional[str]) -> None:
        """Замечание уходит в журнал один раз подряд, а не с каждым сообщением."""
        if note is not None and note != self._last_note:
            self._log_warning(f"👁 [#6158] НАБЛЮДЕНИЕ: {note}")
        self._last_note = note

    def _send(self, event: dict[str, Any]) -> None:
        try:
            self._broadcast(event)
        except Exception as error:  # noqa: BLE001 — сбой рассылки не должен ронять узел
            self._note(f"{event.get('type')} не разослан: {error}")

    def on_result(self, msg: Any) -> None:
        """Колбэк ``/perception/observe/result``: итог — всем клиентам и в память для вошедших позже."""
        event, note = parse_observe_result(getattr(msg, "data", None), self._now())
        self._note(note)
        if event is None:
            return
        self._results.append(event)
        self._send(event)

    def on_mosaic(self, msg: Any) -> None:
        """Колбэк ``/perception/observe/mosaic``: мозаика — всем клиентам; в памяти — последняя."""
        event, note = observe_mosaic_event(msg, self._now())
        self._note(note)
        if event is None:
            return
        self._mosaic = event
        self._send(event)

    def snapshot(self) -> Optional[dict[str, Any]]:
        """Последние итоги и мозаика одним сообщением; итогов не было — ``None``."""
        if not self._results:
            return None
        mosaic = self._mosaic
        return {
            "type": "observe_snapshot",
            "results": list(self._results),
            "mosaic": None if mosaic is None else {"id": mosaic["id"], "jpeg_b64": mosaic["jpeg_b64"]},
            "ts_ms": int(self._now() * 1000),
        }

    def on_timer(self) -> None:
        """Колбэк таймера 1 Гц: подключился новый клиент — всем уходит снимок (у кого он есть, тот заменит тем же)."""
        try:
            sessions = frozenset(self._session_ids())
        except Exception as error:  # noqa: BLE001 — сервер сеансов ещё не поднят или уже остановлен
            self._note(f"нет списка сеансов: {error}")
            return
        joined = sessions - self._sessions
        self._sessions = sessions
        snapshot = self.snapshot() if joined else None
        if snapshot is not None:
            self._send(snapshot)
