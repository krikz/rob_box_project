"""Метки потолка на мостике (issue #5888): раскладка и «вижу сейчас».

Чистая логика без ROS. Робот (на стенде HIL — узел сима, позже — из карты) публикует две темы ``std_msgs/String``:

* ``/ceiling_tags/layout`` — «защёлкнутая», повтор раз в 5 с, раскладка меток в кадре ``map``::

      {"version": 1, "frame": "map", "source": "sim", "family": "36h11", "size": 0.119,
       "tags": {"100": {"x": 1.2, "y": 3.4, "z": 2.9, "yaw": 0.0}}}

* ``/ceiling_tags/seen`` — какие метки потолочная камера видит сейчас: ``{"t": 1797353562.5, "ids": [100, 107]}``,
  при смене набора и раз в 2 с.

Здесь сообщения проверяются и сводятся в событие ``ceiling_tags`` для клиента мостика: все метки (номер и место на
полу) и номера видимых. Событие уходит при изменении и раз в 5 с (клиент, вошедший позже, получает раскладку не дольше
чем через 5 с). Правило ADR-0018: нет источника — нет события; замолчала тема видимых дольше 4 с — видимых нет;
замолчала раскладка дольше 20 с — меток нет.
"""

from __future__ import annotations

import json
import math
import time
from typing import Any, Callable, Optional

SUPPORTED_VERSION = 1
MAP_FRAME = "map"
# Больше меток на плане не читается; лишние отбрасываются с замечанием.
MAX_TAGS = 400
HEARTBEAT_S = 5.0
LAYOUT_STALE_S = 20.0
SEEN_STALE_S = 4.0
# Видимые меняются до 5 раз в секунду; чаще событие не уходит.
SEEN_MIN_INTERVAL_S = 0.2


def _finite(value: Any) -> Optional[float]:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


def _tag_id(raw: Any) -> Optional[int]:
    if isinstance(raw, bool):
        return None
    if isinstance(raw, int):
        return raw if 0 <= raw < 100_000 else None
    if isinstance(raw, str) and raw.isdigit() and len(raw) <= 5:
        return int(raw)
    return None


def _tag(raw_id: Any, raw: Any) -> Optional[dict[str, Any]]:
    tag_id = _tag_id(raw_id)
    if tag_id is None or not isinstance(raw, dict):
        return None
    x, y, yaw = _finite(raw.get("x")), _finite(raw.get("y")), _finite(raw.get("yaw", 0.0))
    if x is None or y is None or yaw is None:
        return None
    return {"id": tag_id, "x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 3)}


def _layout_header(payload: Any) -> Optional[str]:
    """Что не так с раскладкой целиком (None — годна): объект, версия, кадр, поле tags."""
    if not isinstance(payload, dict):
        return "раскладка: не объект JSON"
    if payload.get("version") != SUPPORTED_VERSION:
        return f"раскладка: версия {payload.get('version')!r}, нужна {SUPPORTED_VERSION}"
    if payload.get("frame") != MAP_FRAME:
        return f"раскладка: кадр {payload.get('frame')!r}, нужен {MAP_FRAME!r}"
    if not isinstance(payload.get("tags"), dict):
        return "раскладка: нет поля tags (объект)"
    return None


def parse_layout(text: Any) -> tuple[Optional[dict[str, Any]], Optional[str]]:
    """``/ceiling_tags/layout`` → (раскладка ``{"size", "source", "tags": [...]}``, замечание)."""
    try:
        payload = json.loads(text or "")
    except (json.JSONDecodeError, TypeError):
        return None, "раскладка: не JSON"
    problem = _layout_header(payload)
    if problem is not None:
        return None, problem
    raw_tags = payload["tags"]
    tags = [tag for tag in (_tag(key, value) for key, value in raw_tags.items()) if tag is not None]
    tags.sort(key=lambda tag: tag["id"])
    notes = []
    if len(tags) != len(raw_tags):
        notes.append(f"пропущено меток без номера или места: {len(raw_tags) - len(tags)}")
    if len(tags) > MAX_TAGS:
        notes.append(f"меток {len(tags)}, показаны первые {MAX_TAGS}")
        tags = tags[:MAX_TAGS]
    size = _finite(payload.get("size"))
    source = payload.get("source") if isinstance(payload.get("source"), str) else ""
    layout = {"size": round(size, 3) if size is not None and size > 0 else None, "source": source[:16], "tags": tags}
    return layout, ("раскладка: " + "; ".join(notes) if notes else None)


def parse_seen(text: Any) -> tuple[Optional[list[int]], Optional[str]]:
    """``/ceiling_tags/seen`` → (номера видимых по возрастанию, замечание)."""
    try:
        payload = json.loads(text or "")
    except (json.JSONDecodeError, TypeError):
        return None, "видимые: не JSON"
    if not isinstance(payload, dict) or not isinstance(payload.get("ids"), list):
        return None, "видимые: нет поля ids (список)"
    ids = sorted({tag_id for tag_id in (_tag_id(raw) for raw in payload["ids"]) if tag_id is not None})
    return ids[:MAX_TAGS], None


class CeilingTagsRelay:
    """Связка тем с клиентами мостика: колбэки подписок и таймера (ADR-0145 — вне QuestNode)."""

    def __init__(
        self,
        broadcast: Callable[[dict[str, Any]], Any],
        log_warning: Callable[[str], Any],
        now: Callable[[], float] = time.monotonic,
    ) -> None:
        self._broadcast = broadcast
        self._log_warning = log_warning
        self._now = now
        self._layout: Optional[dict[str, Any]] = None
        self._layout_at: Optional[float] = None
        self._seen: list[int] = []
        self._seen_at: Optional[float] = None
        self._sent: Optional[tuple] = None
        self._sent_at = 0.0
        self._last_note: Optional[str] = None

    def _note(self, note: Optional[str]) -> None:
        if note is not None and note != self._last_note:
            self._log_warning(f"🏷️ [#5888] {note}")
        self._last_note = note

    def on_layout(self, msg: Any) -> None:
        layout, note = parse_layout(getattr(msg, "data", None))
        self._note(note)
        if layout is None:
            return
        self._layout = layout
        self._layout_at = self._now()
        self._send_if_due(force=False)

    def on_seen(self, msg: Any) -> None:
        seen, note = parse_seen(getattr(msg, "data", None))
        self._note(note)
        if seen is None:
            return
        self._seen = seen
        self._seen_at = self._now()
        self._send_if_due(force=False, min_interval=SEEN_MIN_INTERVAL_S)

    def _state(self, now: float) -> Optional[tuple]:
        """Что показать сейчас: (раскладка, видимые) или None — источника не было."""
        if self._layout_at is None and self._seen_at is None:
            return None
        if self._layout is not None and self._layout_at is not None and now - self._layout_at > LAYOUT_STALE_S:
            self._note(f"раскладка молчит дольше {LAYOUT_STALE_S:.0f} с — метки с плана убраны")
            self._layout = None
        if self._seen and self._seen_at is not None and now - self._seen_at > SEEN_STALE_S:
            self._seen = []
        return (self._layout, tuple(self._seen))

    def _send_if_due(self, force: bool, min_interval: float = 0.0) -> None:
        now = self._now()
        state = self._state(now)
        if state is None:
            return
        changed = state != self._sent
        if not force and not changed and now - self._sent_at < HEARTBEAT_S:
            return
        if changed and now - self._sent_at < min_interval:
            return  # следующий раз — таймер или новое сообщение
        layout, seen = state
        self._sent = state
        self._sent_at = now
        event = {
            "type": "ceiling_tags",
            "tags": list(layout["tags"]) if layout else [],
            "size": layout["size"] if layout else None,
            "source": layout["source"] if layout else "",
            "seen": list(seen),
            "ts_ms": int(time.time() * 1000),
        }
        try:
            self._broadcast(event)
        except Exception as error:  # noqa: BLE001 — сбой рассылки не должен ронять узел
            self._note(f"ceiling_tags не разослан: {error}")

    def on_timer(self) -> None:
        """Колбэк таймера 1 Гц: устаревание и повтор раз в 5 с."""
        self._send_if_due(force=False)
