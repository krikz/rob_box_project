"""Сохранённые точки навигации для карты мостика (issue #5698).

Чистая логика без ROS. Робот публикует точки активной карты реестра в ``/navigation/waypoints``
(``std_msgs/String``, JSON; тема «защёлкнутая», издатель повторяет сообщение раз в 5 с):

    {"version": 1, "map": "этаж", "frame_id": "map", "stamp": 1797170000.0,
     "waypoints": [{"name": "зал", "x": 0.75, "y": 0.28, "yaw": 2.62}]}

Нет активной карты — ``"map": ""`` и пустой список. Здесь сообщение проверяется и превращается в событие
``nav_waypoints`` для клиента мостика, и решается, пора ли событие слать.

Правило ADR-0018: нет источника — нет события. Пока тема ни разу не пришла, клиенту не уходит ничего;
если она замолчала, клиент получает пустой список, и метки с карты уходят.
"""

from __future__ import annotations

import json
import math
import time
from typing import Any, Callable, Optional

SUPPORTED_VERSION = 1
# Точки кладутся на карту мостика только в её же кадре.
MAP_FRAME = "map"
# Больше меток на карте не читается; лишние точки отбрасываются с записью в журнал.
MAX_POINTS = 200
# Длиннее имя на метке не помещается.
MAX_NAME_CHARS = 48
# Повтор без изменений: клиент, вошедший позже, получает точки не дольше чем через столько секунд.
HEARTBEAT_S = 5.0
# Издатель повторяет сообщение раз в 5 с. Четыре пропуска подряд — источника нет.
STALE_AFTER_S = 20.0


def _finite(value: Any) -> Optional[float]:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


def _point(raw: Any) -> Optional[dict[str, Any]]:
    """Одна точка реестра или None, если её нельзя положить на карту."""
    if not isinstance(raw, dict):
        return None
    name = raw.get("name")
    x = _finite(raw.get("x"))
    y = _finite(raw.get("y"))
    yaw = _finite(raw.get("yaw", 0.0))
    if not isinstance(name, str) or not name.strip() or x is None or y is None or yaw is None:
        return None
    name = " ".join(name.split())
    if len(name) > MAX_NAME_CHARS:
        name = name[: MAX_NAME_CHARS - 1] + "…"
    return {"name": name, "x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 3)}


def parse_waypoints(text: Any) -> tuple[Optional[dict[str, Any]], Optional[str]]:
    """Сообщение темы → (снимок, замечание).

    Снимок — ``{"map": имя, "points": [{name, x, y, yaw}]}`` или None, если сообщение не годится целиком.
    Замечание — что в сообщении не так (None — всё годно). Негодная точка не прячет остальные: она
    пропускается, и об этом говорит замечание.
    """
    try:
        payload = json.loads(text or "")
    except (json.JSONDecodeError, TypeError):
        return None, "не JSON"
    if not isinstance(payload, dict):
        return None, "не объект JSON"
    if payload.get("version") != SUPPORTED_VERSION:
        return None, f"версия {payload.get('version')!r}, нужна {SUPPORTED_VERSION}"
    if payload.get("frame_id") != MAP_FRAME:
        return None, f"кадр {payload.get('frame_id')!r}, нужен {MAP_FRAME!r}"
    map_name = payload.get("map")
    raw_points = payload.get("waypoints")
    if not isinstance(map_name, str) or not isinstance(raw_points, list):
        return None, "нет поля map (строка) или waypoints (список)"
    points = [point for point in (_point(raw) for raw in raw_points) if point is not None]
    notes = []
    if len(points) != len(raw_points):
        notes.append(f"пропущено точек без имени или координат: {len(raw_points) - len(points)}")
    if len(points) > MAX_POINTS:
        notes.append(f"точек {len(points)}, показаны первые {MAX_POINTS}")
        points = points[:MAX_POINTS]
    return {"map": map_name.strip(), "points": points}, ("; ".join(notes) or None)


class WaypointsRelay:
    """Связка темы с клиентами мостика: колбэки подписки и таймера (ADR-0145 — вне QuestNode)."""

    def __init__(
        self,
        broadcast: Callable[[dict[str, Any]], None],
        log_warning: Callable[[str], None],
        now: Callable[[], float] = time.monotonic,
    ) -> None:
        self._broadcast = broadcast
        self._log_warning = log_warning
        self._now = now
        self._snapshot: Optional[dict[str, Any]] = None
        self._received_at: Optional[float] = None
        self._sent: Optional[dict[str, Any]] = None
        self._sent_at = 0.0
        self._last_note: Optional[str] = None

    def _note(self, note: Optional[str]) -> None:
        """Замечание уходит в журнал один раз, а не с каждым повтором темы."""
        if note is not None and note != self._last_note:
            self._log_warning(f"🧭 [#5698] /navigation/waypoints: {note}")
        self._last_note = note

    def on_message(self, msg: Any) -> None:
        """Колбэк ``/navigation/waypoints``."""
        snapshot, note = parse_waypoints(getattr(msg, "data", None))
        self._note(note)
        if snapshot is None:
            return  # негодное сообщение прежних точек не стирает
        self._snapshot = snapshot
        self._received_at = self._now()

    def points(self) -> list[dict[str, Any]]:
        """Точки активной карты сейчас (``[]`` — нет): по ним цель Nav2 получает имя на «ГОЛОВЕ» (core/nav_activity.py)."""
        return list(self._snapshot["points"]) if self._snapshot is not None else []

    def poll(self, ts_ms: int) -> Optional[dict[str, Any]]:
        """Событие ``nav_waypoints`` к отправке или None. Вызывать по таймеру."""
        now = self._now()
        if self._received_at is None:
            return None
        if self._snapshot is not None and now - self._received_at > STALE_AFTER_S:
            self._note(f"тема молчит дольше {STALE_AFTER_S:.0f} с — метки с карты убраны")
            self._snapshot = None
        snapshot = self._snapshot if self._snapshot is not None else {"map": "", "points": []}
        if snapshot == self._sent and now - self._sent_at < HEARTBEAT_S:
            return None
        self._sent = snapshot
        self._sent_at = now
        return {"type": "nav_waypoints", "map": snapshot["map"], "points": list(snapshot["points"]), "ts_ms": ts_ms}

    def on_timer(self) -> None:
        """Колбэк таймера 1 Гц: событие уходит, только если пора."""
        event = self.poll(int(time.time() * 1000))
        if event is None:
            return
        try:
            self._broadcast(event)
        except Exception as error:  # noqa: BLE001 — сбой рассылки не должен ронять таймер узла
            self._log_warning(f"🧭 [#5698] nav_waypoints не разослан: {error}")
