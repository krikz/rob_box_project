"""«НЕТ КАРТЫ» на мостике: состояние сторожа локализации ``/navigation/localization_guard`` (issue #5379, PR #5934).

Сторож (нода ``followpath_watchdog``, образ teleop) закрывает поездки, когда робот потерял, где он на карте: молчит
одометрия или поза узла карты. Он публикует защёлкнутой темой (``std_msgs/String``, JSON) при старте ноды и на каждый
переход — ``rob_box_nav_common.localization_guard_status``::

    {"v": 1, "t": 1797380000.0, "state": "lost" | "alive", "reason": "start" | "odom" | "localization_pose" | "",
     "since": 1797379990.0}

Здесь сообщение проверяется и уходит клиентам событием ``localization_guard`` — при перемене и раз в
:data:`HEARTBEAT_S` (событие — состояние целиком, повтор безвреден, вошедший позже получит его с ближайшим повтором).
Время робота клиенту не идёт: вместо ``since`` — ``age_s``, сколько секунд сторож в этом состоянии на момент отправки
(часы платы и консоли сверены NTP). Нет источника — нет события (ADR-0018): пока сторож ничего не прислал, клиент про
карту ничего не говорит.
"""

from __future__ import annotations

import json
import math
import time
from typing import Any, Callable, Optional

TOPIC = "/navigation/localization_guard"
SUPPORTED_VERSION = 1
STATES = ("lost", "alive")
#: Причины закрытого сторожа; незнакомая показывается кодом — новая причина у сторожа не должна прятать тревогу.
REASONS = ("start", "odom", "localization_pose")
#: Повтор состояния клиентам, с: вошедший позже узнаёт его не позже чем через столько.
HEARTBEAT_S = 5.0
_MAX_CODE = 48


def _clock(value: Any) -> Optional[float]:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        return None
    return float(value)


def parse_guard(text: Any) -> tuple[Optional[dict[str, Any]], Optional[str]]:
    """Сообщение темы → (состояние ``{"state", "reason", "since"}``, замечание); негодное — (None, почему)."""
    try:
        payload = json.loads(text or "")
    except (json.JSONDecodeError, TypeError):
        return None, "не JSON"
    if not isinstance(payload, dict):
        return None, "не объект JSON"
    if payload.get("v") != SUPPORTED_VERSION:
        return None, f"версия {payload.get('v')!r}, нужна {SUPPORTED_VERSION}"
    state = payload.get("state")
    if state not in STATES:
        return None, f"состояние {str(state)[:24]!r} — не lost|alive"
    since = _clock(payload.get("since"))
    if since is None:
        return None, "нет времени since"
    reason = payload.get("reason") if state == "lost" else ""
    if not isinstance(reason, str) or not reason.replace("_", "").isalnum() or len(reason) > _MAX_CODE:
        reason = "" if state == "alive" else "unknown"
    return {"state": state, "reason": reason, "since": since}, None


def guard_event(guard: dict[str, Any], now: float, ts_ms: int) -> dict[str, Any]:
    """Событие ``localization_guard`` клиенту на момент ``now`` (часы консоли)."""
    return {
        "type": "localization_guard",
        "state": guard["state"],
        "reason": guard["reason"],
        "age_s": round(max(now - guard["since"], 0.0), 1),
        "ts_ms": ts_ms,
    }


class LocalizationGuardRelay:
    """Связка темы сторожа с клиентами мостика: колбэки подписки и таймера (ADR-0145 — вне QuestNode)."""

    def __init__(
        self,
        broadcast: Callable[[dict[str, Any]], Any],
        log_warning: Callable[[str], Any],
        now: Callable[[], float] = time.time,
    ) -> None:
        self._broadcast = broadcast
        self._log_warning = log_warning
        self._now = now
        self._guard: Optional[dict[str, Any]] = None
        self._sent: Optional[dict[str, Any]] = None
        self._sent_at = 0.0
        self._last_note: Optional[str] = None

    def _note(self, note: Optional[str]) -> None:
        """Замечание уходит в журнал один раз подряд, а не с каждым сообщением."""
        if note is not None and note != self._last_note:
            self._log_warning(f"🗺 [#5379] {TOPIC}: {note}")
        self._last_note = note

    def on_message(self, msg: Any) -> None:
        """Колбэк темы: новое состояние — клиентам сразу."""
        guard, note = parse_guard(getattr(msg, "data", None))
        self._note(note)
        if guard is None:
            return  # негодное сообщение прежнего состояния не стирает
        self._guard = guard
        self._send_if_due(force=True)

    def on_timer(self) -> None:
        """Колбэк таймера 1 Гц: повтор состояния раз в :data:`HEARTBEAT_S`."""
        self._send_if_due(force=False)

    def _send_if_due(self, force: bool) -> None:
        if self._guard is None:
            return
        now = self._now()
        if not force and self._guard == self._sent and now - self._sent_at < HEARTBEAT_S:
            return
        self._sent = dict(self._guard)
        self._sent_at = now
        try:
            self._broadcast(guard_event(self._guard, now, int(now * 1000)))
        except Exception as error:  # noqa: BLE001 — сбой рассылки не должен ронять узел
            self._note(f"событие не разослано: {error}")
