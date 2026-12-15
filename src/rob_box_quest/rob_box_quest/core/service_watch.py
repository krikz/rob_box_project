"""Видна ли узлу консоли служба робота (#5817).

14.12.2026 консоль площадки почти шесть часов (с 14:34Z до 20:28Z) не видела службу ``/supervisor/execute``:
объявления робота не дошли до площадки (#5772). Темы при этом шли, снимки арбитра приходили, таблица статуса была
зелёной — а руль с мостика не брался, и мостик не говорил почему.

Узел раз в секунду спрашивает у ROS, видна ли служба (``Client.service_is_ready()`` — это и есть те объявления,
которые терялись), и отдаёт сюда ответ. Здесь — только правило, без rclpy:

* служба видна — ``ok``;
* не видна ``MISSING_AFTER_CHECKS`` проверок подряд, а робот при этом слышен — ``missing``: одна пропущенная
  проверка бывает при перезапуске арбитра и на плашку не тянет;
* спросить нечем или робот не слышен — ``unknown``: о роботе, которого консоль не слышит, уже говорит
  «робот не отвечает» (#5621), и второе объяснение поверх первого только путает.

Пороги безопасности здесь не при чём: это правда на пульте оператора, движение робота от неё не зависит.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

SERVICE_OK: str = "ok"
SERVICE_MISSING: str = "missing"
SERVICE_UNKNOWN: str = "unknown"

# Сколько проверок подряд служба должна быть не видна, чтобы узел сказал об этом оператору. Проверка — раз в секунду.
MISSING_AFTER_CHECKS: int = 3


@dataclass(frozen=True)
class ServiceWatchEvent:
    """Перемена, о которой стоит написать в журнал: служба пропала или вернулась."""

    # "lost" — служба не видна дольше срока; "restored" — снова видна после "lost".
    kind: str
    # Сколько секунд служба не видна (для "restored" — сколько была не видна).
    missing_s: float


class ServiceWatch:
    """Состояние видимости одной службы по ответам ``service_is_ready()``."""

    def __init__(self, missing_after_checks: int = MISSING_AFTER_CHECKS) -> None:
        self._missing_after_checks = max(1, int(missing_after_checks))
        self._state = SERVICE_UNKNOWN
        self._misses = 0
        self._first_miss: Optional[float] = None

    @property
    def state(self) -> str:
        return self._state

    def observe(self, visible: Optional[bool], robot_heard: bool, now: float) -> Optional[ServiceWatchEvent]:
        """Очередная проверка. ``visible`` — ответ ROS (``None`` — спросить нечем), ``robot_heard`` — арбитр слышен.

        Возвращает событие в момент перемены, иначе ``None``.
        """
        if visible is None or not robot_heard:
            # Счёт начинается заново: тишина робота — не «служба не видна».
            self._state = SERVICE_UNKNOWN
            self._misses = 0
            self._first_miss = None
            return None
        if visible:
            was_missing = self._state == SERVICE_MISSING
            missing_s = 0.0 if self._first_miss is None else max(0.0, now - self._first_miss)
            self._state = SERVICE_OK
            self._misses = 0
            self._first_miss = None
            return ServiceWatchEvent("restored", missing_s) if was_missing else None
        self._misses += 1
        if self._first_miss is None:
            self._first_miss = now
        if self._state != SERVICE_MISSING and self._misses >= self._missing_after_checks:
            self._state = SERVICE_MISSING
            return ServiceWatchEvent("lost", max(0.0, now - self._first_miss))
        return None


__all__ = [
    "MISSING_AFTER_CHECKS",
    "SERVICE_MISSING",
    "SERVICE_OK",
    "SERVICE_UNKNOWN",
    "ServiceWatch",
    "ServiceWatchEvent",
]
