"""Таймер ноды, который тикает, только пока у него есть дело (#6604).

Проба на ПК 20.12.2026 (образ голоса Lyrical, счёт пробуждений исполнителя ``dialog_node`` по сущностям): в покое
нода просыпается 139 раз за 10 с, из них 100 — таймер выступления (``perform_host.TICK_S`` = 0,1 с), хотя без
идущего выступления ``PerformHost.tick`` сразу возвращается. Каждое пробуждение ``MultiThreadedExecutor`` —
перебор сущностей узла (на ПК ~5 мс ЦП, на Sound Pi дороже): ``dialog_node`` в покое — 5,3 % ядра ПК.

:class:`DemandTimer` держит rclpy ``Timer`` остановленным (``cancel``), пока ``busy()`` ложно, и запускает его
(``reset``) по :meth:`wake` — его зовёт тот, кто дал дело (старт выступления). После тика без дела таймер
останавливается. Решения «остановить» и «запустить» — под одной блокировкой: событие между проверкой и остановкой
таймер запустит. Сущность не снимается — гонки снятия на ходу нет. Без таймера (подставная нода) — ничего не делает.

``busy`` не должен брать блокировку владельца дела, если тот зовёт :meth:`wake` под своей: порядок блокировок
был бы разным у тика и у старта.
"""

from __future__ import annotations

import threading
from typing import Any, Callable


class DemandTimer:
    """``tick`` — работа тика; ``busy`` — есть ли дело (без блокировки владельца); :meth:`bind` — таймер ноды."""

    def __init__(self, tick: Callable[[], Any], busy: Callable[[], bool]) -> None:
        self._tick = tick
        self._busy = busy
        self._timer: Any = None
        self._lock = threading.Lock()

    def bind(self, timer: Any) -> None:
        """Таймер ноды с колбэком :meth:`tick`; дела нет — сразу остановить."""
        self._timer = timer
        self._rest()

    def tick(self) -> None:
        """Колбэк таймера: работа тика, потом — остановка, если дела больше нет."""
        self._tick()
        self._rest()

    def wake(self) -> None:
        """Дело появилось — запустить остановленный таймер (первый тик — через период)."""
        timer = self._timer
        if timer is None:
            return
        with self._lock:
            if timer.is_canceled() and self._busy():
                timer.reset()

    def _rest(self) -> None:
        timer = self._timer
        if timer is None:
            return
        with self._lock:
            if not self._busy():
                timer.cancel()


__all__ = ["DemandTimer"]
