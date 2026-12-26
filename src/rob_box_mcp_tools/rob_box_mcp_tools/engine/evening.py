"""Способ играть, названный на весь вечер (rob_box_project#6949): «сегодня всё играем вживую».

Держит его процесс музыки (:class:`Evening`), а чем спеть, решает процесс диалога, ещё до модели
(``sing_route.SingRouteHost``): о вечере вживую он узнаёт из снимка плеера ``/voice/music/state``
(:func:`live_evening`). Песню тогда поёт сам робот, а не генерация.
"""

from __future__ import annotations

import time
from typing import Any, Callable, Dict

from rob_box_music import knowledge as kn

#: Поле ``dj`` снимка плеера: до какого времени (epoch) всё играем вживую. Вечер обычный — поля нет.
LIVE_UNTIL = "live_until"


class Evening:
    """Чем играть новые сеты и заказы, пока не скажут «верни готовые», — не дольше ``knowledge.RENDER_LASTS_S``.
    ``tell`` — сказать о смене: владелец плеера публикует снимок."""

    def __init__(self, tell: Callable[[], Any], clock: Callable[[], float] = time.monotonic) -> None:
        self._tell, self._clock = tell, clock
        self._named, self._since = "", 0.0

    @property
    def mode(self) -> str:
        """Способ, названный на вечер; «» — как обычно."""
        return self._named if self._left() > 0 else ""

    def turn(self, mode: str) -> bool:
        """Вечер дальше играем способом ``mode``; готовые треки — «как обычно». ``True`` — раньше был другой."""
        before, self._named, self._since = self.mode, "" if mode == kn.RENDER_READY else mode, self._clock()
        self._tell()
        return before != self._named

    def facts(self) -> Dict[str, float]:
        """Что о вечере сказать в снимке плеера (``PlayerOwner.extra``)."""
        return {LIVE_UNTIL: round(time.time() + self._left())} if self.mode == kn.RENDER_LIVE else {}

    def _left(self) -> float:
        return kn.RENDER_LASTS_S - (self._clock() - self._since)


def live_evening(state: Any) -> bool:
    """Идёт ли вечер вживую — по снимку плеера ``state`` (``MusicPlayerState``; ``None`` — снимка ещё не было)."""
    until = (getattr(state, "dj_info", None) or {}).get(LIVE_UNTIL)
    return isinstance(until, (int, float)) and time.time() < until


__all__ = ["LIVE_UNTIL", "Evening", "live_evening"]
