"""Где на карте источник звука: складываем услышанное с нескольких остановок.

С одного места слышно только, откуда звук, но не как далеко. С двух-трёх направления сходятся в точку. Складываем не
лучи, а вероятности углов целиком (``rob_box_voice.core.sound_direction``): если отражение от стены обмануло с одного
места, остальные его перевесят, а луч увёл бы точку в сторону.

Следующую остановку выбирает сам: туда, откуда оставшиеся догадки видны под самыми разными углами. В смоделированных
комнатах - с эхом, шумом лидара и неточным местом робота - трёх остановок хватает, чтобы ошибиться меньше чем на
полметра в 75 случаях из 100, четырёх - в 84, шести - в 88. Числа - ``docs/research/2026-12-31-where-is-the-sound.md``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

CELL_M = 0.1
#: Доля вероятности внутри кружка :attr:`Place.radius_m`.
INSIDE = 0.8
#: Кружок уже этого - место найдено, м.
FOUND_WITHIN_M = 0.5
#: Углы грубее этого при выборе остановки не различаем, градусы.
COARSE_DEG = 10.0
#: Сколько новизны стоит метр пути.
METRE_COSTS = 0.15


@dataclass(frozen=True)
class Stop:
    """Остановка: где стояли микрофоны, куда смотрел нулевой угол платы (рад) и вероятность каждого угла."""

    x: float
    y: float
    yaw: float
    angles: np.ndarray


@dataclass(frozen=True)
class Place:
    """Самое вероятное место и насколько ему верить."""

    x: float
    y: float
    radius_m: float  # источник внутри этого кружка с вероятностью INSIDE
    stops: int

    @property
    def found(self) -> bool:
        return self.stops >= 2 and self.radius_m <= FOUND_WITHIN_M


class SoundPlace:
    """Поиск одного источника. ``allowed`` - где он может быть (``[x, y]``, ``True`` - может); без него - везде."""

    def __init__(self, low: Tuple[float, float], high: Tuple[float, float], allowed: Optional[np.ndarray] = None) -> None:
        self._x, self._y = np.meshgrid(
            np.arange(low[0] + CELL_M / 2, high[0], CELL_M), np.arange(low[1] + CELL_M / 2, high[1], CELL_M), indexing="ij"
        )
        self._log = np.zeros_like(self._x)
        if allowed is not None:
            if allowed.shape != self._x.shape:
                raise ValueError(f"карта {allowed.shape}, а сетка {self._x.shape}")
            self._log[~allowed] = -np.inf
        self.stops: List[Stop] = []

    def add(self, stop: Stop) -> None:
        """Ещё одна остановка."""
        self._log = self._log + np.log(stop.angles)[self._cells(stop.x, stop.y, stop.yaw, len(stop.angles))]
        self.stops.append(stop)

    def place(self) -> Place:
        """Где источник, по всем остановкам."""
        chance = self._chance()
        top = np.unravel_index(int(chance.argmax()), chance.shape)
        x, y = float(self._x[top]), float(self._y[top])
        away = np.hypot(self._x - x, self._y - y).ravel()
        order = np.argsort(away)
        inside = np.searchsorted(np.cumsum(chance.ravel()[order]), INSIDE)
        return Place(x=x, y=y, radius_m=float(away[order][min(int(inside), len(order) - 1)]), stops=len(self.stops))

    def worth(self, x: float, y: float) -> float:
        """Сколько нового скажет остановка здесь: под насколько разными углами видны отсюда нынешние догадки."""
        sectors = int(360 / COARSE_DEG)
        share = np.bincount(self._cells(x, y, 0.0, sectors).ravel(), self._chance().ravel(), sectors)
        share = share[share > 0]
        return float(-(share * np.log(share)).sum())

    def next_stop(self, here: Tuple[float, float], spots: Sequence[Tuple[float, float]]) -> int:
        """Номер лучшего из мест ``spots``, куда можно доехать: новизна против длины пути."""
        if not spots:
            raise ValueError("ехать некуда")
        return int(np.argmax([self.worth(x, y) - METRE_COSTS * math.hypot(x - here[0], y - here[1]) for x, y in spots]))

    def _cells(self, x: float, y: float, yaw: float, parts: int) -> np.ndarray:
        """Под каким углом платы видна каждая клетка: номер части круга."""
        turn = np.arctan2(self._y - y, self._x - x) - yaw
        return np.round(turn / (2 * math.pi) * parts).astype(int) % parts

    def _chance(self) -> np.ndarray:
        chance = np.exp(self._log - self._log.max())
        return chance / chance.sum()


def board_yaw(stops: Sequence[Stop], low: Tuple[float, float], high: Tuple[float, float]) -> Tuple[float, float]:
    """Как плата повёрнута на роботе: угол (рад) и во сколько раз он вероятнее лучшего постороннего.

    ``Stop.yaw`` здесь - куда смотрел робот. Один и тот же звук, услышанный с нескольких мест при разных поворотах
    робота, сходится в точку только при верном повороте платы, поэтому рулетка и транспортир не нужны.
    """
    parts = len(stops[0].angles)
    grid_x, grid_y = np.meshgrid(np.arange(low[0], high[0], 0.2), np.arange(low[1], high[1], 0.2), indexing="ij")
    scores = np.zeros(parts)
    bearings = [np.arctan2(grid_y - stop.y, grid_x - stop.x) - stop.yaw for stop in stops]
    for number in range(parts):
        turn = 2 * math.pi * number / parts
        total = np.zeros_like(grid_x)
        for stop, bearing in zip(stops, bearings):
            total += np.log(stop.angles)[np.round((bearing - turn) / (2 * math.pi) * parts).astype(int) % parts]
        scores[number] = total.max() + math.log(np.exp(total - total.max()).sum())
    best = int(scores.argmax())
    apart = np.abs((np.arange(parts) - best + parts // 2) % parts - parts // 2) * 360.0 / parts
    rival = scores[apart > 15.0].max()
    near = np.arange(best - 3, best + 4) % parts
    weight = np.exp(scores[near] - scores[best])
    turn = np.angle((weight * np.exp(2j * math.pi * near / parts)).sum())
    return float(turn), float(math.exp(min(scores[best] - rival, 50.0)))
