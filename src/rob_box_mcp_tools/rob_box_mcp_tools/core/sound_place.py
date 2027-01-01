"""Где на карте источник звука: складываем услышанное с нескольких остановок (#7608). Без ROS.

С одного места слышно только, откуда звук, но не как далеко. С двух-трёх направления сходятся в точку. Складываем не
лучи, а вероятности углов целиком (``rob_box_voice.core.sound_direction``): если отражение от стены обмануло с одного
места, остальные его перевесят, а луч увёл бы точку в сторону. Звук из соседней комнаты приходит через дверь: каким путём,
знает план (:mod:`.sound_floor`), поэтому точка не сходится на двери.

Следующую остановку выбирает сам: туда, откуда оставшиеся догадки видны под самыми разными углами. Сколько остановок
хватает - ``docs/research/2026-12-31-where-is-the-sound.md``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

import numpy as np

from .sound_floor import Floor

#: Доля вероятности внутри кружка :attr:`Place.radius_m`.
INSIDE = 0.8
#: Кружок уже этого - место найдено, м.
FOUND_WITHIN_M = 0.5
#: Ухо могло и ошибиться на весь круг: столько вероятности поровну на все углы.
DOUBT = 0.05
#: Не виден - может, он за мебелью, и слышно его напрямик, поверх неё: доля таких догадок. Проём известен с точностью, градусы:
OVER = 0.3
DOOR_DEG = 20.0
#: Углы грубее этого при выборе остановки не различаем, градусы; догадки слабее такой доли лучшей не считаем, а их самих
#: хватает стольких.
COARSE_DEG = 10.0
FAINT = 0.01
GUESSES = 2000
#: Сколько новизны стоит метр пути; дальше этого, м, за один раз не отъезжаем.
METRE_COSTS = 0.15
FAR_M = 8.0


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
    """Поиск одного источника на плане ``floor``."""

    def __init__(self, floor: Floor) -> None:
        self._floor = floor
        self._log = np.where(floor.foot >= 0, 0.0, -np.inf)
        self.stops: List[Stop] = []

    def add(self, stop: Stop) -> None:
        """Ещё одна остановка."""
        angles = np.asarray(stop.angles)
        angles = (1.0 - DOUBT) * angles / angles.sum() + DOUBT / len(angles)
        _, doors = self._floor.paths(stop.x, stop.y)
        door = doors.ravel()[self._floor.foot]
        straight = angles[_parts(self._floor.x - stop.x, self._floor.y - stop.y, stop.yaw, len(angles))]
        door_x, door_y = self._floor.x.ravel()[door], self._floor.y.ravel()[door]
        around = _blurred(angles)[_parts(door_x - stop.x, door_y - stop.y, stop.yaw, len(angles))]
        hidden = door != self._floor.foot
        self._log = self._log + np.log(np.where(hidden, OVER * straight + (1.0 - OVER) * around, straight))
        self.stops.append(stop)

    def place(self) -> Place:
        """Где источник, по всем остановкам."""
        chance = self._chance()
        top = np.unravel_index(int(chance.argmax()), chance.shape)
        x, y = float(self._floor.x[top]), float(self._floor.y[top])
        away = np.hypot(self._floor.x - x, self._floor.y - y).ravel()
        order = np.argsort(away)
        inside = np.searchsorted(np.cumsum(chance.ravel()[order]), INSIDE)
        return Place(x=x, y=y, radius_m=float(away[order][min(int(inside), len(order) - 1)]), stops=len(self.stops))

    def next_stops(self, here: Tuple[float, float], spots: Sequence[Tuple[float, float]]) -> List[int]:
        """Номера мест ``spots``, лучшее первым: новизна против длины пути. Далёких и тех, куда не пройти, в списке нет."""
        far, _ = self._floor.paths(*here)
        chance = self._chance().ravel()
        live = np.flatnonzero(chance > FAINT * chance.max())
        live = live[:: len(live) // GUESSES + 1]
        foot, chance = self._floor.foot.ravel()[live], chance[live] / chance[live].sum()
        gain = {}
        for number, spot in enumerate(spots):
            way = far[self._floor.cell(spot)]
            if way <= FAR_M:
                gain[number] = self._news(spot, self._floor.x.ravel()[foot], self._floor.y.ravel()[foot], chance) - METRE_COSTS * way
        return sorted(gain, key=lambda number: -gain[number])

    def _news(self, spot: Tuple[float, float], x: np.ndarray, y: np.ndarray, chance: np.ndarray) -> float:
        """Сколько нового скажет остановка: под насколько разными углами видны догадки. Кого не видно, слышны все из проёма."""
        sectors = int(360 / COARSE_DEG)
        sector = np.where(self._floor.sees(*spot, x, y), _parts(x - spot[0], y - spot[1], 0.0, sectors), sectors)
        share = np.bincount(sector, chance, sectors + 1)
        share = share[share > 0]
        return float(-(share * np.log(share)).sum())

    def _chance(self) -> np.ndarray:
        chance = np.exp(self._log - self._log.max())
        return chance / chance.sum()


def _parts(x: np.ndarray, y: np.ndarray, yaw: float, parts: int) -> np.ndarray:
    """В какой из ``parts`` частей круга лежит направление ``(x, y)``, если ноль круга смотрит в ``yaw``."""
    return np.round((np.arctan2(y, x) - yaw) / math.tau * parts).astype(int) % parts


def _blurred(angles: np.ndarray) -> np.ndarray:
    """Те же вероятности, размазанные на :data:`DOOR_DEG` в обе стороны."""
    reach = round(DOOR_DEG / 360.0 * len(angles))
    return np.mean([np.roll(angles, shift) for shift in range(-reach, reach + 1)], axis=0)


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
