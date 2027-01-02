"""Пол глазами костмапа: где робот встанет послушать, где может стоять источник и каким путём звук дойдёт (#7608). Без ROS.

Звук идёт кратчайшим путём. Источник виден - слышно прямо от него, не виден - из ближнего проёма. Кто этого не знает, находит
дверь вместо датчика дыма в соседней комнате.
"""

from __future__ import annotations

import math
from typing import List, NamedTuple, Sequence, Tuple

import numpy as np

from .map_item_approach import OBSTACLE_COST, UNKNOWN_COST, Body, Vec2

CELL_M = 0.1
#: Источник ищем по всей карте, но не дальше этого от робота, м.
REACH_M = 12.0
#: Из каждого такого квадрата для остановки годится одно место, самое просторное, м.
SPOT_M = 0.8
#: Источник стоит на мебели или у стены: от свободного места не дальше, м.
OFF_FLOOR_M = 0.6
#: Взгляд вокруг: столько лучей; препятствие ближе этого к самим микрофонам - сам робот, м.
RAYS = 180
UNDER_M = 0.3
_NEIGHBOURS = [(x, y) for x in (-1, 0, 1) for y in (-1, 0, 1)]


class CostGrid(NamedTuple):
    """Костмап целиком: цена клетки ``[x, y]``."""

    low: Vec2
    cell_m: float
    costs: np.ndarray


class Floor:
    """План вокруг робота: ``open`` - здесь нет ни стен, ни мебели; ``spots`` - где робот встанет."""

    def __init__(self, low: Vec2, open_: np.ndarray, spots: Sequence[Vec2] = ()) -> None:
        self._low = low
        self._open = open_
        self.spots = list(spots)
        sides = [start + CELL_M * (np.arange(count) + 0.5) for start, count in zip(low, open_.shape)]
        self.x, self.y = np.meshgrid(*sides, indexing="ij")
        #: Номер клетки - и ближайшей к ней открытой: через неё звук и выходит. Далеко до открытой - минус один.
        self.own = np.arange(open_.size).reshape(open_.shape)
        self.foot = _feet(np.where(open_, self.own, -1))

    @classmethod
    def around(cls, grid: CostGrid, middle: Vec2, body: Body) -> "Floor":
        """План по костмапу: известная часть карты не дальше :data:`REACH_M` от ``middle``."""
        known = grid.costs != UNKNOWN_COST
        bounds = []
        for axis in (0, 1):
            seen = np.flatnonzero(known.any(axis=1 - axis)) * grid.cell_m + grid.low[axis]
            far = seen[np.abs(seen - middle[axis]) < REACH_M]
            bounds.append((far.min() - OFF_FLOOR_M, far.max() + OFF_FLOOR_M) if len(far) else (middle[axis], middle[axis]))
        block = round(SPOT_M / grid.cell_m)
        first = [round((low - start) / grid.cell_m) for (low, _), start in zip(bounds, grid.low)]
        shape = [math.ceil((high - low) / SPOT_M + 1.0) * block for low, high in bounds]
        low = (grid.low[0] + first[0] * grid.cell_m, grid.low[1] + first[1] * grid.cell_m)
        costs = _cut(grid.costs, first, shape)
        closed = _blocks((costs == OBSTACLE_COST) | (costs == UNKNOWN_COST), round(CELL_M / grid.cell_m)).any(axis=2)
        # щель в стене уже двух клеток - ошибка съёмки, а не проём: звук через неё не слышно
        return cls(low, ~np.any([_moved(closed, *shift) for shift in _NEIGHBOURS], axis=0), _roomiest(costs, low, grid.cell_m, body))

    def sees(self, x: float, y: float, to_x: np.ndarray, to_y: np.ndarray) -> np.ndarray:
        """Какие из этих точек отсюда видно: до них ни стен, ни мебели."""
        away_x, away_y = to_x - x, to_y - y
        away = np.hypot(away_x, away_y)
        ways = np.arange(RAYS)[:, None] * math.tau / RAYS
        steps = np.arange(1, math.ceil(float(away.max()) / CELL_M) + 2) * CELL_M
        closed = ~self._open_at(x + np.cos(ways) * steps, y + np.sin(ways) * steps) & (steps > UNDER_M)
        reach = np.where(closed.any(axis=1), steps[closed.argmax(axis=1)], np.inf)
        return away < reach[np.round(np.arctan2(away_y, away_x) / math.tau * RAYS).astype(int) % RAYS]

    def paths(self, x: float, y: float) -> Tuple[np.ndarray, np.ndarray]:
        """Как звук каждой клетки идёт сюда: длина пути, м, и номер клетки, из которой он слышен, - она сама или проём."""
        seen = self._open & self.sees(x, y, self.x, self.y)
        wide = np.pad(np.where(seen, np.hypot(self.x - x, self.y - y), np.inf), 1, constant_values=np.inf)
        doors = np.pad(self.own, 1)
        far, door = wide[1:-1, 1:-1], doors[1:-1, 1:-1]
        high, long = far.shape
        hidden, moved = self._open & ~seen, True
        while moved:
            moved = False
            for near_x, near_y in _NEIGHBOURS:
                beside = (slice(1 + near_x, 1 + near_x + high), slice(1 + near_y, 1 + near_y + long))
                longer = wide[beside] + CELL_M * math.hypot(near_x, near_y)
                closer = hidden & (longer < far - 1e-9)
                if closer.any():
                    moved = True
                    far[closer] = longer[closer]
                    door[closer] = doors[beside][closer]
        return far, door

    def cell(self, point: Vec2) -> Tuple[int, int]:
        """Клетка, в которой эта точка."""
        high, long = self._open.shape
        column, row = (int((at - low) // CELL_M) for at, low in zip(point, self._low))
        return min(max(column, 0), high - 1), min(max(row, 0), long - 1)

    def _open_at(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        column = np.floor((x - self._low[0]) / CELL_M).astype(int)
        row = np.floor((y - self._low[1]) / CELL_M).astype(int)
        high, long = self._open.shape
        inside = (column >= 0) & (column < high) & (row >= 0) & (row < long)
        return inside & self._open[column.clip(0, high - 1), row.clip(0, long - 1)]


def _moved(table: np.ndarray, x: int, y: int) -> np.ndarray:
    """Таблица, сдвинутая на клетку-другую; с края - то же, что у края."""
    wide, (high, long) = np.pad(table, 1, mode="edge"), table.shape
    return wide[1 + x : 1 + x + high, 1 + y : 1 + y + long]


def _cut(table: np.ndarray, first: Sequence[int], shape: Sequence[int]) -> np.ndarray:
    """Кусок таблицы такого размера, начиная с клетки ``first``; за краем карты - неизвестно."""
    out = np.full(shape, UNKNOWN_COST, table.dtype)
    (x, y), (high, long) = first, shape
    part = table[max(x, 0) : max(x + high, 0), max(y, 0) : max(y + long, 0)]
    out[max(-x, 0) :, max(-y, 0) :][: part.shape[0], : part.shape[1]] = part
    return out


def _blocks(table: np.ndarray, step: int) -> np.ndarray:
    """Таблица квадратами ``step`` на ``step`` клеток: ``[x, y, клетка квадрата]``."""
    high, long = table.shape[0] // step, table.shape[1] // step
    return table.reshape(high, step, long, step).swapaxes(1, 2).reshape(high, long, step * step)


def _roomiest(costs: np.ndarray, low: Vec2, cell_m: float, body: Body) -> List[Vec2]:
    """В каждом квадрате :data:`SPOT_M` - место, от которого до стен дальше всего, если робот там повернётся."""
    step = round(SPOT_M / cell_m)
    blocks = _blocks(costs, step)
    best, fits = blocks.argmin(axis=2), blocks.min(axis=2) <= body.cost_limit
    spots = [(x * step + best[x, y] // step, y * step + best[x, y] % step) for x, y in np.argwhere(fits)]
    return [(low[0] + (x + 0.5) * cell_m, low[1] + (y + 0.5) * cell_m) for x, y in spots]


def _feet(numbers: np.ndarray) -> np.ndarray:
    """Номер ближайшей открытой клетки - каждой, что не дальше :data:`OFF_FLOOR_M` от неё."""
    reach = round(OFF_FLOOR_M / CELL_M)
    wide, (high, long) = np.pad(numbers, reach, constant_values=-1), numbers.shape
    shifts = [(math.hypot(x, y), x, y) for x in range(-reach, reach + 1) for y in range(-reach, reach + 1)]
    feet = numbers.copy()
    for _, x, y in sorted(shift for shift in shifts if shift[0] <= reach):
        beside = wide[reach + x : reach + x + high, reach + y : reach + y + long]
        feet = np.where(feet < 0, beside, feet)
    return feet
