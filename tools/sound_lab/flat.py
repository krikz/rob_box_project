"""Квартира из нескольких комнат с дверьми: стены, мебель и её план глазами Nav2."""

from __future__ import annotations

import math

import numpy as np
from robot_modules import Body, CostGrid
from scipy.ndimage import distance_transform_edt, label

CELL_M = 0.05
WALL_M = 0.12
#: Поля вокруг квартиры на карте, м.
MARGIN_M = 1.0
#: Корпус робота и раздувание глобального костмапа (``nav2_params.yaml``), м.
INSCRIBED_M, INFLATION_M, FADES = 0.3325, 1.5, 3.0
BODY = Body(radius_m=0.473, cost_limit=int(252 * math.exp(-FADES * (0.473 - INSCRIBED_M))))


class Flat:
    """Случайная квартира. Прямоугольники - ``(x0, y0, x1, y1)``, внутренний угол - в нуле."""

    def __init__(self, chance: np.random.Generator) -> None:
        self.size = (chance.uniform(7.5, 11.0), chance.uniform(6.0, 8.0))
        long, high = self.size
        out = WALL_M
        self.walls = [(-out, -out, long + out, 0.0), (-out, high, long + out, high + out)]
        self.walls += [(-out, 0.0, 0.0, high), (long, 0.0, long + out, high)]
        self._doors: list[tuple[float, float]] = []
        rooms = int(chance.integers(2, 5))
        middle = chance.uniform(0.4, 0.6) * long
        self._split(chance, 0, middle, 0.0, high)
        if rooms > 2:
            self._split(chance, 1, chance.uniform(0.45, 0.6) * high, 0.0, middle - WALL_M / 2)
        if rooms > 3:
            self._split(chance, 1, chance.uniform(0.4, 0.55) * high, middle + WALL_M / 2, long)
        self.goods: list[tuple[float, float, float, float]] = []
        for _ in range(int(chance.integers(4, 9))):
            self._furnish(chance)
        self.grid, self._rooms = self._map()

    def _split(self, chance: np.random.Generator, axis: int, at: float, begin: float, end: float) -> None:
        """Стена поперёк ``axis`` с дверью."""
        wide = chance.uniform(0.8, 0.95)
        door = chance.uniform(begin + 0.25, end - 0.25 - wide)
        for low, top in ((begin, door), (door + wide, end)):
            box = (at - WALL_M / 2, low, at + WALL_M / 2, top)
            self.walls.append(box if axis == 0 else (box[1], box[0], box[3], box[2]))
        self._doors.append((at, door + wide / 2) if axis == 0 else (door + wide / 2, at))

    def _furnish(self, chance: np.random.Generator) -> None:
        """Шкаф или диван вплотную к стене; загородил дверь или другой предмет - не ставим."""
        deep, wide = chance.uniform(0.35, 0.9), chance.uniform(0.5, 2.0)
        size = (deep, wide) if chance.random() < 0.5 else (wide, deep)
        wall = self.walls[int(chance.integers(len(self.walls)))]
        corner = [chance.uniform(wall[axis], max(wall[axis + 2] - size[axis], wall[axis] + 0.01)) for axis in (0, 1)]
        axis, after = int(chance.integers(2)), chance.random() < 0.5
        corner[axis] = wall[axis + 2] if after else wall[axis] - size[axis]
        item = (corner[0], corner[1], corner[0] + size[0], corner[1] + size[1])
        inside = min(item) >= 0.0 and item[2] <= self.size[0] and item[3] <= self.size[1]
        by_door = any(math.dist(door, np.clip(door, item[:2], item[2:])) < 1.0 for door in self._doors)
        if inside and not by_door and not any(_overlap(item, other) for other in self.walls + self.goods):
            self.goods.append(item)

    def _map(self) -> tuple[CostGrid, np.ndarray]:
        """Костмап: стены и края мебели - препятствия, внутри мебели и снаружи - неизвестно. И куда откуда проехать."""
        sides = [-MARGIN_M + CELL_M * (np.arange(round((side + 2 * MARGIN_M) / CELL_M)) + 0.5) for side in self.size]
        solid, outside = np.zeros([len(side) for side in sides], bool), np.ones([len(side) for side in sides], bool)
        outside[np.ix_(*[(side > 0) & (side < limit) for side, limit in zip(sides, self.size)])] = False
        for box in self.walls + self.goods:
            solid[np.ix_(*[(side > box[axis]) & (side < box[axis + 2]) for axis, side in enumerate(sides)])] = True
        edge = solid & (distance_transform_edt(solid) <= 1.5)
        away = distance_transform_edt(~edge) * CELL_M
        costs = np.where(away < INSCRIBED_M, 253.0, 252.0 * np.exp(-FADES * (away - INSCRIBED_M)))
        costs[away > INFLATION_M] = 0
        costs[(solid & ~edge) | (outside & ~solid)] = 255
        costs[edge] = 254
        return CostGrid((-MARGIN_M, -MARGIN_M), CELL_M, costs.astype(np.uint8)), label(costs < 253)[0]

    def drives(self, start: tuple[float, float], end: tuple[float, float]) -> bool:
        """Проедет ли робот отсюда туда."""
        rooms = [self._rooms[tuple(int((at + MARGIN_M) / CELL_M) for at in point)] for point in (start, end)]
        return rooms[0] == rooms[1] > 0


def _overlap(one: tuple, other: tuple) -> bool:
    return all(one[axis] < other[axis + 2] and other[axis] < one[axis + 2] for axis in (0, 1))
