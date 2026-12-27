"""Стены карты: прямые отрезки занятых клеток (ADR-0169 §2.6, #4369).

Преобразование Хафа предлагает прямую, клетки вдоль неё её уточняют. Стена кончается там, где лидар видел свободное
место, — в двери. Место, которого он не видел, её не рвёт: за диваном стена продолжается.

Мебель, стоящая посреди комнаты, стен не даёт: ни та, которую лидар обошёл кругом, ни та, у которой видел одно лицо.
Шкаф, который занял стену от угла до угла, для лидара и есть стена.
"""

from __future__ import annotations

import math
from typing import List, NamedTuple, Optional, Tuple

import numpy as np

from rob_box_perception.map_layer.params import WallParams
from rob_box_perception.map_layer.visibility import GridView

#: От середины клетки до её угла, клеток.
_CORNER = math.sqrt(0.5)
#: Столько прямых подряд без стены — искать хватит. Замер: на этаже учебного корпуса, повёрнутом и с потерей половины
#: клеток, следующая стена находилась не дальше двадцатой прямой.
_MISSES = 100
#: Место свободно или неизвестно, если таких клеток в нём не меньше: у края вещи лидар дрожит.
_MOSTLY = 0.7


class Wall(NamedTuple):
    """Стена: концы отрезка в кадре ``map``, м, с точностью до сантиметра."""

    x1: float
    y1: float
    x2: float
    y2: float

    @property
    def length_m(self) -> float:
        return math.hypot(self.x2 - self.x1, self.y2 - self.y1)


class _Line(NamedTuple):
    """Прямая на сетке: точка и единичное направление, (столбец, строка)."""

    point: np.ndarray
    along: np.ndarray

    def places(self, points: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """Где точки вдоль прямой и как далеко от неё, клеток."""
        shift = points - self.point
        return shift @ self.along, np.abs(shift @ np.array([-self.along[1], self.along[0]]))


class _Piece(NamedTuple):
    """Кусок прямой: шаги первой и последней клетки стены, сколько между ними стены и сколько пустого места."""

    first: int
    last: int
    seen: int
    open: int


def find_walls(grid: GridView, params: WallParams = WallParams()) -> Tuple[Wall, ...]:
    """Все стены сетки."""
    if not grid.width or not grid.height:
        return ()
    sheet = _Sheet(grid, params)
    votes = _Votes(sheet.points, sheet.shape, params.angle_step_deg)
    walls: List[Wall] = []
    misses = 0
    while misses < _MISSES:
        count, line = votes.best()
        if count * grid.resolution < params.min_length_m * params.min_density:
            break
        line, piece = sheet.fit(line)
        if piece is None:
            votes.reject()
            misses += 1
            continue
        if not sheet.is_front(line, piece):
            walls.append(sheet.wall(line, piece))
        votes.withdraw(sheet.take(line, piece))
        misses = 0
    return tuple(walls)


class _Votes:
    """Накопитель Хафа: каждая клетка голосует за все прямые, что через неё проходят."""

    def __init__(self, points: np.ndarray, shape: Tuple[int, int], step_deg: float) -> None:
        angles = np.radians(np.arange(0.0, 180.0, step_deg))
        self._normals = np.stack((np.cos(angles), np.sin(angles)))
        self._center = np.array([shape[1], shape[0]]) / 2.0
        self._reach = math.ceil(math.hypot(shape[0], shape[1]) / 2.0) + 1
        self._table = self._count(points)
        self._best = 0

    def best(self) -> Tuple[int, _Line]:
        """Прямая, за которую голосов больше всего, и сколько их."""
        self._best = int(np.argmax(self._table))
        angle, away = divmod(self._best, 2 * self._reach + 1)
        normal = self._normals[:, angle]
        point = self._center + normal * (away - self._reach)
        return int(self._table[self._best]), _Line(point, np.array([-normal[1], normal[0]]))

    def reject(self) -> None:
        """На лучшей прямой стены не оказалось: больше её не предлагать."""
        self._table[self._best] = 0

    def withdraw(self, points: np.ndarray) -> None:
        """Эти клетки нашли свою стену: их голоса больше не в счёт."""
        self._table -= self._count(points)

    def _count(self, points: np.ndarray) -> np.ndarray:
        width, angles = 2 * self._reach + 1, self._normals.shape[1]
        away = np.rint((points - self._center) @ self._normals).astype(np.int64) + self._reach
        return np.bincount((away + np.arange(angles) * width).ravel(), minlength=angles * width)


class _Sheet:
    """Сетка глазами поиска: клетки стен, ещё не ставшие отрезками, и место, где стены лидару не видно."""

    def __init__(self, grid: GridView, params: WallParams) -> None:
        #: Половина ширины полосы, в которой лежит стена, и поле неизвестности вокруг сетки, клеток.
        self._half = round(params.on_line_m / grid.resolution)
        self._margin = self._half + 2
        #: Дальше этого от прямой ни одной клетки полосы нет, клеток.
        self._reach = self._half + _CORNER
        cells = np.asarray(grid.cells, dtype=np.int16).reshape(grid.height, grid.width)
        cells = np.pad(cells, self._margin, constant_values=-1)
        occupied, unknown = cells >= params.occupied_from, cells < 0
        furniture = occupied & _furniture(occupied | unknown, grid.resolution, params)
        self._grid = grid
        self._params = params
        self._wall = occupied & ~furniture
        self._hidden = unknown | furniture
        self._unknown, self._free = unknown, ~unknown & ~occupied
        #: Середины клеток стен, (столбец, строка).
        self.points = np.argwhere(self._wall)[:, ::-1] + 0.5
        self.shape = cells.shape

    def fit(self, line: _Line) -> Tuple[_Line, Optional[_Piece]]:
        """Прямая, уточнённая, пока стена на ней растёт, и сама стена; стены нет — ``None``."""
        piece, seen = self._longest(line), 0
        while piece is not None and piece.seen > seen:
            seen = piece.seen
            line = self._refit(line, piece)
            piece = self._longest(line)
        return line, piece if piece is not None and self._is_wall(piece) else None

    def take(self, line: _Line, piece: _Piece) -> np.ndarray:
        """Забрать клетки стены: дальше они — пустое место, второй стены на них не будет."""
        mine = self._near(line, piece, max(self._params.same_wall_m / self._grid.resolution, self._reach))
        taken = self.points[mine]
        self.points = self.points[~mine]
        column, row = np.floor(taken).astype(np.int64).T
        self._wall[row, column] = False
        return taken

    def wall(self, line: _Line, piece: _Piece) -> Wall:
        along, _ = line.places(self.points[self._near(line, piece, self._reach)])
        ends = line.point + np.outer([along.min() - 0.5, along.max() + 0.5], line.along) - self._margin
        ends = ends * self._grid.resolution + [self._grid.origin_x, self._grid.origin_y]
        begin, end = sorted(np.round(ends, 2).tolist())
        return Wall(*begin, *end)

    def is_front(self, line: _Line, piece: _Piece) -> bool:
        """Лицо вещи, а не стена: короткое, обойти его можно с обоих концов, а что за ним — не видно.

        У простенка между дверями лидар видел обе стороны, у наружной стены по концам не пусто, а другая стена.
        """
        cell = self._grid.resolution
        if (piece.last - piece.first + 1) * cell > self._params.front_m:
            return False
        aside = np.arange(1, max(round(self._params.around_m / cell), 1) + 1)
        beyond = (piece.first - 1 - aside, piece.last + 1 + aside)
        if any(self._share(self._free, line, steps, np.zeros(1)) < _MOSTLY for steps in beyond):
            return False
        steps, behind = np.arange(piece.first, piece.last + 1), self._half + aside
        return any(self._share(self._unknown, line, steps, side) >= _MOSTLY for side in (behind, -behind))

    def _share(self, mask: np.ndarray, line: _Line, along: np.ndarray, across: np.ndarray) -> float:
        """Какая доля клеток на этих шагах вдоль прямой и поперёк неё — из маски. За краем карты — ни одной."""
        aside = np.array([-line.along[1], line.along[0]])
        points = line.point + np.outer(along, line.along)[:, None] + np.outer(across, aside)[None]
        column, row = np.moveaxis(np.floor(points).astype(np.int64), 2, 0)
        inside = (row >= 0) & (row < mask.shape[0]) & (column >= 0) & (column < mask.shape[1])
        return float(np.count_nonzero(mask[row[inside], column[inside]]) / row.size)

    def _is_wall(self, piece: _Piece) -> bool:
        long_enough = piece.seen * self._grid.resolution >= self._params.min_length_m
        return long_enough and piece.seen >= self._params.min_density * (piece.seen + piece.open)

    def _near(self, line: _Line, piece: _Piece, distance: float) -> np.ndarray:
        """Какие клетки стен лежат не дальше ``distance`` клеток от этого куска прямой."""
        along, away = line.places(self.points)
        return (along >= piece.first - _CORNER) & (along <= piece.last + _CORNER) & (away <= distance)

    def _refit(self, line: _Line, piece: _Piece) -> _Line:
        """Прямая по клеткам куска: через их середину вдоль наибольшего разброса."""
        points = self.points[self._near(line, piece, self._reach)]
        middle = points.mean(axis=0)
        _, axes = np.linalg.eigh((points - middle).T @ (points - middle))
        return _Line(middle, axes[:, 1])

    def _longest(self, line: _Line) -> Optional[_Piece]:
        """Кусок прямой, на котором стены видно больше всего."""
        cell, params = self._grid.resolution, self._params
        strip = self._strip(line)
        chains = strip.chains(params.door_m / cell, params.hidden_m / cell, params.anchor_m / cell)
        return max(chains, key=lambda piece: piece.seen, default=None)

    def _strip(self, line: _Line) -> "_Strip":
        """Что лежит в полосе стены на каждом шаге вдоль прямой."""
        half, reach = self._half, math.ceil(math.hypot(*self.shape))
        steps = np.arange(-reach, reach + 1)
        middle = line.point + np.outer(steps, line.along)
        inside = np.all((middle > half + 1) & (middle < np.array(self.shape[::-1]) - half - 1), axis=1)
        across = np.outer(np.arange(-half, half + 1), [-line.along[1], line.along[0]])
        column, row = np.moveaxis(np.floor(middle[inside][:, None] + across).astype(np.int64), 2, 0)
        return _Strip(steps[inside], self._wall[row, column].any(axis=1), self._hidden[row[:, half], column[:, half]])


class _Strip:
    """Полоса вдоль прямой, по шагам: где стена есть, где её не видно и где её точно нет."""

    def __init__(self, steps: np.ndarray, wall: np.ndarray, hidden: np.ndarray) -> None:
        self._steps = steps
        self._marks = np.flatnonzero(wall)
        self._free = np.concatenate(([0], np.cumsum(~wall & ~hidden)))
        self._hidden = np.concatenate(([0], np.cumsum(~wall & hidden)))

    def chains(self, door: float, hidden: float, anchor: float) -> List[_Piece]:
        """Стены на прямой: части по разные стороны дивана — одна, по разные стороны двери — две."""
        found: List[Tuple[int, int, int]] = []
        for first, last, seen in self._parts(door):
            if seen < anchor:
                continue
            if found and self._joined(found[-1][1], first, door, hidden):
                before = found.pop()
                first, seen = before[0], before[2] + seen
            found.append((first, last, seen))
        return [self._piece(*one) for one in found]

    def _parts(self, door: float) -> List[Tuple[int, int, int]]:
        """Видимые части: начало, конец и сколько в них занято. Рвутся на любом промежутке длиннее ``door``."""
        if not len(self._marks):
            return []
        before, after = self._marks[:-1] + 1, self._marks[1:]
        gap = np.maximum(self._free[after] - self._free[before], self._hidden[after] - self._hidden[before])
        cut = np.flatnonzero(gap > door)
        firsts, lasts = np.append(0, cut + 1), np.append(cut, len(self._marks) - 1)
        return list(zip(self._marks[firsts].tolist(), self._marks[lasts].tolist(), (lasts - firsts + 1).tolist()))

    def _joined(self, last: int, first: int, door: float, hidden: float) -> bool:
        return (
            self._free[first] - self._free[last + 1] <= door and self._hidden[first] - self._hidden[last + 1] <= hidden
        )

    def _piece(self, first: int, last: int, seen: int) -> _Piece:
        opened = int(self._free[last + 1] - self._free[first])
        return _Piece(int(self._steps[first]), int(self._steps[last]), seen, opened)


def _furniture(solid: np.ndarray, cell: float, params: WallParams) -> np.ndarray:
    """Мебель посреди комнаты: островок занятого и неизвестного, толще стены и мельче комнаты.

    Кусок стены между дверями — тоже островок, но тонкий. ``solid`` обведена неизвестностью: всё, что с ней связано, —
    наружное.
    """
    areas = _areas(solid)
    outside = np.zeros(areas.max() + 1, dtype=bool)
    outside[areas[0, 0]] = True
    outside[areas[_squares(solid, round(params.room_m / cell))]] = True
    islands = solid & ~outside[areas]
    side = max(round(params.thick_m / cell), 2)
    thick = _squares(islands, side)
    for _ in range(side + side // 2):
        thick = islands & _around(thick, 1)
    return thick


def _areas(mask: np.ndarray) -> np.ndarray:
    """Номер связной области каждой клетки маски; клетка не из маски — 0. Касание углом клетки — ещё не связь."""
    span = mask.shape[1] + 2
    edges = np.diff(np.pad(mask, ((0, 0), (1, 1))).astype(np.int8), axis=1)
    row, begin = np.nonzero(edges == 1)
    end = np.nonzero(edges == -1)[1]
    begins, ends = row * span + begin, row * span + end
    #: Отрезки следующей строки, которых касается этот: номера от первого до последнего.
    first = np.searchsorted(ends, begins + span, side="right").tolist()
    last = np.searchsorted(begins, ends + span, side="left").tolist()
    parent = list(range(len(begins)))

    def root(one: int) -> int:
        while parent[one] != one:
            parent[one] = parent[parent[one]]
            one = parent[one]
        return one

    for one in range(len(begins)):
        for other in range(first[one], last[one]):
            parent[root(other)] = root(one)
    areas = np.zeros(mask.shape, dtype=np.int64)
    areas[mask] = np.repeat([root(one) + 1 for one in range(len(begins))], end - begin)
    return areas


def _squares(mask: np.ndarray, side: int) -> np.ndarray:
    """Середины квадратов ``side`` × ``side``, целиком лежащих в маске."""
    return _counted(mask, side) == side * side


def _around(mask: np.ndarray, reach: int) -> np.ndarray:
    """Клетки не дальше ``reach`` от маски."""
    return _counted(mask, 2 * reach + 1) > 0


def _counted(mask: np.ndarray, side: int) -> np.ndarray:
    """Сколько клеток маски в квадрате ``side`` × ``side`` вокруг каждой клетки."""
    total = np.pad(np.cumsum(np.cumsum(mask, axis=0, dtype=np.int32), axis=1), ((1, 0), (1, 0)))
    for axis, size in enumerate(mask.shape):
        begin = np.arange(size) - side // 2
        total = total.take(np.clip(begin + side, 0, size), axis) - total.take(np.clip(begin, 0, size), axis)
    return total
