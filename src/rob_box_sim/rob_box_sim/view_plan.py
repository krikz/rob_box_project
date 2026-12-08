"""Точки обзора для съёмки карты: откуда лидар увидит всё свободное место прямоугольной зоны. Без ROS.

Зона — прямоугольник (комната, холл) с препятствиями-прямоугольниками внутри (мебель, колонны). Двумерный
лидар видит клетку, если отрезок от него до центра клетки не пересекает препятствие и не длиннее дальности.
С оси двери видно не всё: за мебелью остаются тени, на карте это серые клинья «не снято».

:func:`plan_zone` решает, куда заехать, чтобы теней не осталось:

  * точки обзора выбираются жадно — каждая следующая открывает больше всего ещё не виденных клеток;
    точка, которая открывает меньше ``min_gain_cells``, не берётся;
  * корпус едет между ними по узлам сетки, где до стен и мебели не меньше ``path_clear_m``; менять
    направление (там корпус разворачивается на месте) путь может только в узле с запасом ``turn_clear_m``:
    узкий проход берётся одной прямой, без поворотов внутри;
  * путь по узлам спрямляется: вершины остаются там, где прямая задела бы запас.

Геометрия — оси вдоль координат (препятствия без поворота), как у миров из коробок ``building_floor``.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from typing import Iterable, Sequence

Point = tuple[float, float]
Rect = tuple[float, float, float, float]  # x0, y0, x1, y1

_SQRT2 = math.sqrt(2.0)


@dataclass(frozen=True)
class ViewSpec:
    """Дальность обзора, сетка и запасы корпуса."""

    #: Дальность, на которой лидар кладёт клетки в карту (rtabmap Grid/RangeMax 10 м), с запасом.
    view_range_m: float = 8.0
    #: Шаг сетки: клетки, которые надо увидеть, и узлы, по которым едет корпус.
    grid_m: float = 0.25
    #: Узел пути: от линии хода до стен и мебели не меньше (полуширина корпуса 0.30 м + 0.20 м).
    path_clear_m: float = 0.5
    #: Узел разворота на месте. По узлам идёт центр вращения корпуса; у сим-шасси это задняя ось
    #: (CONTEXT.md, «Центр вращения»): передние углы заметают вокруг неё круг 0.54 м, а в конце отрезка
    #: нос уходит за узел на 0.45 м. 0.70 м — это круг плюс 0.16 м и нос плюс 0.25 м (стоп защиты 0.10 и 0.20 м).
    turn_clear_m: float = 0.7
    #: Точка обзора нужна, если открывает не меньше стольких клеток.
    min_gain_cells: int = 6
    #: Точки обзора ищутся в каждом ``view_step``-м узле сетки по обеим осям.
    view_step: int = 2
    #: Шаг проверки запаса вдоль прямой и допуск к ``path_clear_m`` на ней (узлы стоят на самом пороге).
    check_step_m: float = 0.1
    line_slack_m: float = 0.02
    #: Цена поворота на 90° в шагах сетки: разворот на месте стоит времени, лишних изломов не надо.
    turn_cost_steps: float = 2.0


@dataclass(frozen=True)
class ZonePlan:
    """Что решил :func:`plan_zone`: вершины пути после старта (последняя — выход), точки обзора и счёт клеток."""

    vertices: tuple[Point, ...]
    views: tuple[Point, ...]
    cells: int
    seen_before: int
    seen_after: int
    #: вершины без запаса разворота (узел пути, но не узел разворота) — в хорошем плане их нет
    tight_turns: int = 0


def rect_distance(p: Point, r: Rect) -> float:
    """Расстояние от точки до прямоугольника; внутри — 0."""
    dx = max(r[0] - p[0], 0.0, p[0] - r[2])
    dy = max(r[1] - p[1], 0.0, p[1] - r[3])
    return math.hypot(dx, dy)


def clear_of(p: Point, zone: Rect, obstacles: Sequence[Rect]) -> float:
    """Запас точки: до границы зоны изнутри и до ближайшего препятствия. Вне зоны — отрицательный."""
    best = min(p[0] - zone[0], zone[2] - p[0], p[1] - zone[1], zone[3] - p[1])
    for r in obstacles:
        best = min(best, rect_distance(p, r))
    return best


def segment_hits(a: Point, b: Point, r: Rect) -> bool:
    """Отрезок a–b пересекает прямоугольник (или касается его)."""
    t0, t1 = 0.0, 1.0
    for d, p, lo, hi in ((b[0] - a[0], a[0], r[0], r[2]), (b[1] - a[1], a[1], r[1], r[3])):
        if abs(d) < 1e-12:
            if p < lo or p > hi:
                return False
            continue
        ta, tb = (lo - p) / d, (hi - p) / d
        if ta > tb:
            ta, tb = tb, ta
        t0, t1 = max(t0, ta), min(t1, tb)
        if t0 > t1:
            return False
    return True


def visible(a: Point, b: Point, obstacles: Sequence[Rect], max_range: float) -> bool:
    """Из ``a`` лидар видит ``b``: не дальше ``max_range`` и ни одно препятствие не на луче."""
    if math.hypot(b[0] - a[0], b[1] - a[1]) > max_range:
        return False
    return not any(segment_hits(a, b, r) for r in obstacles)


def free_cells(zone: Rect, obstacles: Sequence[Rect], grid_m: float) -> list[Point]:
    """Центры клеток зоны, не занятых препятствиями."""
    nx = max(1, int(round((zone[2] - zone[0]) / grid_m)))
    ny = max(1, int(round((zone[3] - zone[1]) / grid_m)))
    sx, sy = (zone[2] - zone[0]) / nx, (zone[3] - zone[1]) / ny
    out = []
    for i in range(nx):
        for j in range(ny):
            c = (zone[0] + (i + 0.5) * sx, zone[1] + (j + 0.5) * sy)
            if all(rect_distance(c, r) > 1e-9 for r in obstacles):
                out.append(c)
    return out


def seen_cells(cells: Sequence[Point], viewpoints: Iterable[Point], obstacles: Sequence[Rect], max_range: float) -> set:
    """Номера клеток, которые видно хотя бы из одной точки."""
    points = list(viewpoints)
    return {k for k, c in enumerate(cells) if any(visible(p, c, obstacles, max_range) for p in points)}


class _Grid:
    """Узлы сетки от ``origin`` с шагом ``grid_m`` внутри зоны: запас до стен и мебели, соседи, путь."""

    def __init__(self, zone: Rect, obstacles: Sequence[Rect], origin: Point, spec: ViewSpec):
        self.zone, self.obstacles, self.origin, self.spec = zone, list(obstacles), origin, spec
        g = spec.grid_m
        i0, i1 = math.ceil((zone[0] - origin[0]) / g), math.floor((zone[2] - origin[0]) / g)
        j0, j1 = math.ceil((zone[1] - origin[1]) / g), math.floor((zone[3] - origin[1]) / g)
        self.clear = {}
        self._edges: dict = {}
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                c = clear_of(self.xy((i, j)), zone, self.obstacles)
                if c >= spec.path_clear_m - 1e-9:
                    self.clear[(i, j)] = c

    def xy(self, node) -> Point:
        return (self.origin[0] + node[0] * self.spec.grid_m, self.origin[1] + node[1] * self.spec.grid_m)

    def turn(self, node) -> bool:
        return self.clear.get(node, -1.0) >= self.spec.turn_clear_m - 1e-9

    def nearest(self, p: Point, nodes: Iterable) -> tuple:
        return min(nodes, key=lambda n: (math.dist(self.xy(n), p), n))

    def neighbours(self, node) -> list:
        """Соседние узлы, до которых прямая идёт с запасом пути: по осям и по диагонали (углы не срезаем)."""
        if node not in self._edges:
            i, j = node
            steps = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0)]
            steps += [(di, dj, _SQRT2) for di in (1, -1) for dj in (1, -1)]
            out = []
            for di, dj, w in steps:
                n = (i + di, j + dj)
                if n not in self.clear or (
                    di and dj and ((i + di, j) not in self.clear or (i, j + dj) not in self.clear)
                ):
                    continue
                if self.line_clear(self.xy(node), self.xy(n)):
                    out.append((n, w))
            self._edges[node] = out
        return self._edges[node]

    def distances(self, src) -> tuple[dict, dict]:
        """Кратчайшие пути от ``src``, где направление меняется только в узлах разворота.

        Состояние — (узел, направление хода). Вернуть цену до каждого узла (шаги сетки плюс цена поворотов)
        и предков состояний: путь восстанавливает :func:`path`.
        """
        dirs = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]
        best, prev, cost = {}, {}, {}
        heap = []
        for k in range(len(dirs)):
            best[(src, k)] = 0.0
            heap.append((0.0, src, k))
        heapq.heapify(heap)
        while heap:
            d, node, k = heapq.heappop(heap)
            if d > best.get((node, k), math.inf):
                continue
            if d < cost.get(node, (math.inf,))[0]:
                cost[node] = (d, k)
            moves = []
            di, dj = dirs[k]
            for n, w in self.neighbours(node):
                if (n[0] - node[0], n[1] - node[1]) == (di, dj):
                    moves.append(((n, k), w))
            if self.turn(node):
                for k2 in range(len(dirs)):
                    if k2 != k:
                        turn = min((k2 - k) % 8, (k - k2) % 8) / 2.0  # в четвертях оборота
                        moves.append(((node, k2), self.spec.turn_cost_steps * turn))
            for state, w in moves:
                nd = d + w
                if nd < best.get(state, math.inf) - 1e-12:
                    best[state], prev[state] = nd, (node, k)
                    heapq.heappush(heap, (nd, state[0], state[1]))
        self._last = (src, cost, prev)
        return {n: c for n, (c, _) in cost.items()}, prev

    def path(self, src, dst) -> list:
        """Узлы кратчайшего пути ``src`` → ``dst`` (с изломами только в узлах разворота)."""
        if getattr(self, "_last", (None,))[0] != src:
            self.distances(src)
        _, cost, prev = self._last
        if dst not in cost:
            raise ValueError(f"узел {self.xy(dst)} недостижим из {self.xy(src)} в зоне {self.zone}")
        state, nodes = (dst, cost[dst][1]), [dst]
        while state in prev:
            state = prev[state]
            if state[0] != nodes[-1]:
                nodes.append(state[0])
        nodes.reverse()
        return nodes

    def line_clear(self, a: Point, b: Point) -> bool:
        """Прямая a–b идёт с запасом пути (с допуском ``line_slack_m``)."""
        length = math.dist(a, b)
        n = max(1, int(math.ceil(length / self.spec.check_step_m)))
        need = self.spec.path_clear_m - self.spec.line_slack_m
        return all(
            clear_of((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n), self.zone, self.obstacles) >= need
            for k in range(n + 1)
        )


def _pull(grid: _Grid, nodes: Sequence) -> tuple[list, int]:
    """Спрямить путь по узлам: вершины — узлы разворота, между ними прямая с запасом пути.

    Вернуть вершины после первого узла и число вершин без запаса разворота (прямая до ближайшего узла
    разворота не проходит — корпус повернёт в узле пути).
    """
    out, tight, i = [], 0, 0
    while i < len(nodes) - 1:
        pick = None
        for j in range(len(nodes) - 1, i, -1):
            last = j == len(nodes) - 1
            if (last or grid.turn(nodes[j])) and grid.line_clear(grid.xy(nodes[i]), grid.xy(nodes[j])):
                pick = j
                break
        if pick is None:
            pick = i + 1
            tight += 1
        out.append(nodes[pick])
        i = pick
    return out, tight


def _samples(points: Sequence[Point], step_m: float) -> list[Point]:
    """Точки ломаной с шагом не больше ``step_m`` — где лидар побывает по дороге."""
    out = list(points[:1])
    for a, b in zip(points, points[1:]):
        n = max(1, int(math.ceil(math.dist(a, b) / step_m)))
        out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
    return out


def plan_zone(
    zone: Rect,
    obstacles: Sequence[Rect],
    seen_from: Sequence[Point],
    start: Point,
    goal: Point,
    spec: ViewSpec = ViewSpec(),
) -> ZonePlan:
    """Путь внутри зоны от ``start`` через точки обзора к ``goal``: после него не видно только то, что
    не открыть ни из одной достижимой точки (или кусок меньше ``min_gain_cells``).

    ``seen_from`` — точки, где лидар уже был (путь въезда): видимое оттуда заново не снимается. Видимое по
    дороге к очередной точке обзора тоже считается: следующая точка выбирается под то, что осталось.
    ``start`` должен стоять с запасом разворота. ``goal`` вне сетки доезжается прямой.
    """
    grid = _Grid(zone, obstacles, start, spec)
    origin = (0, 0)
    if not grid.turn(origin):
        raise ValueError(f"старт {start} без запаса разворота {spec.turn_clear_m} м в зоне {zone}")
    reach, _ = grid.distances(origin)
    turn_nodes = [n for n in reach if grid.turn(n)]
    cells = free_cells(zone, obstacles, spec.grid_m)
    unseen = set(range(len(cells))) - seen_cells(cells, list(seen_from) + [start], obstacles, spec.view_range_m)
    before = len(cells) - len(unseen)
    step = max(1, spec.view_step)
    candidates = [n for n in turn_nodes if n[0] % step == 0 and n[1] % step == 0]
    opens = {
        n: frozenset(k for k in unseen if visible(grid.xy(n), cells[k], obstacles, spec.view_range_m))
        for n in candidates
    }
    state = {"here": origin, "tight": 0}
    views, vertices = [], []

    def go(node) -> None:
        """Доехать до узла: вершины пути и всё, что лидар увидит по дороге."""
        if node == state["here"]:
            return
        pulled, tight = _pull(grid, grid.path(state["here"], node))
        points = [grid.xy(state["here"])] + [grid.xy(n) for n in pulled]
        on_way = _samples(points, spec.grid_m)
        unseen.difference_update(
            [k for k in unseen if any(visible(p, cells[k], obstacles, spec.view_range_m) for p in on_way)]
        )
        vertices.extend(points[1:])
        state["here"], state["tight"] = node, state["tight"] + tight

    while unseen:
        dist, _ = grid.distances(state["here"])
        best = max(candidates, key=lambda n: (len(opens[n] & unseen), -dist.get(n, math.inf), n), default=None)
        if best is None or len(opens[best] & unseen) < spec.min_gain_cells:
            break
        views.append(best)
        go(best)
    goal_node = grid.nearest(goal, turn_nodes)
    go(goal_node)
    if math.dist(grid.xy(goal_node), goal) > 1e-6:
        # выход не на сетке: едем прямо в него с предыдущей вершины, если прямая чиста, иначе — от ближайшего узла
        before_last = vertices[-2] if len(vertices) > 1 else start
        if vertices and grid.line_clear(before_last, goal):
            vertices[-1] = goal
        else:
            vertices.append(goal)
    return ZonePlan(
        tuple((round(x, 3), round(y, 3)) for x, y in vertices),
        tuple((round(x, 3), round(y, 3)) for x, y in (grid.xy(n) for n in views)),
        len(cells),
        before,
        len(cells) - len(unseen),
        state["tight"],
    )
