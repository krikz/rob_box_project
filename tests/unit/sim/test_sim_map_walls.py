"""Стены целого этажа (ADR-0169 §2.6, #4369): что из плана нашлось и не выдумано ли лишнее.

``building_map.json`` — карта этажа ``building_floor``, которую rtabmap снял в Gazebo, обойдя мебель кругом;
``building_doors_map.json`` — та же, но в кабинеты робот только заглядывал: у столов видно одно лицо. ``cells`` — клетки
``/rtabmap/map``, int8, zlib и base64. Точки здесь — комплексные числа: повернуть — умножить.
"""

from __future__ import annotations

import base64
import cmath
import json
import math
import zlib
from pathlib import Path
from typing import Callable, Iterable, List, NamedTuple, Sequence, Set

import numpy as np
import pytest
from rob_box_perception.map_layer import GridView, Wall, find_walls
from rob_box_sim.geometry2d import Box

from rob_box_sim import building_floor as bf

UNKNOWN, FREE, OCCUPIED = -1, 0, 100

WALL_NAMES = ("outer_", "vestibule_", "corridor_", "partition_")
WALLS = [box for box in bf.floor_boxes() if box.name.startswith(WALL_NAMES)]
FURNITURE = [box for box in bf.floor_boxes() if box not in WALLS]
WALKED, LOOKED_IN = "building_map.json", "building_doors_map.json"
#: Что на карте, снятой от дверей, от стены не отличить: длиннее шкафа, приставлено к нему или видно сквозь щели.
LIKE_A_WALL = {"hall_reception", "aud_101_desks_1", "aud_102_desks_1", "library_shelf_1", "library_shelf_2"}
LIKE_A_WALL |= {"dean_desk", "canteen_table_5_5"}


class Floor(NamedTuple):
    """Карта этажа, как из её кадра попасть в план и какая мебель на ней похожа на стену."""

    grid: GridView
    to_plan: Callable[[np.ndarray], np.ndarray]
    like_a_wall: Set[str]


def scanned(name: str = WALKED, turn_deg: float = 0.0, lost: float = 0.0) -> Floor:
    """Карта из Gazebo, повёрнутая вокруг своей середины; доли ``lost`` занятых клеток лидар недосчитался."""
    record = json.loads((Path(__file__).parent / name).read_text(encoding="utf-8"))
    cell, height, width = record["resolution"], record["height"], record["width"]
    cells = np.frombuffer(zlib.decompress(base64.b64decode(record["cells"])), dtype=np.int8).reshape(height, width)
    corner = complex(record["origin_x"], record["origin_y"])
    turn, middle = cmath.rect(1.0, math.radians(turn_deg)), corner + complex(width, height) * cell / 2.0
    side = math.ceil(math.hypot(width, height))
    at = (np.arange(side) - side / 2.0 + 0.5) * cell

    def to_plan(points: np.ndarray) -> np.ndarray:
        return points / turn + middle

    source = (to_plan(at + 1j * at[:, None]) - corner) / cell
    column, row = np.floor(source.real).astype(int), np.floor(source.imag).astype(int)
    known = (column >= 0) & (column < width) & (row >= 0) & (row < height)
    turned = np.full((side, side), UNKNOWN)
    turned[known] = cells[row[known], column[known]]
    turned[(turned == OCCUPIED) & (np.random.default_rng(0).random(turned.shape) < lost)] = FREE
    begin = -side / 2.0 * cell
    like_a_wall = LIKE_A_WALL if name == LOOKED_IN else set()
    return Floor(GridView(cell, begin, begin, side, side, turned.ravel().tolist()), to_plan, like_a_wall)


def occupied(floor: Floor) -> np.ndarray:
    """Середины занятых клеток в плане."""
    grid = floor.grid
    row, column = np.nonzero(np.reshape(grid.cells, (grid.height, grid.width)) == OCCUPIED)
    centre = (column + 0.5 + 1j * (row + 0.5)) * grid.resolution
    return floor.to_plan(centre + complex(grid.origin_x, grid.origin_y))


def on(points: np.ndarray, boxes: Iterable[Box]) -> np.ndarray:
    """Какие точки лежат на этих предметах плана; карта Gazebo точна до 10 см."""
    hits = [
        (np.abs(points.real - box.cx) <= box.sx / 2.0 + 0.1) & (np.abs(points.imag - box.cy) <= box.sy / 2.0 + 0.1)
        for box in boxes
    ]
    return np.any(hits, axis=0)


def away(points: np.ndarray, begin: complex, end: complex) -> np.ndarray:
    """Как далеко точки от отрезка."""
    share = np.clip(((points - begin) / (end - begin)).real, 0.0, 1.0)
    return np.abs(points - begin - share * (end - begin))


def ends(floor: Floor, wall: Wall) -> Sequence[complex]:
    return floor.to_plan(np.array([complex(wall.x1, wall.y1), complex(wall.x2, wall.y2)]))


def alone(box: Box) -> bool:
    """Стоит посреди комнаты: до стен больше 40 см."""
    return not any(
        abs(box.cx - wall.cx) < (box.sx + wall.sx) / 2.0 + 0.4
        and abs(box.cy - wall.cy) < (box.sy + wall.sy) / 2.0 + 0.4
        for wall in WALLS
    )


def path(found: Iterable[Sequence[complex]]) -> np.ndarray:
    """Точки вдоль отрезков, через каждые пять сантиметров."""
    return np.concatenate([np.linspace(begin, end, round(abs(end - begin) / 0.05)) for begin, end in found])


@pytest.fixture(
    scope="module",
    params=[
        (WALKED, 0.0, 0.0),
        (WALKED, 30.0, 0.0),
        (WALKED, 30.0, 0.2),
        (LOOKED_IN, 0.0, 0.0),
        (LOOKED_IN, 30.0, 0.2),
    ],
    ids=["как снята", "под углом", "под углом и рваная", "от дверей", "от дверей, под углом и рваная"],
)
def floor(request) -> Floor:
    return scanned(*request.param)


@pytest.fixture(scope="module")
def found(floor) -> List[Sequence[complex]]:
    return [ends(floor, wall) for wall in find_walls(floor.grid)]


def test_walls_of_the_plan_are_found(floor, found):
    """Почти каждая клетка, которую лидар увидел на стене, лежит на найденном отрезке."""
    cells = occupied(floor)
    cells = cells[on(cells, WALLS)]
    nearest = np.min([away(cells, begin, end) for begin, end in found], axis=0)
    assert np.mean(nearest < 0.15) > 0.98


def test_nothing_is_made_up(found):
    """Где отрезок лежит не на стене, там вплотную к ней стоит вещь."""
    assert np.mean(on(path(found), WALLS + FURNITURE)) > 0.99


def test_furniture_in_the_middle_of_a_room_is_not_a_wall(floor, found):
    along = path(found)
    assert {box.name for box in FURNITURE if alone(box) and on(along, [box]).any()} <= floor.like_a_wall
