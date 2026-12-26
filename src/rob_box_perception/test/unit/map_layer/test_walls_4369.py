"""Стены по сетке карты (ADR-0169 §2.6, #4369). Целый этаж — ``tests/unit/sim/test_sim_map_walls.py``."""

from __future__ import annotations

import math
from array import array
from typing import List, Tuple

import numpy as np
import pytest

from rob_box_perception.map_layer import GridView, WallParams, find_walls, walls

UNKNOWN, FREE, WALL = -1, 0, 100
CELL_M = 0.05

#: Пол, на нём одна стена в две клетки, а что за ней — лидар не видел.
FLOOR = (-3.5, -3.5, 3.5, 2.0, FREE)
ONE_WALL = (-3.0, 2.0, 3.0, 2.1, WALL)


def plan(*marks: Tuple[float, ...], turn_deg: float = 0.0, cell: float = CELL_M, side_m: float = 10.0) -> GridView:
    """Сетка плана, повёрнутого вокруг нуля. ``marks`` — прямоугольники (x1, y1, x2, y2, значение), поздний — поверх."""
    side = round(side_m / cell)
    at = (np.arange(side) + 0.5) * cell - side_m / 2.0
    x, y = np.meshgrid(at, at)
    turn = math.radians(turn_deg)
    along, across = x * math.cos(turn) + y * math.sin(turn), y * math.cos(turn) - x * math.sin(turn)
    cells = np.full((side, side), UNKNOWN)
    for x1, y1, x2, y2, value in marks:
        cells[(along > x1) & (along < x2) & (across > y1) & (across < y2)] = value
    return GridView(cell, -side_m / 2.0, -side_m / 2.0, side, side, array("b", cells.ravel().tolist()))


def thing(x1: float, y1: float, x2: float, y2: float) -> List[Tuple[float, ...]]:
    """Предмет глазами лидара: край занят, что внутри — неизвестно."""
    return [(x1, y1, x2, y2, WALL), (x1 + CELL_M, y1 + CELL_M, x2 - CELL_M, y2 - CELL_M, UNKNOWN)]


def pieces(*marks: Tuple[float, ...]) -> List[Tuple[float, float]]:
    """Какие куски ``ONE_WALL`` нашлись: от какого x до какого. Других стен быть не должно."""
    found = find_walls(plan(FLOOR, ONE_WALL, *marks))
    assert all((wall.y1, wall.y2) == pytest.approx((2.05, 2.05), abs=0.03) for wall in found)
    return sorted((wall.x1, wall.x2) for wall in found)


def near(*ends: float):
    return pytest.approx(ends, abs=0.05)


@pytest.mark.parametrize("turn_deg", [0.0, 17.0, 45.0, 73.0])
def test_room_has_four_walls(turn_deg):
    """Комната стоит на карте как угодно: стен четыре, каждая на своём месте и от угла до угла."""
    found = find_walls(plan((-3.1, -2.1, 3.1, 2.1, WALL), (-3.0, -2.0, 3.0, 2.0, FREE), turn_deg=turn_deg))
    turn = math.radians(turn_deg)
    corners = [
        (x * math.cos(turn) - y * math.sin(turn), x * math.sin(turn) + y * math.cos(turn))
        for x, y in ((-3.05, -2.05), (3.05, -2.05), (3.05, 2.05), (-3.05, 2.05))
    ]
    assert len(found) == 4
    for begin, end in map(sorted, zip(corners, corners[1:] + corners[:1])):
        assert [wall for wall in found if wall == pytest.approx((*begin, *end), abs=0.25)]


@pytest.mark.parametrize(
    "grid",
    [
        GridView(CELL_M, 0.0, 0.0, 0, 0, ()),
        plan(),
        plan(FLOOR),
        plan(FLOOR, (0.0, 0.0, 0.05, 0.05, WALL)),
        plan(FLOOR, (-0.4, 2.0, 0.4, 2.1, WALL)),
    ],
    ids=["карты нет", "ничего не видели", "чистый пол", "одна клетка", "короче метра"],
)
def test_no_walls(grid):
    assert find_walls(grid) == ()


@pytest.mark.parametrize("begin, end", [(-2.0, 1.95), (-2.0, 2.0), (-1.95, 2.0)])
def test_wall_is_as_long_as_its_cells(begin, end):
    (wall,) = find_walls(plan(FLOOR, (begin, 0.0, end, 0.1, WALL)))
    assert tuple(wall) == pytest.approx((begin, 0.05, end, 0.05), abs=0.001)


def test_ends_are_told_to_a_centimetre():
    """Точнее незачем: клетка — пять, а лишние цифры едут по радио."""
    found = find_walls(plan(FLOOR, (-1.0, -1.0, 1.0, -0.9, WALL), (-2.0, 0.5, 2.0, 0.6, WALL), ONE_WALL, turn_deg=17.0))
    assert sorted(round(wall.length_m) for wall in found) == [2, 4, 6]
    assert all(round(end, 2) == end for wall in found for end in wall)


@pytest.mark.parametrize("door", [(0.0, 0.8), (-0.8, 0.0)])
def test_door_cuts_the_wall(door):
    assert pieces((door[0], 2.0, door[1], 2.1, FREE)) == [near(-3.0, door[0]), near(door[1], 3.0)]


def test_niche_does_not_cut_the_wall():
    assert pieces((0.0, 2.0, 0.4, 2.1, FREE)) == [near(-3.0, 3.0)]


def shadowed(x1: float, x2: float, y: float) -> List[Tuple[float, ...]]:
    """Вещь, которую лидар видел только спереди: лицо занято, а вся тень за ней, до ``ONE_WALL``, — неизвестно."""
    return [(x1, y, x2, y + CELL_M, WALL), (x1, y + CELL_M, x2, 2.1, UNKNOWN)]


@pytest.mark.parametrize("turn_deg", [0.0, 17.0, 45.0])
@pytest.mark.parametrize(
    "thing_seen",
    [shadowed(-1.0, 1.0, 1.1), shadowed(-0.7, 0.7, -0.5), shadowed(-1.2, 1.2, 0.0)],
    ids=["диван у стены", "стол от двери", "шкаф посреди комнаты"],
)
def test_front_of_a_thing_is_not_a_wall(thing_seen, turn_deg):
    """Обойти её можно с обоих концов, а что за ней — не видно. Стена за ней при этом есть и не рвётся."""
    (wall,) = find_walls(plan(FLOOR, ONE_WALL, *thing_seen, turn_deg=turn_deg))
    assert wall.length_m == pytest.approx(6.0, abs=0.1)


@pytest.mark.parametrize(
    "marks, lengths",
    [
        ([(-1.1, -1.1, 1.1, 1.1, WALL), (-1.0, -1.0, 1.0, 1.0, FREE)], [1.7, 1.7, 2.2, 2.2]),
        (
            [FLOOR, (-3.6, -3.5, -3.5, 2.0, WALL), (-3.5, 0.0, -1.5, 0.1, WALL), (-3.5, 0.1, -1.5, 2.0, UNKNOWN)],
            [1.9, 5.5],
        ),
        ([FLOOR, *shadowed(-1.5, 1.5, 0.0)], [3.0]),
    ],
    ids=["комната два на два", "перегородка от стены", "длиннее шкафа"],
)
def test_short_wall_that_cannot_be_walked_around_is_a_wall(marks, lengths):
    """За ней тоже ничего не видно, но по концам — другая стена. Длинного ряда от стены не отличить, и он — она."""
    assert sorted(wall.length_m for wall in find_walls(plan(*marks))) == pytest.approx(lengths, abs=0.1)


@pytest.mark.parametrize(
    "hidden, seen",
    [((-2.0, 2.0), [near(-3.0, -2.0), near(2.0, 3.0)]), ((0.8, 2.8), [near(-3.0, 0.8)])],
    ids=["четыре метра за шкафами", "по ту сторону — клочок"],
)
def test_wall_is_not_made_up(hidden, seen):
    assert pieces((hidden[0], 2.0, hidden[1], 2.1, UNKNOWN)) == seen


@pytest.mark.parametrize(
    "furniture",
    [
        thing(-1.0, -0.5, 1.0, 0.5),
        [(-1.0, -0.5, 1.0, 0.5, WALL)],
        thing(-1.2, 0.0, 1.2, 0.4),
        [(-2.0 + 0.4 * leg, 0.0, -1.9 + 0.4 * leg, 0.1, WALL) for leg in range(10)],
    ],
    ids=["стол", "сундук", "стеллаж", "ряд ножек"],
)
def test_furniture_in_the_room_is_not_a_wall(furniture):
    assert pieces(*furniture) == [near(-3.0, 3.0)]


@pytest.mark.parametrize("partition, table", [((-3.5, 0.0), (0.0, 1.5)), ((0.0, 3.5), (-1.5, 0.0))])
def test_table_by_the_corner_of_a_partition_is_furniture(partition, table):
    """Углом клетки стол касается перегородки: на карте, снятой наискось, так сходится и щель между ними."""
    begin, end = partition
    (wall,) = find_walls(plan(FLOOR, (begin, 0.0, end, 0.1, WALL), *thing(table[0], -1.5, table[1], 0.0)))
    assert tuple(wall) == pytest.approx((begin, 0.05, end, 0.05), abs=0.15)


def test_partition_goes_on_behind_a_cabinet():
    """Шкаф прислонён к перегородке посреди комнаты: сам он не стена, а она за ним не кончается."""
    (wall,) = find_walls(plan(FLOOR, (-2.5, 0.0, 2.5, 0.1, WALL), *thing(-0.6, -0.5, 0.6, 0.0)))
    assert tuple(wall) == near(-2.5, 0.05, 2.5, 0.05)


def test_block_of_a_building_has_walls():
    """Шахта лифта посреди холла: внутри лидар не был, но она с комнату — не мебель."""
    found = find_walls(plan(FLOOR, *thing(-1.5, -1.5, 1.5, 1.5)))
    assert [wall.length_m for wall in found] == [pytest.approx(3.0, abs=0.6)] * 4


@pytest.mark.parametrize("piece_m", [1.2, 5.0], ids=["простенок между дверями", "перегородка"])
def test_thin_wall_stands_alone(piece_m):
    """Ни с чем не соединена, но тонкая: мебель такой не бывает."""
    (wall,) = find_walls(plan(FLOOR, (-piece_m / 2.0, 0.0, piece_m / 2.0, 0.1, WALL)))
    assert tuple(wall) == near(-piece_m / 2.0, 0.05, piece_m / 2.0, 0.05)


def test_ragged_wall_is_one_wall():
    """Каждой третьей клетки лидар недосчитался."""
    assert pieces(*((x / 100.0, 2.0, x / 100.0 + CELL_M, 2.1, FREE) for x in range(-290, 300, 15))) == [near(-3.0, 3.0)]


@pytest.mark.parametrize("turn_deg", [0.0, 20.0, 45.0])
@pytest.mark.parametrize("inside", [WALL, UNKNOWN], ids=["сплошная", "два края"])
def test_thick_wall_is_told_once(turn_deg, inside):
    """Стену в 20 см лидар видел с обеих сторон."""
    marks = (FLOOR, (-3.0, 2.0, 3.0, 2.2, WALL), (-3.0, 2.05, 3.0, 2.15, inside))
    assert [round(wall.length_m) for wall in find_walls(plan(*marks, turn_deg=turn_deg))] == [6]


def test_wall_on_the_edge_of_the_map():
    """Дальше стены карты нет: крайняя строка сетки — она и есть."""
    (wall,) = find_walls(plan((-5.0, -5.0, 5.0, 4.95, FREE), (-5.0, 4.95, 5.0, 5.0, WALL)))
    assert tuple(wall) == near(-5.0, 4.975, 5.0, 4.975)


@pytest.mark.parametrize("turn_deg", [0.0, 10.0, 30.0, 45.0])
def test_coarse_map(turn_deg):
    """Клетка крупнее толщины стены: стена находится и здесь, и один раз."""
    grid = plan((-6.0, -6.0, 6.0, 1.8, FREE), (-6.0, 1.8, 6.0, 2.3, WALL), cell=0.5, side_m=18.0, turn_deg=turn_deg)
    assert [wall.length_m for wall in find_walls(grid)] == [pytest.approx(12.0, abs=1.0)]


def test_speckles_do_not_keep_the_node_busy(monkeypatch):
    """В мелких пятнах прямых тысячи, а стен нет. Без предела промахов счёт на карте этажа шёл минуту."""
    tried = []
    reject = walls._Votes.reject
    monkeypatch.setattr(walls._Votes, "reject", lambda votes: tried.append(reject(votes)))
    speckles = np.where(np.random.default_rng(0).random(200 * 200) < 0.1, WALL, FREE).tolist()
    assert find_walls(GridView(CELL_M, 0.0, 0.0, 200, 200, speckles)) == ()
    assert len(tried) == 100


def test_wrong_params_are_refused():
    with pytest.raises(ValueError, match="door_m"):
        WallParams(door_m=1.0)
