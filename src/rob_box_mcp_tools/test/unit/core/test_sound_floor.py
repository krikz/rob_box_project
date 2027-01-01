"""План пола: где робот встанет послушать, где может стоять источник и каким путём приходит звук."""

from __future__ import annotations

import math

import numpy as np
import pytest

from rob_box_mcp_tools.core.map_item_approach import Body
from rob_box_mcp_tools.core.sound_floor import REACH_M, CostGrid, Floor

#: Две комнаты и дверь между ними: знак - полметра, стены «#», низ рисунка - y = 0.
HOME = """
###################
#........#........#
#........#........#
#........#........#
#.................#
#.................#
#........#........#
#........#........#
#........#........#
###################
"""
SQUARE_M, CELL_M = 0.5, 0.05
BODY = Body(radius_m=0.47, cost_limit=165)
DOOR = (4.75, 2.5)


def grid_of(plan=HOME):
    """Костмап такого дома: ближе 0,33 м от стены робот не помещается, ближе 0,48 - не повернётся."""
    rows = plan.split()[::-1]
    per = round(SQUARE_M / CELL_M)
    x, y = np.meshgrid(
        *[CELL_M * (np.arange(per * count) + 0.5) for count in (len(rows[0]), len(rows))], indexing="ij"
    )
    away = np.full(x.shape, np.inf)
    for row, line in enumerate(rows):
        for column in (place for place, sign in enumerate(line) if sign == "#"):
            left, low = column * SQUARE_M, row * SQUARE_M
            aside = np.maximum(0.0, np.maximum(left - x, x - left - SQUARE_M))
            along = np.maximum(0.0, np.maximum(low - y, y - low - SQUARE_M))
            away = np.minimum(away, np.hypot(aside, along))
    costs = np.select([away <= 0.0, away < 0.33, away < 0.48], [254, 253, 200], 0)
    return CostGrid((0.0, 0.0), CELL_M, costs.astype(np.uint8))


@pytest.fixture(scope="module")
def home():
    return Floor.around(grid_of(), (2.5, 2.0), BODY)


def heard_from(floor, ear, source):
    """Точка, из которой слышен ``source``, и длина пути звука."""
    far, doors = floor.paths(*ear)
    door = doors.ravel()[floor.foot[floor.cell(source)]]
    return (floor.x.ravel()[door], floor.y.ravel()[door]), far[floor.cell(source)]


def test_a_sound_in_this_room_is_heard_where_it_is(home):
    door, far = heard_from(home, (1.5, 1.5), (4.0, 3.5))
    assert door == pytest.approx((4.0, 3.5), abs=0.1)
    assert far == pytest.approx(math.dist((1.5, 1.5), (4.0, 3.5)), abs=0.1)


def test_a_sound_in_the_next_room_is_heard_from_the_door(home):
    ear, source = (1.5, 1.0), (7.0, 1.0)
    door, far = heard_from(home, ear, source)
    assert math.dist(door, DOOR) < 0.8
    assert math.dist(ear, source) < far < math.dist(ear, DOOR) + math.dist(DOOR, source) + 0.5


def test_behind_a_closed_door_the_sound_has_no_way():
    shut = Floor.around(grid_of(HOME.replace("#.................#", "#........#........#")), (2.5, 2.0), BODY)
    door, far = heard_from(shut, (1.5, 1.0), (7.0, 4.0))
    assert math.isinf(far) and door == pytest.approx((7.0, 4.0), abs=0.1), "пути нет - считаем, что слышно сквозь стену"


def test_a_pinhole_in_the_wall_is_not_a_door():
    """На снятой карте в стене бывают пропуски в клетку-другую: сквозь них не слышно, путь - через дверь."""
    grid = grid_of()
    costs = grid.costs.copy()
    costs[90:100, 20:23] = 253
    leaky = Floor.around(CostGrid(grid.low, grid.cell_m, costs), (2.5, 2.0), BODY)
    door, _ = heard_from(leaky, (3.5, 1.0), (7.0, 1.0))
    assert math.dist(door, DOOR) < 0.8


def test_the_robot_listens_where_it_can_turn_around(home):
    grid = grid_of()
    assert len(home.spots) > 20
    for x, y in home.spots:
        assert grid.costs[int(x / CELL_M), int(y / CELL_M)] <= BODY.cost_limit
    middle = min(home.spots, key=lambda spot: math.dist(spot, (2.5, 2.5)))
    assert grid.costs[int(middle[0] / CELL_M), int(middle[1] / CELL_M)] == 0


def test_a_source_stands_on_the_floor_or_just_beside_it(home):
    inside, beside = home.foot[home.cell((2.0, 2.0))], home.foot[home.cell((0.3, 2.0))]
    assert inside == home.own[home.cell((2.0, 2.0))]
    assert home.x.ravel()[beside] == pytest.approx(0.65, abs=0.06), "в стене у самой комнаты: слышно из комнаты"
    assert home.foot[home.cell((-1.5, 2.0))] == -1, "за краем карты не ищем"


def test_the_plan_is_where_the_map_is():
    grid = grid_of()
    floor = Floor.around(CostGrid((-3.0, -7.0), grid.cell_m, grid.costs), (-1.0, -5.5), BODY)
    assert -4.5 < floor.x.min() < -3.5 and 7.0 < floor.x.max() < 8.5, "вся карта и чуть-чуть за её краем"
    assert heard_from(floor, (-1.5, -6.0), (4.0, -6.0))[0] == pytest.approx((DOOR[0] - 3.0, DOOR[1] - 7.0), abs=0.8)


def test_a_long_corridor_is_cut_around_the_robot():
    long = CostGrid((0.0, 0.0), 0.05, np.zeros((2000, 40), np.uint8))
    floor = Floor.around(long, (50.0, 1.0), BODY)
    assert floor.x.min() > 50.0 - REACH_M - 1.0 and floor.x.max() < 50.0 + REACH_M + 2.0
