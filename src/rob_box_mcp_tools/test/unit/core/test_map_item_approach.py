"""Где встать у предмета карты (#4369, ADR-0169 §2.5).

Контракт:
  1. По цене клетки глобального костмапа видно, помещается ли на ней корпус при любом развороте.
  2. Место - с той стороны, откуда предмет видели, лицом к нему; чем дальше от неё вбок, тем больше оставлено на
     невидимую часть.
  3. Место за стеной от предмета не годится. Стена - когда с места не видно ни одной точки луча, которым предмет
     видели; столик перед диваном и край самого дивана - не стена.
  4. Из мест - то, до которого дешевле доехать; на вопрос о дороге хватает одного ответа на сторону. Доехать можно, а
     встать нельзя - место подальше с той же стороны. Планировщик молчит - первое, дорогу решит Nav2.
"""

from __future__ import annotations

import math
import random
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from rob_box_mcp_tools.core import map_item_approach as approach

pytestmark = pytest.mark.unit

NAV2_PARAMS = Path(__file__).resolve().parents[5] / "docker/main/config/nav2/nav2_params.yaml"

BODY = approach.Body(radius_m=0.5, cost_limit=150)


def an_item(x=0.0, y=0.0, extent_m=0.0, seen_from=()):
    """Предмет слоя - только поля, которые читает модуль; ``seen_from`` - точки, откуда его видели."""
    views = [{"x": view_x, "y": view_y, "yaw": 0.0} for view_x, view_y in seen_from]
    return {"x": x, "y": y, "extent_m": extent_m, "seen_from": views}


def side_of(item, stand):
    """С какой стороны предмета место, градусы."""
    return math.degrees(math.atan2(stand.y - item["y"], stand.x - item["x"]))


def distance_to(item, stand):
    return math.dist((stand.x, stand.y), (item["x"], item["y"]))


# --- Корпус ----------------------------------------------------------------------------------------------------------


def global_costmap():
    """Глобальный костмап робота."""
    params = yaml.safe_load(NAV2_PARAMS.read_text(encoding="utf-8"))
    costmap = params["global_costmap"]["global_costmap"]["ros__parameters"]
    layer = costmap["inflation_layer"]
    return costmap["footprint"], costmap["footprint_padding"], layer["cost_scaling_factor"], layer["inflation_radius"]


def inflation_cost(distance, inscribed, scaling):
    """Цена клетки в ``distance`` от препятствия (``nav2_costmap_2d::InflationLayer::computeCost``)."""
    return 253 if distance <= inscribed else int(252 * math.exp(-scaling * (distance - inscribed)))


#: Вырез спереди: прямая, на которой лежит его бок, проходит в 0.1 м от центра, а сам бок - дальше.
NOTCHED = "[[0.5, 0.4], [0.5, 0.1], [0.2, 0.1], [0.2, -0.1], [0.5, -0.1], [0.5, -0.4], [-0.5, -0.4], [-0.5, 0.4]]"


@pytest.mark.parametrize(
    "costmap, inscribed, circumscribed",
    [
        (global_costmap(), 0.3325, 0.4730),
        (("[[0.3, 0.4], [0.3, -0.4], [-0.3, -0.4], [-0.3, 0.4]]", 0.0, 3.0, 1.5), 0.3, 0.5),
        (("[[0.3, 0.4], [0.3, -0.4], [-0.3, -0.4], [-0.3, 0.4]]", 0.1, 5.0, 0.7), 0.4, math.hypot(0.4, 0.5)),
        (("[[0.6, 0.2], [0.6, -0.2], [-0.1, -0.2], [-0.1, 0.2]]", 0.0, 3.0, 1.5), 0.1, math.hypot(0.6, 0.2)),
        ((NOTCHED, 0.0, 3.0, 1.5), 0.2, math.hypot(0.5, 0.4)),
    ],
    ids=["robot", "bare", "padded", "off-centre", "notched"],
)
def test_cost_tells_whether_the_body_fits_at_any_heading(costmap, inscribed, circumscribed):
    body = approach.body_of(*costmap)
    assert body.radius_m == pytest.approx(circumscribed, abs=1e-3)
    scaling = costmap[2]
    assert inflation_cost(circumscribed + 0.005, inscribed, scaling) <= body.cost_limit
    assert inflation_cost(circumscribed - 0.02, inscribed, scaling) > body.cost_limit


@pytest.mark.parametrize("footprint", ["", "[]", "[1, 2]", "[[0.3], [0.4]]", "robot_radius"])
def test_unreadable_footprint_is_no_body(footprint):
    assert approach.body_of(footprint, 0.0, 3.0, 1.5) is None


def test_inflation_narrower_than_the_body_cannot_tell():
    """За краем раздувания цена - ноль: в 0.45 м от стены корпус с радиусом 0.5 не повернуть, а цена это скрыла бы."""
    footprint = "[[0.3, 0.4], [0.3, -0.4], [-0.3, -0.4], [-0.3, 0.4]]"
    assert approach.body_of(footprint, 0.0, 3.0, 0.45) is None


def test_body_fits_up_to_the_limit_and_never_on_an_unknown_cell():
    assert BODY.fits(BODY.cost_limit)
    assert not BODY.fits(BODY.cost_limit + 1)
    assert not approach.Body(radius_m=0.5, cost_limit=252).fits(approach.UNKNOWN_COST)


# --- Места -----------------------------------------------------------------------------------------------------------


def test_places_face_the_item_and_go_from_the_nearest():
    item = an_item(4.0, -1.0, extent_m=1.0)
    stands = approach.places(item, BODY)
    assert len(stands) == approach.SIDES * len(approach.GAPS_M)
    for stand in stands:
        looks_at = (stand.x + math.cos(stand.heading), stand.y + math.sin(stand.heading))
        assert distance_to(item, SimpleNamespace(x=looks_at[0], y=looks_at[1])) == pytest.approx(
            distance_to(item, stand) - 1.0
        )
    first_side = stands[: len(approach.GAPS_M)]
    assert [stand.gap_m for stand in first_side] == list(approach.GAPS_M)
    assert len({stand.heading for stand in first_side}) == 1


def test_item_seen_from_nowhere_is_surrounded_at_its_half_width():
    """Откуда предмет видели, неизвестно - значит, и какой стороной он к роботу."""
    item = an_item(extent_m=1.0)
    for stand in approach.places(item, BODY):
        assert distance_to(item, stand) == pytest.approx(0.5 + BODY.radius_m + stand.gap_m)


@pytest.mark.parametrize(
    "seen_from, sides",
    [
        ([(3.0, 0.0)], {-45, -30, -15, 0, 15, 30, 45}),
        ([(3.0, 0.0), (0.0, 3.0)], {-45, -30, -15, 0, 15, 30, 45, 60, 75, 90, 105, 120, 135}),
        ([(-3.0, 0.0)], {135, 150, 165, 180, -165, -150, -135}),
    ],
)
def test_robot_stands_where_the_item_was_looked_at(seen_from, sides):
    """Сзади у дивана стена, и слой её не знает: подъезжать можно только оттуда, откуда на него уже смотрели."""
    item = an_item(extent_m=1.0, seen_from=seen_from)
    found = {round(side_of(item, stand)) for stand in approach.places(item, BODY)}
    assert {side if side != -180 else 180 for side in found} == sides


def test_room_is_left_for_the_part_the_camera_did_not_see():
    """Точка предмета - на ближней к камере поверхности: спереди край в самой точке, сбоку - дальше."""
    item = an_item(extent_m=2.0, seen_from=[(5.0, 0.0)])
    edges = {
        round(side_of(item, stand)): distance_to(item, stand) - BODY.radius_m - stand.gap_m
        for stand in approach.places(item, BODY)
    }
    assert edges[0] == pytest.approx(0.0)
    assert edges[45] == pytest.approx(1.0 - math.cos(math.radians(45.0)))
    assert edges[0] < edges[15] < edges[30] < edges[45]


# --- Робот уже у предмета --------------------------------------------------------------------------------------------


def test_robot_next_to_the_item_stays_and_turns():
    item = an_item(2.0, 0.0, extent_m=1.0, seen_from=[(0.0, 0.0)])
    here = approach.own_place(item, BODY, (1.3, 0.0))
    assert (here.x, here.y) == (1.3, 0.0)
    assert here.heading == pytest.approx(0.0)
    assert here.gap_m == pytest.approx(0.2)


@pytest.mark.parametrize(
    "robot",
    [
        (2.0 - BODY.radius_m - 0.40, 0.0),
        (2.0 - BODY.radius_m + 0.05, 0.0),
        (2.8, 0.0),
    ],
    ids=["too far", "item inside the body", "behind"],
)
def test_robot_elsewhere_has_to_drive(robot):
    item = an_item(2.0, 0.0, extent_m=0.2, seen_from=[(0.0, 0.0)])
    assert approach.own_place(item, BODY, robot) is None


def test_robot_touching_the_supposed_edge_has_no_gap():
    """Сбоку край предмета только предполагается; отрицательного зазора не бывает."""
    item = an_item(extent_m=2.0, seen_from=[(5.0, 0.0)])
    side = math.radians(45.0)
    robot = (0.6 * math.cos(side), 0.6 * math.sin(side))
    assert approach.own_place(item, BODY, robot).gap_m == 0.0


# --- За стеной -------------------------------------------------------------------------------------------------------


def costmap(*boxes):
    """Цены с препятствиями-прямоугольниками ``(x от, y от, x до, y до)``; вокруг них дорого, но не занято."""

    def cost(x, y):
        taken = any(left <= x <= right and low <= y <= high for left, low, right, high in boxes)
        return 254 if taken else 253

    return lambda points: [cost(x, y) for x, y in points]


#: Стена сверху вдоль луча, которым предмет видели: от -1 до 2.5 м, в 1 м от него.
WALL = (-1.0, 1.0, 2.5, 1.1)


def is_walled_off(place, boxes, seen_from):
    stand = approach.Stand(*place, heading=0.0, gap_m=0.1)
    return approach.walled_off(an_item(seen_from=seen_from), stand, costmap(*boxes))


@pytest.mark.parametrize("place, walled", [((1.0, 1.6), True), ((1.0, 0.8), False)], ids=["behind", "this side"])
def test_place_behind_a_wall(place, walled):
    """Раковина у стены: место за стеной, в соседней комнате, к ней ближе, чем кажется по прямой."""
    assert is_walled_off(place, [WALL], seen_from=[(3.0, 0.0)]) is walled


def test_end_of_the_wall_does_not_open_the_place_behind_it():
    """Видели предмет издали, оттуда, где стена уже кончилась: место за ней видно, а предмет с места - нет."""
    assert is_walled_off((1.0, 1.6), [WALL], seen_from=[(6.0, 0.0)])


def test_wall_behind_the_back_of_the_one_who_looked():
    """Видели в упор, за спиной стена: место за ней дальше от предмета, чем были глаза."""
    assert is_walled_off((2.0, 0.0), [(1.0, -5.0, 1.1, 5.0)], seen_from=[(0.8, 0.0)])


@pytest.mark.parametrize(
    "box", [(0.5, -0.3, 1.0, 0.3), (-1.0, -1.0, 0.5, 1.0)], ids=["coffee table in front", "depth of the couch"]
)
def test_furniture_is_not_a_wall(box):
    assert not is_walled_off((2.0, 0.0), [box], seen_from=[(3.0, 0.0)])


def test_the_nearest_of_the_looks_is_compared():
    """Перегородка отделяет место от одного взгляда, но не от другого, что ближе к нему."""
    shelf = (0.1, 0.5, 5.0, 0.6)
    assert is_walled_off((0.2, 1.5), [shelf], seen_from=[(3.0, 0.0)])
    for looks in ([(3.0, 0.0), (0.0, 3.0)], [(0.0, 3.0), (3.0, 0.0)]):
        assert not is_walled_off((0.2, 1.5), [shelf], seen_from=looks)


def test_item_seen_from_nowhere_has_nothing_to_compare_with():
    def nobody_asks(points):
        raise AssertionError(points)

    assert not approach.walled_off(an_item(), approach.Stand(2.0, 0.0, 0.0, 0.1), nobody_asks)


# --- Где робот остановится -------------------------------------------------------------------------------------------


def test_nav2_stops_the_robot_short_of_the_place():
    path = [(0.0, 0.0), (1.0, 0.0), (1.8, 0.0), (1.9, 0.0), (2.0, 0.0)]
    assert approach.stop_of(path, 0.25) == (1.8, 0.0)
    assert approach.stop_of(path[-1:], 0.25) == (2.0, 0.0)


# --- Выбор места -----------------------------------------------------------------------------------------------------


TIGHT = "встать нельзя"


class Planner:
    """Планировщик: ``paths`` - длина пути до места, ``None`` - пути нет, ``TIGHT`` - путь есть, а встать негде;
    ``silent_after`` - дальше молчит."""

    def __init__(self, paths, silent_after=math.inf):
        self._paths = paths
        self._silent_after = silent_after
        self.asked = []

    def __call__(self, stand):
        self.asked.append(stand)
        if len(self.asked) > self._silent_after:
            return SimpleNamespace(reachable=None, length_m=0.0)
        length = self._paths[stand]
        if length is TIGHT:
            return None
        return SimpleNamespace(reachable=length is not None, length_m=length or 0.0)


def in_time():
    return False


ROBOT = (0.0, 0.0)
NEAR = approach.Stand(2.0, 0.0, 0.0, 0.10)
MIDDLE = approach.Stand(3.0, 0.0, 0.1, 0.10)
FAR = approach.Stand(6.0, 0.0, 0.2, 0.10)


def test_shortest_path_wins_over_the_straight_line():
    """До ближнего места - кругом через соседнюю комнату. Дальнее не спрашивают: оно и по прямой дальше найденного."""
    planner = Planner({NEAR: 9.0, MIDDLE: 3.5, FAR: 6.0})
    route = approach.best([FAR, MIDDLE, NEAR], ROBOT, planner, in_time)
    assert route == approach.Route(MIDDLE, 3.5, 2)
    assert planner.asked == [NEAR, MIDDLE]


def test_closer_place_is_worth_a_small_detour():
    tight, loose = approach.Stand(3.0, 0.0, 0.0, 0.10), approach.Stand(2.4, 0.0, 0.1, 0.70)
    assert approach.best([loose, tight], ROBOT, Planner({tight: 3.0, loose: 2.4}), in_time).stand == tight
    assert approach.best([loose, tight], ROBOT, Planner({tight: 9.0, loose: 2.4}), in_time).stand == loose


def test_early_stop_never_misses_the_best_place():
    """Путь не короче прямой - этого довольно, чтобы не спрашивать остальных. Сверка с перебором всех мест."""
    dice = random.Random(4369)
    for _ in range(300):
        stands = [
            approach.Stand(dice.uniform(-5, 5), dice.uniform(-5, 5), float(number), dice.choice(approach.GAPS_M))
            for number in range(8)
        ]
        paths = {
            stand: math.hypot(stand.x, stand.y) * dice.uniform(1.0, 3.0) if dice.random() < 0.7 else None
            for stand in stands
        }
        prices = [path + approach.GAP_WEIGHT * stand.gap_m for stand, path in paths.items() if path is not None]
        route = approach.best(stands, ROBOT, Planner(paths), in_time)
        if not prices:
            assert route == approach.Route(None, None, 8)
        else:
            assert route.path_m + approach.GAP_WEIGHT * route.stand.gap_m == pytest.approx(min(prices))


@pytest.mark.parametrize("length", [None, 9.0], ids=["no road", "long way round"])
def test_one_answer_about_the_road_is_enough_for_a_side(length):
    """К ближнему месту не проехать - значит, и к дальнему с той же стороны: пол между ними общий."""
    behind = NEAR._replace(x=1.8, gap_m=0.25)
    planner = Planner({NEAR: length, behind: 1.8})
    assert approach.best([NEAR, behind], ROBOT, planner, in_time).path_m == length
    assert planner.asked == [NEAR]


def test_tight_place_gives_way_to_the_one_behind_it():
    """Проехать можно, встать нельзя: дорога с этой стороны есть, и спрашивают место подальше от предмета."""
    behind = NEAR._replace(x=1.8, gap_m=0.25)
    planner = Planner({NEAR: TIGHT, behind: 1.8, FAR: 6.0})
    assert approach.best([FAR, behind, NEAR], ROBOT, planner, in_time) == approach.Route(behind, 1.8, 2)


def test_silent_planner_leaves_the_road_to_nav2():
    planner = Planner({}, silent_after=0)
    assert approach.best([MIDDLE, NEAR], ROBOT, planner, in_time) == approach.Route(NEAR, None, 1)
    planner = Planner({NEAR: TIGHT}, silent_after=1)
    assert approach.best([MIDDLE, NEAR], ROBOT, planner, in_time) == approach.Route(MIDDLE, None, 2)


def test_planner_that_went_silent_leaves_what_it_found():
    paths = {NEAR: 9.0, MIDDLE: 3.5}
    assert approach.best([NEAR, MIDDLE], ROBOT, Planner(paths, silent_after=1), in_time) == approach.Route(NEAR, 9.0, 2)
    paths = {NEAR: None, MIDDLE: 3.5}
    assert approach.best([NEAR, MIDDLE], ROBOT, Planner(paths, silent_after=1), in_time).stand is None


def test_out_of_time_takes_what_is_found():
    """Одно место спрашивают всегда."""
    planner = Planner({NEAR: 9.0, MIDDLE: 3.5})
    assert approach.best([NEAR, MIDDLE], ROBOT, planner, lambda: True) == approach.Route(NEAR, 9.0, 1)
