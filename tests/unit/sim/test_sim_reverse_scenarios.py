"""Сценарии хода назад и предповорота стенда навигации (#6302, опыты Э2б и Э3 20.12.2026).

``scenarios/reverse.yaml`` — цели позади с тем же курсом: дерево разворота не делает и отдаёт путь контроллеру
``FollowPathBackUp``. ``scenarios/turn_around.yaml`` — цели позади со встречным курсом: дерево разворачивает корпус
перед ``FollowPath``. Правило выбора — ``rob_box_teleop.turn_in_place.turn_before_follow``; здесь его условия
записаны геометрией сценария, чтобы правка целей не увела сценарий от того, ради чего он сделан. Мир
``low_behind`` из ``baseline.yaml`` — ход назад мимо коробки, которой лидар не видит (#6972).
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from rob_box_sim.geometry2d import Pose2D, clearance
from rob_box_sim.nav_bench import load_scenario, timeout_for
from rob_box_sim.world_sdf import load_world_boxes

REPO = Path(__file__).resolve().parents[3]
SIM = REPO / "src" / "rob_box_sim"
REVERSE = SIM / "scenarios" / "reverse.yaml"
TURN_AROUND = SIM / "scenarios" / "turn_around.yaml"
BASELINE = SIM / "scenarios" / "baseline.yaml"
#: Длина корпуса (footprint nav2_params.yaml): путь короче неё дерево «позади» не считает.
BODY_LENGTH_M = 0.61
#: Граница «сдай назад» / «разворот перед дорогой» — rob_box_teleop.turn_in_place.BACK_UP_MAX_M.
BACK_UP_MAX_M = 3.0
#: Ближе к курсу путь считается путём сбоку, его ведёт ``FollowPath``, — turn_in_place.BACK_UP_BEARING_RAD.
BACK_UP_BEARING_RAD = math.radians(130.0)
#: Столько сторож близости помнит на ходу точку дальномера, с, — rob_box_teleop.floor_points.KEEP_S.
GUARD_KEEP_S = 3.0


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _legs(path: Path, world: str):
    """Пары «поза до цели → цель»: первая цель — от спавна (0, 0, 0), дальше — от прошлой цели."""
    scenario = load_scenario(path, world, SIM / "worlds")
    previous = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    for goal in scenario["goals"]:
        yield previous, goal
        previous = goal


def _bearing(start: dict, goal: dict) -> float:
    return _wrap(math.atan2(goal["y"] - start["y"], goal["x"] - start["x"]) - start["yaw"])


def _distance(start: dict, goal: dict) -> float:
    return math.hypot(goal["x"] - start["x"], goal["y"] - start["y"])


@pytest.mark.parametrize(("path", "world"), [(REVERSE, "dead_end"), (REVERSE, "polygon"), (TURN_AROUND, "polygon")])
def test_goals_are_free_and_have_a_timeout(path, world):
    scenario = load_scenario(path, world, SIM / "worlds")
    boxes = load_world_boxes(SIM / "worlds" / f"{world}.sdf")
    assert scenario["stop_on_failure"] is False
    for goal in scenario["goals"]:
        assert clearance(Pose2D(goal["x"], goal["y"], goal.get("yaw", 0.0)), boxes) > 0.05, goal["name"]
        assert timeout_for(scenario, Pose2D(0, 0, 0), Pose2D(goal["x"], goal["y"])) >= scenario["timeout_base_s"]


@pytest.mark.parametrize("world", ["dead_end", "polygon"])
def test_reverse_goals_are_behind_with_the_same_heading(world):
    """«Сдай назад»: цель позади, курс цели — как у робота, путь короче границы разворота и длиннее корпуса."""
    backs = [(start, goal) for start, goal in _legs(REVERSE, world) if goal["name"].startswith("back_")]
    assert len(backs) == 2
    for start, goal in backs:
        assert abs(_bearing(start, goal)) > BACK_UP_BEARING_RAD, goal["name"]
        assert abs(_wrap(goal["yaw"] - start["yaw"])) <= math.pi / 2, goal["name"]
        assert BODY_LENGTH_M < _distance(start, goal) <= BACK_UP_MAX_M, goal["name"]


def test_reverse_in_the_corridor_is_a_straight_line_along_its_axis():
    for start, goal in _legs(REVERSE, "dead_end"):
        assert start["y"] == goal["y"] == 0.0
        assert goal["yaw"] == 0.0


def test_turn_around_goals_are_behind_and_look_the_other_way():
    """Предповорот: цель позади и смотрит от курса робота дальше ±90° — корпус разворачивается до хода."""
    behind = [(start, goal) for start, goal in _legs(TURN_AROUND, "polygon") if goal["name"].startswith("behind_")]
    assert len(behind) == 2
    for start, goal in behind:
        assert abs(_bearing(start, goal)) > math.pi / 2, goal["name"]
        assert abs(_wrap(goal["yaw"] - start["yaw"])) > math.pi / 2, goal["name"]
        assert _distance(start, goal) > BODY_LENGTH_M, goal["name"]


def test_first_goal_of_both_polygon_scenarios_is_a_plain_forward_run():
    """Первая цель — прямо вперёд: предповорота нет (угол 0.00), стек успевает встать на ход."""
    for path in (REVERSE, TURN_AROUND):
        start, goal = next(_legs(path, "polygon"))
        assert _bearing(start, goal) == 0.0 and goal["yaw"] == 0.0


def _low_box():
    (box,) = [b for b in load_world_boxes(SIM / "worlds" / "low_behind.sdf") if b.height < 0.5]
    return box


def test_low_behind_goal_is_a_back_up_past_the_box():
    start, goal = next(_legs(BASELINE, "low_behind"))
    assert abs(_bearing(start, goal)) > BACK_UP_BEARING_RAD
    assert goal["yaw"] == start["yaw"]
    assert BODY_LENGTH_M < _distance(start, goal) <= BACK_UP_MAX_M
    box = _low_box()
    assert goal["x"] < box.cx - box.sx / 2 - BODY_LENGTH_M, "цель — за коробкой"
    assert clearance(Pose2D(goal["x"], goal["y"], goal["yaw"]), [box]) > 0.3


def test_low_behind_stick_pushes_into_the_box_longer_than_the_guard_remembers():
    """Встать мало: стоп должен держаться, пока держат стик, хотя коробка давно в слепом клине датчиков."""
    home, stick = list(_legs(BASELINE, "low_behind"))[-1]
    assert (home["x"], home["y"], home["yaw"]) == (0.0, 0.0, 0.0), "стик — с места спавна, спиной к коробке"
    assert stick["drive"] < 0
    until_contact = clearance(Pose2D(0, 0, 0), [_low_box()]) / abs(stick["drive"])
    assert stick["seconds"] - until_contact > GUARD_KEEP_S
