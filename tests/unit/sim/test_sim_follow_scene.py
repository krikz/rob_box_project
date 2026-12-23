"""Сцены и зрение стенда слежения (#6080): расчёт цели - из тула follow_person."""

from __future__ import annotations

import ast
import math
import re
import statistics
from pathlib import Path

import pytest
import yaml
from follow_modules import approach, follow, follow_bench, follow_scene
from rob_box_sim.geometry2d import Box, Pose2D, clearance, signed_distance
from rob_box_sim.robot_camera import CAMERA
from rob_box_sim.walking_person import PERSON_RADIUS_M
from rob_box_sim.world_sdf import load_world_boxes

REPO = Path(__file__).resolve().parents[3]
TOOL = REPO / "src" / "rob_box_mcp_tools" / "rob_box_mcp_tools" / "tools" / "follow.py"
SCENES = REPO / "src" / "rob_box_sim" / "scenarios" / "follow.yaml"
MAPPING = SCENES.with_name("mapping.yaml")
WORLDS = REPO / "src" / "rob_box_sim" / "worlds"
SCENE_NAMES = sorted(yaml.safe_load(SCENES.read_text(encoding="utf-8"))["scenes"])
SCRIPT = REPO / "docker" / "sim" / "run_follow_bench.sh"

AT_START = Pose2D(0.0, 0.0)
WALL = Box("wall", 2.0, 0.0, 0.1, 6.0, 1.0)


def _tool_constants() -> dict:
    """Константы модуля тула: сам он импортирует ROS."""
    tree = ast.parse(TOOL.read_text(encoding="utf-8"))
    assigns = [node for node in tree.body if isinstance(node, ast.Assign) and isinstance(node.value, ast.Constant)]
    return {node.targets[0].id: node.value.value for node in assigns}


def test_bench_sends_what_the_tool_sends():
    tool = _tool_constants()
    assert follow_bench.GOAL_UPDATE_TOPIC == tool["GOAL_UPDATE_TOPIC"]
    assert follow_bench.FOLLOW_TREE == tool["FOLLOW_TREE"]
    assert follow_bench.STEP_S == tool["UPDATE_PERIOD_S"]
    assert follow_bench.SCAN_MAX_AGE_S == tool["SCAN_MAX_AGE_S"]


@pytest.mark.parametrize("name", SCENE_NAMES)
def test_person_starts_in_view_and_walks_clear_of_walls(name):
    scene = follow_scene.load_scene(SCENES, name)
    boxes = load_world_boxes(WORLDS / f"{scene.world}.sdf")
    assert follow_scene.visible(AT_START, scene.route[0], boxes)
    # Дальше остановки тула: иначе ехать незачем, и слежение началось бы стоя.
    assert math.dist(scene.route[0], (0.0, 0.0)) - PERSON_RADIUS_M >= approach.STOP_DISTANCE_M
    for leg in zip(scene.route, scene.route[1:]):
        for box in boxes:
            if box.height > PERSON_RADIUS_M:
                assert signed_distance(leg, box.corners()) > PERSON_RADIUS_M, (leg, box.name)


@pytest.mark.parametrize("name", SCENE_NAMES)
def test_world_of_the_scene_can_be_mapped(name):
    """Карту мира скрипт снимает сам: у мира есть объезд, и корпус на его точках стен не задевает."""
    world = follow_scene.load_scene(SCENES, name).world
    boxes = load_world_boxes(WORLDS / f"{world}.sdf")
    for goal in yaml.safe_load(MAPPING.read_text(encoding="utf-8"))["worlds"][world]["goals"]:
        assert clearance(Pose2D(goal["x"], goal["y"], goal["yaw"]), boxes) > 0.1, goal["name"]


def test_unknown_scene_is_named_in_the_error():
    with pytest.raises(SystemExit, match="'stairs'.*corner"):
        follow_scene.load_scene(SCENES, "stairs")


@pytest.mark.parametrize(
    ("person", "boxes", "seen"),
    [
        ((3.0, 0.0), [], True),
        ((3.0, 1.9), [], True),  # 31.4° при половине поля 34.9°
        ((3.0, 2.4), [], False),
        ((-3.0, 0.0), [], False),
        ((follow_scene.CAMERA_RANGE_M + 0.5, 0.0), [], False),
        ((3.0, 0.0), [WALL], False),
        ((1.5, 0.0), [WALL], True),  # стена за человеком
        ((3.0, 0.0), [Box("curb", 2.0, 0.0, 0.1, 6.0, 0.3)], True),  # ниже камеры
    ],
)
def test_camera_sees_what_is_in_front_and_not_behind_a_wall(person, boxes, seen):
    assert follow_scene.visible(AT_START, person, boxes) is seen


def test_camera_sees_nobody_behind_a_wall_wherever_he_stands():
    """Одной точки мало: до #7023 человек за стеной был виден в половине мест (`signed_distance` луча)."""
    places = [(x / 10, y / 10) for x in range(5, 61) for y in range(-15, 16) if abs(x / 10 - 2.0) > 0.1]
    in_view = {place for place in places if follow_scene.visible(AT_START, place, [])}
    behind = {place for place in in_view if place[0] > 2.0}
    assert len(behind) > 500
    assert {place for place in in_view if follow_scene.visible(AT_START, place, [WALL])} == in_view - behind


def test_frame_reaches_the_tool_after_the_delay_and_carries_the_error_of_the_localization():
    camera = follow_scene.Camera([], latency_s=0.3)
    # Робот в карте на 10 см левее, чем на самом деле, - туда же уезжает и точка человека.
    camera.shoot(10.0, AT_START, Pose2D(0.0, 0.1), (3.0, 0.0))
    camera.shoot(10.5, AT_START, AT_START, (-3.0, 0.0))  # человек за спиной
    camera.shoot(11.0, AT_START, None, (3.0, 0.0))  # позы в карте ещё нет
    assert (camera.shots, camera.seen) == (3, 1)
    assert camera.drain(10.2) == []
    (frame,) = camera.drain(10.3)
    assert frame.stamp == 10.0
    assert frame.point == pytest.approx((3.0 - PERSON_RADIUS_M, 0.1), abs=1e-3)
    assert camera.drain(99.0) == []


def _frames(name: str, seed: int, seconds: float, reach: float = 6.0) -> tuple[follow_scene.Camera, list]:
    """Кадры стоящего человека: ближняя его сторона - в ``reach`` от камеры."""
    camera = follow_scene.Camera([], detector=follow_scene.CAMERAS[name], seed=seed)
    person = CAMERA.x + reach + PERSON_RADIUS_M, CAMERA.y
    for index in range(round(seconds / follow_scene.FRAME_PERIOD_S)):
        camera.shoot(index * follow_scene.FRAME_PERIOD_S, AT_START, AT_START, person)
    return camera, camera.drain(math.inf)


def test_noisy_camera_errs_as_the_depth_of_the_robot_and_goes_blind():
    camera, frames = _frames("noisy", seed=1, seconds=3000.0)
    along, across = zip(*(frame.point for frame in frames))
    # Паспорт OAK-D: на 6 м до 4 %.
    assert statistics.stdev(along) == pytest.approx(0.04 * 6.0, rel=0.1)
    assert statistics.stdev(across) == pytest.approx(6.0 * math.radians(0.5), rel=0.1)
    assert (statistics.mean(along), statistics.mean(across)) == pytest.approx((CAMERA.x + 6.0, CAMERA.y), abs=0.03)
    # Провалы - 3.5 с из каждых 15, в остальное время пропущен каждый пятый кадр.
    stamps = [frame.stamp for frame in frames]
    silences = [later - earlier for earlier, later in zip(stamps, stamps[1:])]
    assert sum(silence >= 3.5 for silence in silences) == pytest.approx(3000.0 / 15.0, abs=2)
    assert camera.seen / camera.shots == pytest.approx(0.8 * (1.0 - 3.5 / 15.0), abs=0.03)
    # Вблизи глубина точная.
    near = [frame.point[0] for frame in _frames("noisy", seed=1, seconds=300.0, reach=1.5)[1]]
    assert statistics.stdev(near) < 0.04


def test_seed_makes_the_noise_repeatable_and_the_exact_camera_has_none():
    once, again, other = (_frames("noisy", seed, seconds=60.0)[1] for seed in (1, 1, 2))
    assert once == again != other
    camera, frames = _frames("exact", seed=1, seconds=60.0)
    assert camera.seen == camera.shots == len(frames)
    assert all(frame.point == pytest.approx((CAMERA.x + 6.0, CAMERA.y)) for frame in frames)


def test_script_knows_the_cameras_of_the_bench():
    known = re.search(r"камеры \$5 нет \(есть ([^)]+)\)", SCRIPT.read_text(encoding="utf-8")).group(1)
    assert known.split(", ") == sorted(follow_scene.CAMERAS)


def test_goal_is_on_the_line_to_the_person_at_the_distance_of_the_tool():
    follower = follow_scene.Follower(follow.Candidate((3.0, 0.0), 0.0), now=0.0)
    goal = follower.step([follow.Candidate((3.3, 0.0), 1.0)], AT_START, now=1.3)
    assert (goal.x, goal.y, goal.yaw) == pytest.approx((3.3 - approach.STOP_DISTANCE_M, 0.0, 0.0))
    # Нового кадра нет, позы нет, в кадре чужой - цель прежняя, её не шлют.
    assert follower.step([], AT_START, now=1.5) is None
    assert follower.step([follow.Candidate((3.4, 0.0), 1.5)], None, now=1.6) is None
    assert follower.step([follow.Candidate((9.0, 5.0), 1.5)], AT_START, now=1.8) is None


def test_with_the_lidar_the_step_is_the_step_of_the_tool():
    """Стена поперёк прямой: цель - перед ней, как у тула, и в прогоне видно, каких целей сколько."""
    first, frames = follow.Candidate((2.0, 0.0), 0.0), [follow.Candidate((2.3, 0.0), 1.0)]
    wall = [(1.0, y / 20) for y in range(-10, 11)]
    follower = follow_scene.Follower(first, now=0.0)
    begin = follower.goal(AT_START, wall)
    assert 0.0 < begin.x <= 1.0 - follow.BODY_M and follower.goal(AT_START, None).x == pytest.approx(0.8)
    track = follow.Track(first.point, first.stamp, 0.0)
    track, plan = follow.step(track, frames, (0.0, 0.0), 0.0, follower.stop_m, wall, 1.3)
    assert plan.option == follow.OPTION_TRAIL
    goal = follower.step(frames, AT_START, now=1.3, obstacles=wall)
    assert (goal.x, goal.y, goal.yaw) == (*plan.goal, plan.heading)
    assert follower.track == track
    follower.step([follow.Candidate((2.4, 0.0), 1.5)], AT_START, now=1.8)
    assert follower.goals == {follow.OPTION_TRAIL: 1, approach.OPTION_DIRECT: 1}


def test_person_out_of_view_is_lost_after_the_time_of_the_tool():
    follower = follow_scene.Follower(follow.Candidate((3.0, 0.0), 0.0), now=0.0)
    assert not follower.lost(follow.LOST_S)
    assert follower.lost(follow.LOST_S + 0.1)


def test_robot_that_stands_far_from_the_goal_has_no_way_as_in_the_tool():
    follower = follow_scene.Follower(follow.Candidate((3.0, 0.0), 0.0), now=0.0)
    follower.step([follow.Candidate((3.0, 0.0), 0.5)], AT_START, now=1.0)
    assert not follower.no_way(1.0 + follow.NO_WAY_S)
    assert follower.no_way(1.1 + follow.NO_WAY_S)
