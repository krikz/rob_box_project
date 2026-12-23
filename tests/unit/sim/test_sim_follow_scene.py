"""Сцены и зрение стенда слежения (#6080): камера - из URDF, расчёт цели - из тула follow_person."""

from __future__ import annotations

import ast
import math
import re
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "src" / "rob_box_sim"))
sys.path.insert(0, str(REPO / "src" / "rob_box_mcp_tools"))

from rob_box_mcp_tools.core import approach, follow  # noqa: E402
from rob_box_sim import follow_bench, follow_scene  # noqa: E402
from rob_box_sim.geometry2d import Box, Pose2D, signed_distance  # noqa: E402
from rob_box_sim.walking_person import PERSON_RADIUS_M  # noqa: E402
from rob_box_sim.world_sdf import load_world_boxes  # noqa: E402

XACRO = (REPO / "src" / "rob_box_description" / "urdf" / "rob_box.xacro").read_text(encoding="utf-8")
TOOL = REPO / "src" / "rob_box_mcp_tools" / "rob_box_mcp_tools" / "tools" / "follow.py"
SCENES = REPO / "src" / "rob_box_sim" / "scenarios" / "follow.yaml"
WORLDS = REPO / "src" / "rob_box_sim" / "worlds"
SCENE_NAMES = sorted(yaml.safe_load(SCENES.read_text(encoding="utf-8"))["scenes"])

AT_START = Pose2D(0.0, 0.0)
WALL = Box("wall", 2.0, 0.0, 0.1, 6.0, 1.0)


def _tool_constants() -> dict:
    """Константы модуля тула: сам он импортирует ROS."""
    tree = ast.parse(TOOL.read_text(encoding="utf-8"))
    assigns = [node for node in tree.body if isinstance(node, ast.Assign) and isinstance(node.value, ast.Constant)]
    return {node.targets[0].id: node.value.value for node in assigns}


def test_camera_is_where_the_urdf_puts_it():
    origin = re.search(r'<xacro:oak_d_camera name="camera"[^>]*origin_xyz="([^"]+)"', XACRO).group(1)
    x, y, z = map(float, origin.split())
    wheel = float(re.search(r'<xacro:property name="wheel_radius" value="([^"]+)"', XACRO).group(1))
    sensor = XACRO[XACRO.index('name="oak_rgb_sensor"') :]
    fov = float(re.search(r"<horizontal_fov>([\d.]+)</horizontal_fov>", sensor).group(1))
    assert follow_scene.CAMERA == Pose2D(x, y)
    assert follow_scene.CAMERA_Z == pytest.approx(wheel + z, abs=1e-3)
    assert follow_scene.CAMERA_HALF_FOV == pytest.approx(fov / 2)


def test_bench_sends_what_the_tool_sends():
    tool = _tool_constants()
    assert follow_bench.GOAL_UPDATE_TOPIC == tool["GOAL_UPDATE_TOPIC"]
    assert follow_bench.FOLLOW_TREE == tool["FOLLOW_TREE"]
    assert follow_bench.STEP_S == tool["UPDATE_PERIOD_S"]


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


def test_goal_is_on_the_line_to_the_person_at_the_distance_of_the_tool():
    follower = follow_scene.Follower(follow.Candidate((3.0, 0.0), 0.0), now=0.0)
    goal = follower.step([follow.Candidate((3.3, 0.0), 1.0)], AT_START, now=1.3)
    assert (goal.x, goal.y, goal.yaw) == pytest.approx((3.3 - approach.STOP_DISTANCE_M, 0.0, 0.0))
    # Нового кадра нет, позы нет, в кадре чужой - цель прежняя, её не шлют.
    assert follower.step([], AT_START, now=1.5) is None
    assert follower.step([follow.Candidate((3.4, 0.0), 1.5)], None, now=1.6) is None
    assert follower.step([follow.Candidate((9.0, 5.0), 1.5)], AT_START, now=1.8) is None


def test_person_out_of_view_is_lost_after_the_time_of_the_tool():
    follower = follow_scene.Follower(follow.Candidate((3.0, 0.0), 0.0), now=0.0)
    assert not follower.lost(follow.LOST_S)
    assert follower.lost(follow.LOST_S + 0.1)
