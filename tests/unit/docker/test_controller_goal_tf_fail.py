"""Nav2 1.1.20 isGoalReached ignores failed goal TF → false "Reached the goal" (#4682).

Upstream (commit a0970867, nav2_controller/src/controller_server.cpp isGoalReached):
transformPose return value is discarded; on failure transformed_end_pose stays
default-constructed (0,0,0). Goal checker then compares the robot to the origin.

Lyrical (#6302): Nav2 1.5.4 fails closed itself. transformedPlanAndGoal() throws
ControllerTFError when the end pose cannot be transformed, before isGoalReached()
runs, and computeControl turns it into a TF_ERROR result. The Humble patch
(controller_goal_tf_fail.patch) is not applied in the Lyrical image; it was removed
from develop and lives on the rollback/humble-2026-12-20 branch.

This module does NOT build controller_server and does NOT run a live route.
"""

from __future__ import annotations

import math
import urllib.request
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
NAV2_DIR = REPO / "docker" / "main" / "nav2"
DOCKERFILE = NAV2_DIR / "Dockerfile"
PINNED_COMMIT = "c98a7dbad3e9b5f196cdc8b6384b3355d311150d"  # Nav2 1.5.4, Lyrical (#6302)
UPSTREAM_URL = (
    f"https://raw.githubusercontent.com/ros-navigation/navigation2/"
    f"{PINNED_COMMIT}/nav2_controller/src/controller_server.cpp"
)
XY_TOL = 0.25  # general_goal_checker.xy_goal_tolerance in nav2_params.yaml


def _xy_reached(
    robot_xy: tuple[float, float], goal_xy: tuple[float, float], tol: float = XY_TOL
) -> bool:
    dx = robot_xy[0] - goal_xy[0]
    dy = robot_xy[1] - goal_xy[1]
    return dx * dx + dy * dy <= tol * tol


def is_goal_reached_v1_1_20(
    robot_xy: tuple[float, float],
    end_xy: tuple[float, float],
    *,
    transform_ok: bool,
) -> bool:
    """Model upstream isGoalReached: transformPose bool ignored."""
    transformed_xy = (0.0, 0.0)  # default PoseStamped on failure
    if transform_ok:
        transformed_xy = end_xy
    # BUG: no `if not transform_ok: return False`
    return _xy_reached(robot_xy, transformed_xy)


def is_goal_reached_fixed(
    robot_xy: tuple[float, float],
    end_xy: tuple[float, float],
    *,
    transform_ok: bool,
) -> bool:
    """Model patched isGoalReached: TF failure ⇒ not reached."""
    if not transform_ok:
        return False
    return _xy_reached(robot_xy, end_xy)


def test_upstream_model_false_positive_near_origin_on_tf_fail():
    """M1 geometry: goal (-6, 4), robot near origin ≈7.21 m away; TF fail → false success."""
    robot = (0.05, 0.02)
    goal = (-6.0, 4.0)
    dist = math.hypot(robot[0] - goal[0], robot[1] - goal[1])
    assert dist == pytest.approx(7.21, abs=0.05)

    assert not is_goal_reached_v1_1_20(robot, goal, transform_ok=True)
    # RED without fix: default goal (0,0) sits next to the robot
    assert is_goal_reached_v1_1_20(robot, goal, transform_ok=False)


def test_fixed_model_rejects_tf_fail():
    robot = (0.05, 0.02)
    goal = (-6.0, 4.0)
    assert not is_goal_reached_fixed(robot, goal, transform_ok=False)
    assert not is_goal_reached_fixed(robot, goal, transform_ok=True)
    assert is_goal_reached_fixed(goal, goal, transform_ok=True)


def test_lyrical_image_does_not_apply_the_humble_goal_tf_patch():
    df = DOCKERFILE.read_text(encoding="utf-8")
    copied = df[df.index("COPY controller_progress_abort.patch") : df.index("RUN for package in")]
    assert "controller_goal_tf_fail.patch" not in copied
    assert "controller_goal_tf_epoch.patch" not in copied
    # Причина записана рядом со сборкой Nav2.
    assert "controller_goal_tf_fail (Nav2 1.5 throws ControllerTFError" in df


def test_dockerfile_builds_pinned_controller():
    df = DOCKERFILE.read_text(encoding="utf-8")
    assert PINNED_COMMIT in df
    assert "libcontroller_server_core.so" in df
    select = df[df.index("--packages-select") : df.index("--cmake-args")]
    assert "nav2_controller" in select


def _fetch(url: str) -> str:
    try:
        with urllib.request.urlopen(url, timeout=30) as resp:
            return resp.read().decode("utf-8")
    except Exception as exc:  # noqa: BLE001 — honest fail if upstream unreachable
        pytest.fail(f"could not fetch pinned Nav2 source: {exc}")


def test_pinned_upstream_fails_closed_on_goal_tf():
    """Nav2 1.5.4: failed goal transform throws before the goal check (needs network)."""
    source = _fetch(UPSTREAM_URL)
    start = source.index("void ControllerServer::transformedPlanAndGoal()")
    transform = source[start : source.index("\n}\n", start)]
    assert "if (!nav2_util::transformPoseInTargetFrame(" in transform
    assert 'throw nav2_core::ControllerTFError("Failed to transform end pose to global frame");' in transform
    # Цикл: план и цель пересчитываются до проверки цели.
    loop = source[source.index("void ControllerServer::computeControl()") :]
    assert loop.index("transformedPlanAndGoal();") < loop.index("if (isGoalReached())")
    # Проверка цели читает только успешно переведённую позу цели.
    checker = source[
        source.index("bool ControllerServer::isGoalReached()") : source.index("bool ControllerServer::getRobotPose")
    ]
    assert "transformed_end_pose_.pose" in checker
    assert "end_pose_.pose" not in checker.replace("transformed_end_pose_.pose", "")
    # Отказ TF доходит до клиента кодом TF_ERROR.
    catch = loop[loop.index("} catch (nav2_core::ControllerTFError & e) {") :]
    assert "result->error_code = Action::Result::TF_ERROR;" in catch[: catch.index("return;")]
