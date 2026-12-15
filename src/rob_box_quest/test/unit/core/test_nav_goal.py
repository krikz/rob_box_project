"""core/nav_goal.py (issue #3151): разбор nav_goal, статусы, nav_status."""

from __future__ import annotations

import math

import pytest

from rob_box_quest.core.nav_goal import (
    ARRIVAL_MAX_DISTANCE_M,
    NACK_BAD_FRAME,
    NACK_BAD_PAYLOAD,
    NavGoalRequest,
    RateGate,
    distance_to_goal,
    is_far_from_goal,
    nav_status_event,
    pose_with_age,
    normalize_angle,
    parse_nav_goal,
    state_from_goal_status,
    yaw_to_quaternion_zw,
)


def _payload(**over):
    base = {"cmd": "nav_goal", "ts_ms": 1, "seq": 7, "x": 1.0, "y": -2.0, "yaw": 0.5, "frame": "map"}
    base.update(over)
    return base


def test_parse_valid_goal():
    assert parse_nav_goal(_payload()) == NavGoalRequest(seq=7, x=1.0, y=-2.0, yaw=0.5)


def test_parse_accepts_int_coordinates():
    req = parse_nav_goal(_payload(x=3, y=0, yaw=0))
    assert isinstance(req, NavGoalRequest)
    assert (req.x, req.y) == (3.0, 0.0)


@pytest.mark.parametrize("frame", ["odom", "base_link", None, ""])
def test_parse_rejects_non_map_frame(frame):
    assert parse_nav_goal(_payload(frame=frame)) == NACK_BAD_FRAME


@pytest.mark.parametrize(
    "over",
    [
        {"x": float("nan")},
        {"y": float("inf")},
        {"yaw": "1.0"},
        {"x": True},
        {"x": None},
        {"seq": "7"},
        {"seq": True},
        {"seq": None},
    ],
)
def test_parse_rejects_bad_fields(over):
    assert parse_nav_goal(_payload(**over)) == NACK_BAD_PAYLOAD


def test_parse_normalizes_yaw():
    req = parse_nav_goal(_payload(yaw=3 * math.pi / 2))
    assert req.yaw == pytest.approx(-math.pi / 2)


def test_normalize_angle_range():
    assert normalize_angle(-math.pi) == pytest.approx(math.pi)
    assert normalize_angle(2 * math.pi + 0.1) == pytest.approx(0.1)


@pytest.mark.parametrize(
    "code,state",
    [(1, "accepted"), (2, "active"), (3, "active"), (4, "succeeded"), (5, "canceled"), (6, "aborted"), (0, None), (99, None)],
)
def test_goal_status_table(code, state):
    assert state_from_goal_status(code) == state


def test_quaternion_matches_yaw():
    qz, qw = yaw_to_quaternion_zw(math.pi / 2)
    assert math.atan2(2 * qw * qz, 1 - 2 * qz * qz) == pytest.approx(math.pi / 2)


def test_nav_status_optional_fields_only_when_present():
    req = NavGoalRequest(seq=3, x=1.0, y=2.0, yaw=0.0)
    ev = nav_status_event(req, "accepted", ts_ms=5)
    assert ev == {"type": "nav_status", "state": "accepted", "seq": 3, "x": 1.0, "y": 2.0, "yaw": 0.0, "ts_ms": 5}
    ev2 = nav_status_event(req, "active", ts_ms=6, distance_remaining=1.25, reason="x")
    assert ev2["distance_remaining"] == 1.25
    assert ev2["reason"] == "x"
    assert "distance_remaining" not in nav_status_event(req, "active", ts_ms=6, distance_remaining=float("nan"))


def test_rate_gate():
    g = RateGate(0.5)
    assert g.admit(1.0)
    assert not g.admit(1.2)
    assert g.admit(1.6)
    g.reset()
    assert g.admit(1.61)


# --- issue #5741: ответ Nav2 «доехал» сверяется с расстоянием до цели -------------------------


def test_distance_to_goal_is_planar_distance_in_map():
    req = NavGoalRequest(seq=1, x=4.0, y=0.0, yaw=0.0)
    # Стенд 14.12.2026, сценарий tA2: цель (4,0; 0,0), робот в (9,353; −0,020).
    assert distance_to_goal(req, (9.353, -0.020)) == pytest.approx(5.353, abs=1e-3)
    assert distance_to_goal(req, (4.0, 0.0)) == 0.0
    assert distance_to_goal(NavGoalRequest(seq=1, x=0.0, y=0.0, yaw=0.0), (3.0, 4.0)) == pytest.approx(5.0)


@pytest.mark.parametrize(
    "robot_xy",
    [None, (float("nan"), 0.0), (0.0, float("inf")), (True, 0.0), ("1", 0.0), (None, 0.0)],
)
def test_distance_to_goal_unknown_without_a_usable_pose(robot_xy):
    assert distance_to_goal(NavGoalRequest(seq=1, x=1.0, y=2.0, yaw=0.0), robot_xy) is None


def test_far_from_goal_only_beyond_the_arrival_tolerance():
    assert not is_far_from_goal(0.0)
    assert not is_far_from_goal(0.25)  # допуск цели Nav2
    assert not is_far_from_goal(ARRIVAL_MAX_DISTANCE_M)
    assert is_far_from_goal(ARRIVAL_MAX_DISTANCE_M + 0.01)
    assert is_far_from_goal(5.4)
    assert is_far_from_goal(12.3)


def test_unknown_distance_is_not_far():
    """Сверять не с чем — ответ Nav2 не опровергнут (ADR-0018: неизвестно ≠ далеко)."""
    assert not is_far_from_goal(None)


def test_arrival_tolerance_covers_nav2_goal_tolerance_with_margin():
    """Допуск прибытия шире допуска цели Nav2 (0,25 м): настоящее прибытие «далеко» не станет."""
    assert ARRIVAL_MAX_DISTANCE_M >= 0.25 + 0.5
    # …и заметно уже расстояний, на которых Nav2 врал на стенде (5,4 и 12,3 м).
    assert ARRIVAL_MAX_DISTANCE_M <= 2.0


def test_pose_with_age_turns_a_node_snapshot_into_xy_and_age():
    # Снимок узла: (x, y, yaw, время_monotonic).
    assert pose_with_age((9.353, -0.02, 1.57, 1000.0), 1002.5) == (9.353, -0.02, 2.5)
    assert pose_with_age((1.0, 2.0, 0.0, 50.0), 50.0) == (1.0, 2.0, 0.0)


def test_pose_with_age_without_a_snapshot_is_unknown():
    assert pose_with_age(None, 1000.0) is None


def test_pose_with_age_never_reports_a_negative_age():
    assert pose_with_age((1.0, 2.0, 0.0, 1000.0), 999.0) == (1.0, 2.0, 0.0)
