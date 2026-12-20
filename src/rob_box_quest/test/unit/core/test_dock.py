"""core.dock (#6302): разбор команды ``dock``, шаги и причины стыковки по константам ``nav2_msgs``, событие статуса."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from rob_box_quest.core.dock import (
    ACTION_DOCK,
    ACTION_UNDOCK,
    ACTIONS,
    DOCK_MAX_STAGING_TIME_S,
    DOCK_RESULT_TIMEOUT_S,
    STATES,
    UNDOCK_MAX_TIME_S,
    UNDOCK_RESULT_TIMEOUT_S,
    dock_error_names,
    dock_error_reason,
    dock_status_event,
    dock_step_names,
    duration_s,
    parse_dock_command,
)


class _Feedback:
    """Как класс ``DockRobot.Feedback`` из rosidl: константы и умолчания полей — атрибуты класса."""

    NONE = 0
    NAV_TO_STAGING_POSE = 1
    INITIAL_PERCEPTION = 2
    CONTROLLING = 3
    WAIT_FOR_CHARGE = 4
    RETRY = 5
    NUM_RETRIES__DEFAULT = 7


class _DockResult:
    NONE = 0
    GOAL_REJECTED = 1
    DOCK_NOT_IN_DB = 901
    FAILED_TO_DETECT_DOCK = 904
    TIMEOUT = 907
    UNKNOWN = 999
    SUCCESS__DEFAULT = True


class _UndockResult:
    NONE = 0
    GOAL_REJECTED = 1
    FAILED_TO_CONTROL = 905
    TIMEOUT = 907
    UNKNOWN = 999


# --- команда шлема -------------------------------------------------------------


@pytest.mark.parametrize("action", ACTIONS)
def test_parse_dock_command_accepts_both_actions(action):
    assert parse_dock_command({"cmd": "dock", "ts_ms": 1, "seq": 3, "action": action}) == (3, action)


@pytest.mark.parametrize(
    "payload, seq",
    [
        ({"seq": 3, "action": "park"}, 3),
        ({"seq": 3}, 3),
        ({"seq": "3", "action": ACTION_DOCK}, None),
        ({"seq": True, "action": ACTION_DOCK}, None),
        ({"action": ACTION_UNDOCK}, None),
    ],
)
def test_parse_dock_command_rejects_bad_payload_keeping_a_good_seq(payload, seq):
    """Отказ ``bad_payload`` несёт ``seq``, если он сам по себе годный: шлем снимает «ждём ответа» по нему."""
    assert parse_dock_command(payload) == (seq, None)


# --- шаги и причины из nav2_msgs -----------------------------------------------


def test_step_names_come_from_feedback_constants_without_none_and_defaults():
    assert dock_step_names(_Feedback) == {
        1: "nav_to_staging_pose",
        2: "initial_perception",
        3: "controlling",
        4: "wait_for_charge",
        5: "retry",
    }


def test_step_names_without_nav2_msgs_are_empty():
    assert dock_step_names(None) == {}


def test_error_names_merge_dock_and_undock_results():
    names = dock_error_names(_DockResult, _UndockResult, None)
    assert names == {
        1: "goal_rejected",
        901: "dock_not_in_db",
        904: "failed_to_detect_dock",
        905: "failed_to_control",
        907: "timeout",
        999: "unknown",
    }


def test_error_code_named_differently_by_the_two_actions_stays_a_number():
    class _Other:
        DIFFERENT_NAME = 904

    names = dock_error_names(_DockResult, _Other)
    assert 904 not in names
    assert dock_error_reason(SimpleNamespace(error_code=904), names) == "dock_error_904"


@pytest.mark.parametrize(
    "error_code, reason",
    [
        (0, None),
        (None, None),
        (True, None),
        (901, "dock_not_in_db"),
        (12345, "dock_error_12345"),
    ],
)
def test_dock_error_reason(error_code, reason):
    names = dock_error_names(_DockResult, _UndockResult)
    assert dock_error_reason(SimpleNamespace(error_code=error_code), names) == reason


def test_dock_error_reason_without_result():
    assert dock_error_reason(None, {}) is None


# --- событие dock_status -----------------------------------------------------------


def test_status_event_minimal_has_no_optional_fields():
    assert dock_status_event(2, ACTION_DOCK, "accepted", ts_ms=55) == {
        "type": "dock_status",
        "state": "accepted",
        "seq": 2,
        "action": "dock",
        "ts_ms": 55,
    }


def test_status_event_carries_step_retries_rounded_elapsed_and_reason():
    event = dock_status_event(
        2, ACTION_UNDOCK, "aborted", ts_ms=55, step="controlling", retries=1, elapsed_s=12.3456, reason="timeout"
    )
    assert event["step"] == "controlling"
    assert event["retries"] == 1
    assert event["elapsed_s"] == 12.3
    assert event["reason"] == "timeout"


def test_status_states_are_the_nav_goal_states():
    assert set(STATES) == {"accepted", "rejected", "active", "succeeded", "aborted", "canceled"}


# --- длительности и сроки -----------------------------------------------------------


@pytest.mark.parametrize(
    "value, seconds",
    [
        (SimpleNamespace(sec=3, nanosec=500_000_000), 3.5),
        (SimpleNamespace(sec=0, nanosec=0), 0.0),
        (SimpleNamespace(sec=-1, nanosec=0), None),
        (SimpleNamespace(sec=1.5, nanosec=0), None),
        (SimpleNamespace(sec=True, nanosec=0), None),
        (None, None),
    ],
)
def test_duration_s(value, seconds):
    assert duration_s(value) == seconds


def test_console_waits_longer_than_the_server_may_stay_silent():
    """Подъезд к точке ожидания идёт без обратной связи стыковки: срок консоли — сверх срока подъезда."""
    assert DOCK_RESULT_TIMEOUT_S > DOCK_MAX_STAGING_TIME_S
    assert UNDOCK_RESULT_TIMEOUT_S > UNDOCK_MAX_TIME_S
