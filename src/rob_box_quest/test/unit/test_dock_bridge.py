"""dock_bridge.DockBridge (#6302) на фейковых клиентах действий — тот же уклад, что у test_nav2_goal.py.

Фейк повторяет ровно ту часть rclpy ``ActionClient``, которой пользуется мост: ``server_is_ready`` /
``send_goal_async(goal, feedback_callback=)`` → future с ``add_done_callback``; handle с ``accepted`` /
``get_result_async`` / ``cancel_goal_async``. Колбэки дёргаем руками — так же, как их дёрнул бы исполнитель ROS.
"""

from __future__ import annotations

import logging
import sys
from types import ModuleType, SimpleNamespace

import pytest

from rob_box_quest.core.dock import (
    DOCK_ACTION_NAME,
    DOCK_MAX_STAGING_TIME_S,
    DOCK_RESULT_TIMEOUT_S,
    UNDOCK_ACTION_NAME,
    UNDOCK_MAX_TIME_S,
    UNDOCK_RESULT_TIMEOUT_S,
)
from rob_box_quest.dock_bridge import (
    DOCK_FEEDBACK_MIN_PERIOD_S,
    DockBridge,
    build_dock_goal,
    build_undock_goal,
    create_dock_bridge,
)

DOCK_LOGGER = "rob_box_quest.dock_bridge"

STATUS_SUCCEEDED = 4
STATUS_CANCELED = 5
STATUS_ABORTED = 6

STEP_NAMES = {1: "nav_to_staging_pose", 2: "initial_perception", 3: "controlling", 4: "wait_for_charge", 5: "retry"}
ERROR_NAMES = {901: "dock_not_in_db", 904: "failed_to_detect_dock", 905: "failed_to_control", 907: "timeout"}


class _Future:
    def __init__(self):
        self._cbs = []
        self._result = None
        self._exc = None

    def add_done_callback(self, cb):
        self._cbs.append(cb)

    def result(self):
        if self._exc is not None:
            raise self._exc
        return self._result

    def complete(self, result=None, exc=None):
        self._result, self._exc = result, exc
        for cb in self._cbs:
            cb(self)


class _Handle:
    def __init__(self, accepted=True):
        self.accepted = accepted
        self.result_future = _Future()
        self.cancel_calls = 0

    def get_result_async(self):
        return self.result_future

    def cancel_goal_async(self):
        self.cancel_calls += 1
        return _Future()


class _Client:
    def __init__(self, ready=True):
        self.ready = ready
        self.sent = []  # (goal, feedback_cb, future)

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal, feedback_callback=None):
        fut = _Future()
        self.sent.append((goal, feedback_callback, fut))
        return fut


class _Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def _make(dock_ready=True, undock_ready=True, emit=None):
    dock_client = _Client(dock_ready)
    undock_client = _Client(undock_ready)
    events = []
    clock = _Clock()
    bridge = DockBridge(
        dock_client,
        undock_client,
        lambda: "dock-goal",
        lambda: "undock-goal",
        emit if emit is not None else events.append,
        step_names=STEP_NAMES,
        error_names=ERROR_NAMES,
        clock=clock,
        wall_ms=lambda: 777,
    )
    return bridge, dock_client, undock_client, events, clock


def _accepted(bridge, client, seq=1, action="dock"):
    """Стыковка принята сервером: (колбэк обратной связи, handle)."""
    assert bridge.send(seq, action) is None
    _, fb_cb, fut = client.sent[-1]
    handle = _Handle(accepted=True)
    fut.complete(handle)
    return fb_cb, handle


def _feedback(state, retries=0, sec=0, nanosec=0):
    return SimpleNamespace(
        feedback=SimpleNamespace(
            state=state, num_retries=retries, docking_time=SimpleNamespace(sec=sec, nanosec=nanosec)
        )
    )


def _result(status, *, success=True, error_code=0, num_retries=0, error_msg=""):
    return SimpleNamespace(
        status=status,
        result=SimpleNamespace(success=success, error_code=error_code, num_retries=num_retries, error_msg=error_msg),
    )


def _states(events):
    return [e["state"] for e in events]


# --- отказы до сервера -----------------------------------------------------------


def test_server_not_ready_is_unavailable_and_nothing_is_sent():
    bridge, dock_client, _, events, _ = _make(dock_ready=False)
    assert bridge.refusal("dock") == "dock_unavailable"
    assert bridge.send(1, "dock") == "dock_unavailable"
    assert dock_client.sent == []
    assert events == []
    assert not bridge.has_active()


def test_undock_readiness_is_checked_on_its_own_client():
    bridge, _, undock_client, _, _ = _make(dock_ready=True, undock_ready=False)
    assert bridge.refusal("dock") is None
    assert bridge.refusal("undock") == "dock_unavailable"
    assert bridge.send(1, "undock") == "dock_unavailable"
    assert undock_client.sent == []


def test_second_command_while_one_is_active_is_busy():
    bridge, dock_client, undock_client, _, _ = _make()
    _accepted(bridge, dock_client)
    assert bridge.refusal("undock") == "dock_busy"
    assert bridge.send(2, "undock") == "dock_busy"
    assert undock_client.sent == []
    assert bridge.has_active()


def test_goal_that_cannot_be_sent_is_unavailable_and_frees_the_bridge(caplog):
    class _Broken(_Client):
        def send_goal_async(self, goal, feedback_callback=None):
            raise RuntimeError("context invalid")

    events = []
    bridge = DockBridge(_Broken(), _Client(), lambda: "g", lambda: "u", events.append)
    with caplog.at_level(logging.WARNING, logger=DOCK_LOGGER):
        assert bridge.send(1, "dock") == "dock_unavailable"
    assert not bridge.has_active()
    assert events == []
    assert any("context invalid" in record.getMessage() for record in caplog.records)


# --- ход стыковки ------------------------------------------------------------------


def test_dock_happy_path_accepted_steps_succeeded():
    bridge, dock_client, _, events, clock = _make()
    assert bridge.send(1, "dock") is None
    goal, fb_cb, fut = dock_client.sent[0]
    assert goal == "dock-goal"
    handle = _Handle()
    fut.complete(handle)
    assert _states(events) == ["accepted"]
    assert events[0] == {"type": "dock_status", "state": "accepted", "seq": 1, "action": "dock", "ts_ms": 777}

    fb_cb(_feedback(1, sec=2))
    fb_cb(_feedback(2, sec=3))  # дроссель: тот же миг
    clock.t += DOCK_FEEDBACK_MIN_PERIOD_S + 0.1
    fb_cb(_feedback(3, retries=1, sec=40, nanosec=250_000_000))
    assert _states(events) == ["accepted", "active", "active"]
    assert events[1]["step"] == "nav_to_staging_pose" and events[1]["elapsed_s"] == 2.0
    assert events[2]["step"] == "controlling" and events[2]["retries"] == 1 and events[2]["elapsed_s"] == 40.2

    handle.result_future.complete(_result(STATUS_SUCCEEDED))
    assert _states(events)[-1] == "succeeded"
    assert "reason" not in events[-1] and "retries" not in events[-1]
    assert not bridge.has_active()


def test_undock_goes_to_the_undock_client():
    bridge, dock_client, undock_client, events, _ = _make()
    _, handle = _accepted(bridge, undock_client, seq=5, action="undock")
    assert dock_client.sent == []
    assert undock_client.sent[0][0] == "undock-goal"
    handle.result_future.complete(_result(STATUS_SUCCEEDED))
    assert [(e["seq"], e["action"], e["state"]) for e in events] == [(5, "undock", "accepted"), (5, "undock", "succeeded")]


def test_unknown_step_is_sent_without_step():
    bridge, dock_client, _, events, _ = _make()
    fb_cb, _ = _accepted(bridge, dock_client)
    fb_cb(_feedback(42))
    assert events[-1]["state"] == "active"
    assert "step" not in events[-1]


def test_feedback_that_outruns_the_goal_response_is_announced_after_accepted():
    bridge, dock_client, _, events, _ = _make()
    assert bridge.send(1, "dock") is None
    _, fb_cb, fut = dock_client.sent[0]
    fb_cb(_feedback(1))
    assert _states(events) == ["accepted", "active"]
    fut.complete(_Handle())
    assert _states(events) == ["accepted", "active"], "ответ сервера второго «принято» не шлёт"


def test_rejected_by_the_docking_server():
    bridge, dock_client, _, events, _ = _make()
    bridge.send(1, "dock")
    dock_client.sent[0][2].complete(_Handle(accepted=False))
    assert _states(events) == ["rejected"]
    assert events[0]["reason"] == "dock_rejected"
    assert not bridge.has_active()


def test_transport_failure_of_the_goal_is_rejected_with_reason():
    bridge, dock_client, _, events, _ = _make()
    bridge.send(1, "dock")
    dock_client.sent[0][2].complete(exc=RuntimeError("boom"))
    assert _states(events) == ["rejected"]
    assert events[0]["reason"] == "send_failed: boom"


@pytest.mark.parametrize(
    "error_code, reason",
    [(904, "failed_to_detect_dock"), (907, "timeout"), (12, "dock_error_12"), (0, None)],
)
def test_aborted_docking_names_its_reason_by_the_error_code(caplog, error_code, reason):
    bridge, dock_client, _, events, _ = _make()
    _, handle = _accepted(bridge, dock_client)
    with caplog.at_level(logging.WARNING, logger=DOCK_LOGGER):
        handle.result_future.complete(
            _result(STATUS_ABORTED, success=False, error_code=error_code, num_retries=2, error_msg="no tag")
        )
    assert events[-1]["state"] == "aborted"
    assert events[-1].get("reason") == reason
    assert events[-1]["retries"] == 2
    assert any("no tag" in record.getMessage() for record in caplog.records), "сообщение сервера — в журнал"


def test_success_status_with_failed_result_is_aborted():
    """Сервер закрыл цель успехом, а в итоге «не встал» — верим итогу."""
    bridge, dock_client, _, events, _ = _make()
    _, handle = _accepted(bridge, dock_client)
    handle.result_future.complete(_result(STATUS_SUCCEEDED, success=False, error_code=906))
    assert events[-1]["state"] == "aborted"
    assert events[-1]["reason"] == "dock_error_906"


def test_non_terminal_status_is_not_reported_as_success():
    bridge, dock_client, _, events, _ = _make()
    _, handle = _accepted(bridge, dock_client)
    handle.result_future.complete(_result(0))
    assert events[-1]["state"] == "aborted"


def test_unreadable_result_keeps_its_transport_reason():
    bridge, dock_client, _, events, _ = _make()
    _, handle = _accepted(bridge, dock_client)
    handle.result_future.complete(exc=RuntimeError("link lost"))
    assert events[-1]["state"] == "aborted"
    assert events[-1]["reason"] == "result_failed: link lost"


# --- отмена ------------------------------------------------------------------------


def test_cancel_with_handle_sends_cancel_and_reports_canceled():
    bridge, dock_client, _, events, _ = _make()
    _, handle = _accepted(bridge, dock_client)
    assert bridge.cancel() is True
    assert handle.cancel_calls == 1
    handle.result_future.complete(_result(STATUS_CANCELED, success=False))
    assert events[-1]["state"] == "canceled"
    assert not bridge.has_active()


def test_cancel_before_the_goal_response_cancels_on_accept():
    bridge, dock_client, _, _, _ = _make()
    bridge.send(1, "dock")
    assert bridge.cancel() is True
    handle = _Handle()
    dock_client.sent[0][2].complete(handle)
    assert handle.cancel_calls == 1


def test_cancel_without_docking():
    bridge, _, _, _, _ = _make()
    assert bridge.cancel() is False


# --- срок молчания сервера ----------------------------------------------------------


def test_silent_server_is_aborted_by_console_timeout_and_cancelled():
    bridge, dock_client, _, events, clock = _make()
    _, handle = _accepted(bridge, dock_client)
    clock.t += DOCK_RESULT_TIMEOUT_S - 1.0
    bridge.check_timeout()
    assert bridge.has_active()
    clock.t += 2.0
    bridge.check_timeout()
    assert not bridge.has_active()
    assert handle.cancel_calls == 1
    assert (events[-1]["state"], events[-1]["reason"]) == ("aborted", "dock_timeout")
    # Поздний итог отменённой по сроку стыковки никому не уходит.
    handle.result_future.complete(_result(STATUS_CANCELED))
    assert _states(events) == ["accepted", "aborted"]


def test_feedback_keeps_the_docking_alive():
    bridge, dock_client, _, events, clock = _make()
    fb_cb, _ = _accepted(bridge, dock_client)
    for _ in range(3):
        clock.t += DOCK_RESULT_TIMEOUT_S - 1.0
        fb_cb(_feedback(3))
        bridge.check_timeout()
    assert bridge.has_active()
    assert "aborted" not in _states(events)


def test_undock_has_its_own_shorter_timeout():
    bridge, _, undock_client, events, clock = _make()
    _accepted(bridge, undock_client, action="undock")
    clock.t += UNDOCK_RESULT_TIMEOUT_S + 0.1
    bridge.check_timeout()
    assert (events[-1]["action"], events[-1]["state"], events[-1]["reason"]) == ("undock", "aborted", "dock_timeout")
    assert UNDOCK_RESULT_TIMEOUT_S < DOCK_RESULT_TIMEOUT_S


def test_timeout_without_server_response_still_frees_the_bridge():
    bridge, dock_client, _, events, clock = _make()
    bridge.send(1, "dock")
    clock.t += DOCK_RESULT_TIMEOUT_S + 0.1
    bridge.check_timeout()
    assert _states(events) == ["aborted"]
    # Сервер принял цель уже после срока: шлему «принято» не уходит, а цель отменяется — робот сам не стыкуется.
    late = _Handle()
    dock_client.sent[0][2].complete(late)
    assert _states(events) == ["aborted"]
    assert late.cancel_calls == 1
    assert bridge.send(2, "dock") is None


def test_emit_failure_does_not_break_the_ros_callback(caplog):
    def broken_emit(event):
        raise RuntimeError("socket closed")

    bridge, dock_client, _, _, _ = _make(emit=broken_emit)
    with caplog.at_level(logging.WARNING, logger=DOCK_LOGGER):
        _, handle = _accepted(bridge, dock_client)
        handle.result_future.complete(_result(STATUS_SUCCEEDED))
    assert not bridge.has_active()
    assert any("socket closed" in record.getMessage() for record in caplog.records)


def test_server_ready_asks_the_dock_client_and_never_raises():
    bridge, dock_client, _, _, _ = _make()
    assert bridge.server_ready() is True
    dock_client.ready = False
    assert bridge.server_ready() is False

    class _Broken(_Client):
        def server_is_ready(self):
            raise RuntimeError("context invalid")

    broken = DockBridge(_Broken(), _Client(), lambda: "g", lambda: "u", lambda event: None)
    assert broken.server_ready() is None


# --- цели и сборка на «настоящих» классах -------------------------------------------


class _DockGoal:
    def __init__(self):
        self.use_dock_id = False
        self.dock_id = ""
        self.navigate_to_staging_pose = False
        self.max_staging_time = 1000.0


class _UndockGoal:
    def __init__(self):
        self.dock_type = ""
        self.max_undocking_time = 1.0


def test_dock_goal_uses_the_dock_id_and_drives_to_staging_pose():
    goal = build_dock_goal(_DockGoal, "home")
    assert (goal.use_dock_id, goal.dock_id, goal.navigate_to_staging_pose) == (True, "home", True)
    assert goal.max_staging_time == DOCK_MAX_STAGING_TIME_S


def test_undock_goal_names_the_dock_type():
    goal = build_undock_goal(_UndockGoal, "simple_charging_dock")
    assert goal.dock_type == "simple_charging_dock"
    assert goal.max_undocking_time == UNDOCK_MAX_TIME_S


def _install_fake_ros(monkeypatch):
    """Подложить ``nav2_msgs.action`` и ``rclpy.action``: мост соберётся на них, как на настоящих."""
    made = []

    def action_client(node, action_type, name):
        client = _Client()
        made.append((node, action_type, name, client))
        return client

    feedback = type("Feedback", (), {"NONE": 0, "NAV_TO_STAGING_POSE": 1, "CONTROLLING": 3})
    dock_result = type("Result", (), {"NONE": 0, "DOCK_NOT_IN_DB": 901, "TIMEOUT": 907})
    undock_result = type("Result", (), {"NONE": 0, "FAILED_TO_CONTROL": 905, "TIMEOUT": 907})
    actions = ModuleType("nav2_msgs.action")
    actions.DockRobot = SimpleNamespace(Goal=_DockGoal, Result=dock_result, Feedback=feedback)
    actions.UndockRobot = SimpleNamespace(Goal=_UndockGoal, Result=undock_result)
    nav2_msgs = ModuleType("nav2_msgs")
    nav2_msgs.action = actions
    rclpy_action = ModuleType("rclpy.action")
    rclpy_action.ActionClient = action_client
    rclpy = ModuleType("rclpy")
    rclpy.action = rclpy_action
    for name, module in (
        ("nav2_msgs", nav2_msgs), ("nav2_msgs.action", actions), ("rclpy", rclpy), ("rclpy.action", rclpy_action),
    ):
        monkeypatch.setitem(sys.modules, name, module)
    return made, actions


def test_created_bridge_uses_the_installed_actions_and_parameters(monkeypatch, caplog):
    made, actions = _install_fake_ros(monkeypatch)
    node = object()
    events = []
    with caplog.at_level(logging.INFO, logger=DOCK_LOGGER):
        bridge = create_dock_bridge(node, emit=events.append, dock_id="garage", dock_type="tag_dock")
    assert [(m[0], m[1], m[2]) for m in made] == [
        (node, actions.DockRobot, DOCK_ACTION_NAME),
        (node, actions.UndockRobot, UNDOCK_ACTION_NAME),
    ]
    assert any("garage" in record.getMessage() for record in caplog.records)
    dock_client, undock_client = made[0][3], made[1][3]

    fb_cb, handle = _accepted(bridge, dock_client)
    goal = dock_client.sent[0][0]
    assert isinstance(goal, _DockGoal) and goal.dock_id == "garage"
    fb_cb(_feedback(3))
    assert events[-1]["step"] == "controlling"
    handle.result_future.complete(_result(STATUS_ABORTED, success=False, error_code=901))
    assert events[-1]["reason"] == "dock_not_in_db"

    _, handle = _accepted(bridge, undock_client, seq=2, action="undock")
    goal = undock_client.sent[0][0]
    assert isinstance(goal, _UndockGoal) and goal.dock_type == "tag_dock"
    handle.result_future.complete(_result(STATUS_ABORTED, success=False, error_code=905))
    assert events[-1]["reason"] == "failed_to_control"


def test_without_dock_actions_there_is_no_bridge(monkeypatch, caplog):
    """Humble: в ``nav2_msgs`` нет ``DockRobot`` — моста нет, узел живёт, команды честно nack."""
    actions = ModuleType("nav2_msgs.action")
    nav2_msgs = ModuleType("nav2_msgs")
    nav2_msgs.action = actions
    monkeypatch.setitem(sys.modules, "nav2_msgs", nav2_msgs)
    monkeypatch.setitem(sys.modules, "nav2_msgs.action", actions)
    with caplog.at_level(logging.WARNING, logger=DOCK_LOGGER):
        assert create_dock_bridge(object(), emit=lambda event: None) is None
    assert any("DockRobot" in record.getMessage() for record in caplog.records)
