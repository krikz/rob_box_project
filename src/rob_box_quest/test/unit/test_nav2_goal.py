"""nav2_goal.Nav2GoalBridge (issue #3151) на фейковом action-клиенте.

Фейк повторяет ровно ту часть rclpy ActionClient API, которой пользуется
мост: ``server_is_ready`` / ``send_goal_async(goal, feedback_callback=)``
→ future с ``add_done_callback``; handle с ``accepted`` /
``get_result_async`` / ``cancel_goal_async``. Колбэки дёргаем руками — так
же, как их дёрнул бы ROS executor.
"""

from __future__ import annotations

import logging
import sys
from types import ModuleType, SimpleNamespace

import pytest

from rob_box_quest.core.nav_goal import (
    ABORT_FAR_FROM_GOAL,
    ARRIVAL_MAX_DISTANCE_M,
    ARRIVAL_POSE_MAX_AGE_S,
    NavGoalRequest,
)
from rob_box_quest.nav2_goal import (
    NAV2_ACTION_NAME,
    NAV2_TIMEOUT_REASON,
    Nav2GoalBridge,
    build_navigate_to_pose_goal,
    create_nav2_goal_bridge,
    feedback_pose_xy,
)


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


def _make(ready=True, result_timeout_s=15.0, robot_pose=None, error_names=None):
    client = _Client(ready)
    events = []
    terminals = []
    clock = _Clock()
    bridge = Nav2GoalBridge(
        client,
        make_goal=lambda req: ("goal", req),
        emit=events.append,
        on_terminal=lambda: terminals.append(True),
        robot_pose=robot_pose,
        error_names=error_names,
        clock=clock,
        wall_ms=lambda: 123,
        result_timeout_s=result_timeout_s,
    )
    return bridge, client, events, terminals, clock


def _feedback(distance_remaining, x=None, y=None, frame="map"):
    """Обратная связь NavigateToPose; с ``x``/``y`` — ещё и ``current_pose`` в кадре ``frame``."""
    feedback = SimpleNamespace(distance_remaining=distance_remaining)
    if x is not None:
        feedback.current_pose = SimpleNamespace(
            header=SimpleNamespace(frame_id=frame),
            pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y, z=0.0)),
        )
    return SimpleNamespace(feedback=feedback)


def _accepted(bridge, client, req):
    """Цель принята Nav2: (колбэк обратной связи, handle)."""
    assert bridge.send_goal(req) is None
    _, fb_cb, fut = client.sent[-1]
    handle = _Handle(accepted=True)
    fut.complete(handle)
    return fb_cb, handle


REQ = NavGoalRequest(seq=1, x=2.0, y=3.0, yaw=0.5)


def _states(events):
    return [e["state"] for e in events]


def test_nav2_not_ready_is_nack():
    bridge, client, events, _, _ = _make(ready=False)
    assert bridge.send_goal(REQ) == "nav2_unavailable"
    assert client.sent == []
    assert events == []


def test_happy_path_accepted_feedback_succeeded():
    bridge, client, events, terminals, clock = _make()
    assert bridge.send_goal(REQ) is None
    goal, fb_cb, fut = client.sent[0]
    assert goal == ("goal", REQ)
    handle = _Handle(accepted=True)
    fut.complete(handle)
    assert _states(events) == ["accepted"]
    fb_cb(SimpleNamespace(feedback=SimpleNamespace(distance_remaining=4.5)))
    fb_cb(SimpleNamespace(feedback=SimpleNamespace(distance_remaining=4.4)))  # дроссель
    clock.t += 0.6
    fb_cb(SimpleNamespace(feedback=SimpleNamespace(distance_remaining=3.0)))
    assert _states(events) == ["accepted", "active", "active"]
    assert events[1]["distance_remaining"] == 4.5
    assert events[2]["distance_remaining"] == 3.0
    handle.result_future.complete(SimpleNamespace(status=4))
    assert _states(events)[-1] == "succeeded"
    assert events[-1]["seq"] == 1 and events[-1]["x"] == 2.0
    assert terminals == [True]
    assert not bridge.has_active_goal()


def test_feedback_that_outruns_the_goal_response_is_still_announced_after_accepted():
    """Обратная связь и ответ Nav2 на цель идут разными каналами: первая может прийти раньше (проба линка 19.12.2026).

    Клиент рисует строку NAV по последнему событию: «active» раньше «accepted» давало «ЕДЕТ → ПРИНЯТО → ЕДЕТ».
    """
    bridge, client, events, terminals, clock = _make()
    assert bridge.send_goal(REQ) is None
    _, fb_cb, fut = client.sent[0]

    fb_cb(_feedback(4.5, x=0.5, y=0.5))
    assert _states(events) == ["accepted", "active"], "«принято» уходит первым, обратная связь не теряется"
    assert events[1]["distance_remaining"] == 4.5

    handle = _Handle(accepted=True)
    fut.complete(handle)
    assert _states(events) == ["accepted", "active"], "ответ Nav2 второго «принято» не шлёт"

    clock.t += 0.6
    fb_cb(_feedback(0.0, x=REQ.x, y=REQ.y))
    handle.result_future.complete(SimpleNamespace(status=4))
    assert _states(events) == ["accepted", "active", "active", "succeeded"]
    assert terminals == [True]


def test_cancel_before_the_goal_response_still_cancels_after_early_feedback():
    """Ранняя обратная связь не подменяет ответ Nav2: отмена до него уходит, как только появится handle."""
    bridge, client, events, _, _ = _make()
    bridge.send_goal(REQ)
    _, fb_cb, fut = client.sent[0]
    fb_cb(_feedback(4.5))
    assert bridge.cancel() is True
    handle = _Handle(accepted=True)
    fut.complete(handle)
    assert handle.cancel_calls == 1
    assert _states(events) == ["accepted", "active"]


def test_early_feedback_of_a_goal_nav2_then_rejects_ends_as_rejected():
    """Сервер, отвергший цель, обратной связи по ней не шлёт; если всё же прислал — итог за ответом Nav2."""
    bridge, client, events, terminals, _ = _make()
    bridge.send_goal(REQ)
    _, fb_cb, fut = client.sent[0]
    fb_cb(_feedback(4.5))
    fut.complete(_Handle(accepted=False))
    assert _states(events) == ["accepted", "active", "rejected"]
    assert terminals == [True]
    assert not bridge.has_active_goal()


def test_rejected_by_nav2():
    bridge, client, events, terminals, _ = _make()
    bridge.send_goal(REQ)
    client.sent[0][2].complete(_Handle(accepted=False))
    assert _states(events) == ["rejected"]
    assert events[0]["reason"] == "nav2_rejected"
    assert terminals == [True]


def test_send_failure_is_rejected_with_reason():
    bridge, client, events, _, _ = _make()
    bridge.send_goal(REQ)
    client.sent[0][2].complete(exc=RuntimeError("boom"))
    assert _states(events) == ["rejected"]
    assert "boom" in events[0]["reason"]


def test_non_terminal_result_is_not_reported_as_success():
    bridge, client, events, _, _ = _make()
    bridge.send_goal(REQ)
    handle = _Handle()
    client.sent[0][2].complete(handle)
    handle.result_future.complete(SimpleNamespace(status=0))
    assert _states(events)[-1] == "aborted"


def test_cancel_with_handle_calls_cancel_and_reports_canceled():
    bridge, client, events, terminals, _ = _make()
    bridge.send_goal(REQ)
    handle = _Handle()
    client.sent[0][2].complete(handle)
    assert bridge.cancel() is True
    assert handle.cancel_calls == 1
    handle.result_future.complete(SimpleNamespace(status=5))
    assert _states(events)[-1] == "canceled"
    assert terminals == [True]


def test_cancel_before_goal_response_cancels_on_accept():
    bridge, client, events, _, _ = _make()
    bridge.send_goal(REQ)
    assert bridge.cancel() is True
    handle = _Handle()
    client.sent[0][2].complete(handle)
    assert handle.cancel_calls == 1


def test_cancel_without_goal():
    bridge, _, _, _, _ = _make()
    assert bridge.cancel() is False


def test_preempted_goal_events_are_dropped():
    bridge, client, events, terminals, _ = _make()
    bridge.send_goal(REQ)
    old_handle = _Handle()
    client.sent[0][2].complete(old_handle)
    req2 = NavGoalRequest(seq=2, x=5.0, y=5.0, yaw=0.0)
    bridge.send_goal(req2)
    # Nav2 вытеснил старую цель: её ABORTED — не наш провал.
    old_handle.result_future.complete(SimpleNamespace(status=6))
    client.sent[0][1](SimpleNamespace(feedback=SimpleNamespace(distance_remaining=1.0)))
    assert [(e["seq"], e["state"]) for e in events] == [(1, "accepted")]
    assert terminals == []
    new_handle = _Handle()
    client.sent[1][2].complete(new_handle)
    assert [(e["seq"], e["state"]) for e in events][-1] == (2, "accepted")


def test_emit_failure_does_not_raise():
    client = _Client()
    bridge = Nav2GoalBridge(client, make_goal=lambda r: r, emit=lambda e: 1 / 0)
    bridge.send_goal(REQ)
    client.sent[0][2].complete(_Handle())  # не должно бросить


def test_check_timeout_noop_without_active_goal():
    bridge, _, events, terminals, clock = _make(result_timeout_s=10.0)
    clock.t += 999.0
    bridge.check_timeout()
    assert events == []
    assert terminals == []


def test_check_timeout_noop_before_deadline():
    bridge, client, events, _, clock = _make(result_timeout_s=10.0)
    bridge.send_goal(REQ)
    client.sent[0][2].complete(_Handle())
    clock.t += 9.9
    bridge.check_timeout()
    assert _states(events) == ["accepted"]


def test_check_timeout_aborts_when_accepted_without_feedback():
    """Nav2 принял цель и умолк — таймер стартует уже с accept."""
    bridge, client, events, terminals, clock = _make(result_timeout_s=10.0)
    bridge.send_goal(REQ)
    handle = _Handle()
    client.sent[0][2].complete(handle)
    clock.t += 10.1
    bridge.check_timeout()
    assert _states(events) == ["accepted", "aborted"]
    assert events[-1]["reason"] == NAV2_TIMEOUT_REASON
    assert handle.cancel_calls == 1
    assert terminals == [True]
    assert not bridge.has_active_goal()


def test_check_timeout_aborts_when_no_response_at_all():
    """Nav2 даже не ответил на send_goal — таймер стартует с send."""
    bridge, client, events, terminals, clock = _make(result_timeout_s=10.0)
    bridge.send_goal(REQ)
    clock.t += 10.1
    bridge.check_timeout()
    assert _states(events) == ["aborted"]
    assert events[-1]["reason"] == NAV2_TIMEOUT_REASON
    assert terminals == [True]


def test_feedback_resets_timeout_clock():
    bridge, client, events, _, clock = _make(result_timeout_s=10.0)
    bridge.send_goal(REQ)
    handle = _Handle()
    fb_cb = client.sent[0][1]
    client.sent[0][2].complete(handle)
    clock.t += 9.0
    fb_cb(SimpleNamespace(feedback=SimpleNamespace(distance_remaining=5.0)))
    clock.t += 9.0
    bridge.check_timeout()
    # 18с с accept, но только 9с с последнего feedback — ещё не пора.
    assert "aborted" not in _states(events)


def test_check_timeout_is_idempotent_after_finish():
    bridge, client, events, terminals, clock = _make(result_timeout_s=10.0)
    bridge.send_goal(REQ)
    clock.t += 10.1
    bridge.check_timeout()
    bridge.check_timeout()
    assert _states(events) == ["aborted"]
    assert terminals == [True]


def test_build_goal_sets_map_frame_and_quaternion():
    class Goal:
        def __init__(self):
            self.pose = SimpleNamespace(
                header=SimpleNamespace(frame_id="", stamp=None),
                pose=SimpleNamespace(
                    position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                ),
            )

    req = NavGoalRequest(seq=1, x=1.0, y=2.0, yaw=3.141592653589793)
    goal = build_navigate_to_pose_goal(Goal, req, "stamp")
    assert goal.pose.header.frame_id == "map"
    assert goal.pose.header.stamp == "stamp"
    assert (goal.pose.pose.position.x, goal.pose.pose.position.y) == (1.0, 2.0)
    assert abs(goal.pose.pose.orientation.z - 1.0) < 1e-9
    assert abs(goal.pose.pose.orientation.w) < 1e-9


# --- issue #5741: SUCCEEDED от Nav2 — прибытие, только если робот у цели ------------------------
#
# Цель мостика — REQ: (2,0; 3,0). Nav2 Humble закрывает успехом и цель, чей follow_path отменили извне;
# на стенде 14.12.2026 «доехал» пришёл за 0,0 с в 5,4 м от точки.


def test_succeeded_at_the_goal_stays_succeeded():
    bridge, client, events, terminals, _ = _make()
    fb_cb, handle = _accepted(bridge, client, REQ)
    fb_cb(_feedback(0.1, x=2.1, y=3.05))
    handle.result_future.complete(SimpleNamespace(status=4))
    assert _states(events)[-1] == "succeeded"
    assert "reason" not in events[-1]
    assert "distance_remaining" not in events[-1]
    assert terminals == [True]


def test_succeeded_far_from_the_goal_is_aborted_with_distance():
    bridge, client, events, terminals, _ = _make()
    fb_cb, handle = _accepted(bridge, client, REQ)
    # Робот в 5,4 м от цели, а Nav2 отвечает «доехал».
    fb_cb(_feedback(41.4, x=2.0 + 5.4, y=3.0))
    handle.result_future.complete(SimpleNamespace(status=4))
    assert _states(events)[-1] == "aborted"
    assert events[-1]["reason"] == ABORT_FAR_FROM_GOAL
    assert events[-1]["distance_remaining"] == pytest.approx(5.4)
    assert events[-1]["seq"] == REQ.seq
    assert terminals == [True]
    assert not bridge.has_active_goal()


def test_arrival_boundary_is_the_tolerance_itself():
    for offset, expected in ((ARRIVAL_MAX_DISTANCE_M, "succeeded"), (ARRIVAL_MAX_DISTANCE_M + 0.02, "aborted")):
        bridge, client, events, _, _ = _make()
        fb_cb, handle = _accepted(bridge, client, REQ)
        fb_cb(_feedback(0.0, x=REQ.x, y=REQ.y + offset))
        handle.result_future.complete(SimpleNamespace(status=4))
        assert _states(events)[-1] == expected, offset


def test_arrival_uses_the_last_feedback_pose_even_when_throttled():
    """Поза берётся из последней обратной связи, а не из последней, что ушла клиенту."""
    bridge, client, events, _, _ = _make()
    fb_cb, handle = _accepted(bridge, client, REQ)
    fb_cb(_feedback(9.0, x=11.0, y=3.0))  # ушла клиенту: робот далеко
    fb_cb(_feedback(0.1, x=2.0, y=3.1))  # придушена дросселем: робот у цели
    assert _states(events) == ["accepted", "active"]
    handle.result_future.complete(SimpleNamespace(status=4))
    assert _states(events)[-1] == "succeeded"


def test_arrival_far_after_throttled_feedback_is_aborted():
    """И наоборот: придушенная обратная связь «далеко» перекрывает прежнюю «у цели»."""
    bridge, client, events, _, _ = _make()
    fb_cb, handle = _accepted(bridge, client, REQ)
    fb_cb(_feedback(0.1, x=2.0, y=3.1))
    fb_cb(_feedback(9.0, x=11.0, y=3.0))
    handle.result_future.complete(SimpleNamespace(status=4))
    assert _states(events)[-1] == "aborted"
    assert events[-1]["distance_remaining"] == pytest.approx(9.0)


def test_no_feedback_falls_back_to_localization_pose():
    """«Доехал» за 0,0 с: обратной связи у цели не было — поза из локализации узла."""
    bridge, client, events, _, _ = _make(robot_pose=lambda: (9.353, -0.020, 0.4))
    req = NavGoalRequest(seq=7, x=4.0, y=0.0, yaw=0.0)  # стенд, сценарий tA2
    _, handle = _accepted(bridge, client, req)
    handle.result_future.complete(SimpleNamespace(status=4))
    assert _states(events)[-1] == "aborted"
    assert events[-1]["reason"] == ABORT_FAR_FROM_GOAL
    assert events[-1]["distance_remaining"] == pytest.approx(5.353, abs=1e-3)


def test_no_feedback_and_robot_already_at_the_goal_succeeds():
    """Цель в шаге от стоящего робота: Nav2 отвечает сразу, и это настоящее прибытие."""
    bridge, client, events, _, _ = _make(robot_pose=lambda: (2.1, 3.0, 0.9))
    _, handle = _accepted(bridge, client, REQ)
    handle.result_future.complete(SimpleNamespace(status=4))
    assert _states(events)[-1] == "succeeded"


def test_feedback_pose_wins_over_localization_pose():
    """Обратная связь Nav2 свежее локализации (та приходит раз в секунду)."""
    bridge, client, events, _, _ = _make(robot_pose=lambda: (50.0, 50.0, 0.1))
    fb_cb, handle = _accepted(bridge, client, REQ)
    fb_cb(_feedback(0.1, x=2.0, y=3.0))
    handle.result_future.complete(SimpleNamespace(status=4))
    assert _states(events)[-1] == "succeeded"


def test_stale_localization_pose_does_not_refute_success():
    """Поза старше срока — робот мог уехать от неё: сверять не с чем, ответ Nav2 остаётся."""
    bridge, client, events, _, _ = _make(robot_pose=lambda: (50.0, 50.0, ARRIVAL_POSE_MAX_AGE_S + 0.1))
    _, handle = _accepted(bridge, client, REQ)
    handle.result_future.complete(SimpleNamespace(status=4))
    assert _states(events)[-1] == "succeeded"


def test_localization_pose_at_the_age_limit_is_still_used():
    bridge, client, events, _, _ = _make(robot_pose=lambda: (50.0, 50.0, ARRIVAL_POSE_MAX_AGE_S))
    _, handle = _accepted(bridge, client, REQ)
    handle.result_future.complete(SimpleNamespace(status=4))
    assert _states(events)[-1] == "aborted"


def test_stale_feedback_pose_falls_back_to_localization():
    """Обратная связь замолчала задолго до ответа — её поза не годится, берём локализацию."""
    bridge, client, events, _, clock = _make(robot_pose=lambda: (2.0, 3.0, 0.2))
    fb_cb, handle = _accepted(bridge, client, REQ)
    fb_cb(_feedback(9.0, x=11.0, y=3.0))
    clock.t += ARRIVAL_POSE_MAX_AGE_S + 0.1
    handle.result_future.complete(SimpleNamespace(status=4))
    assert _states(events)[-1] == "succeeded"


def test_stale_feedback_pose_without_localization_does_not_refute_success():
    bridge, client, events, _, clock = _make()
    fb_cb, handle = _accepted(bridge, client, REQ)
    fb_cb(_feedback(9.0, x=11.0, y=3.0))
    clock.t += ARRIVAL_POSE_MAX_AGE_S + 0.1
    handle.result_future.complete(SimpleNamespace(status=4))
    assert _states(events)[-1] == "succeeded"


def test_no_pose_at_all_keeps_nav2_answer():
    for robot_pose in (None, lambda: None):
        bridge, client, events, _, _ = _make(robot_pose=robot_pose)
        fb_cb, handle = _accepted(bridge, client, REQ)
        fb_cb(_feedback(4.5))  # обратная связь без current_pose
        handle.result_future.complete(SimpleNamespace(status=4))
        assert _states(events)[-1] == "succeeded"


def test_feedback_pose_in_another_frame_is_ignored():
    """Позу не в map с целью не сравнить: она не опровергает успех и не заслоняет локализацию."""
    bridge, client, events, _, _ = _make()
    fb_cb, handle = _accepted(bridge, client, REQ)
    fb_cb(_feedback(0.1, x=50.0, y=50.0, frame="odom"))
    handle.result_future.complete(SimpleNamespace(status=4))
    assert _states(events)[-1] == "succeeded"

    bridge, client, events, _, _ = _make(robot_pose=lambda: (50.0, 50.0, 0.1))
    fb_cb, handle = _accepted(bridge, client, REQ)
    fb_cb(_feedback(0.1, x=2.0, y=3.0, frame=""))  # bt_navigator не нашёл tf
    handle.result_future.complete(SimpleNamespace(status=4))
    assert _states(events)[-1] == "aborted"


def test_broken_pose_source_does_not_raise_and_keeps_nav2_answer():
    def broken():
        raise RuntimeError("нет позы")

    for robot_pose in (broken, lambda: (50.0, 50.0, float("nan")), lambda: (50.0, 50.0, -1.0), lambda: (50.0, 50.0, None)):
        bridge, client, events, terminals, _ = _make(robot_pose=robot_pose)
        _, handle = _accepted(bridge, client, REQ)
        handle.result_future.complete(SimpleNamespace(status=4))  # не должно бросить
        assert _states(events)[-1] == "succeeded"
        assert terminals == [True]


def test_non_finite_localization_pose_does_not_refute_success():
    bridge, client, events, _, _ = _make(robot_pose=lambda: (float("nan"), 3.0, 0.1))
    _, handle = _accepted(bridge, client, REQ)
    handle.result_future.complete(SimpleNamespace(status=4))
    assert _states(events)[-1] == "succeeded"


@pytest.mark.parametrize("status,state", [(5, "canceled"), (6, "aborted")])
def test_arrival_check_applies_to_success_only(status, state):
    """Отмена и отказ Nav2 остаются как есть — где бы робот ни стоял, причины far_from_goal нет."""
    bridge, client, events, _, _ = _make(robot_pose=lambda: (50.0, 50.0, 0.1))
    fb_cb, handle = _accepted(bridge, client, REQ)
    fb_cb(_feedback(9.0, x=11.0, y=3.0))
    handle.result_future.complete(SimpleNamespace(status=status))
    assert _states(events)[-1] == state
    assert "reason" not in events[-1]
    assert "distance_remaining" not in events[-1]


def test_pose_of_a_preempted_goal_is_not_used_for_the_new_one():
    """Поза обратной связи принадлежит цели: у новой цели сверка идёт по её собственной."""
    bridge, client, events, _, _ = _make()
    old_fb, _ = _accepted(bridge, client, REQ)
    old_fb(_feedback(0.1, x=2.0, y=3.0))
    req2 = NavGoalRequest(seq=2, x=20.0, y=20.0, yaw=0.0)
    new_fb, new_handle = _accepted(bridge, client, req2)
    old_fb(_feedback(0.1, x=20.0, y=20.0))  # опоздавшая обратная связь старой цели — мимо
    new_fb(_feedback(30.0, x=2.0, y=3.0))
    new_handle.result_future.complete(SimpleNamespace(status=4))
    assert (events[-1]["seq"], events[-1]["state"], events[-1].get("reason")) == (2, "aborted", ABORT_FAR_FROM_GOAL)


def test_new_goal_without_feedback_does_not_inherit_the_old_goal_pose():
    """Без своей обратной связи новая цель сверяется по локализации, а не по позе вытесненной цели."""
    bridge, client, events, _, _ = _make(robot_pose=lambda: (30.0, 30.0, 0.2))
    old_fb, _ = _accepted(bridge, client, REQ)
    old_fb(_feedback(0.1, x=20.0, y=20.0))  # по позе старой цели робот стоит там, куда пойдёт новая
    req2 = NavGoalRequest(seq=2, x=20.0, y=20.0, yaw=0.0)
    _, new_handle = _accepted(bridge, client, req2)
    new_handle.result_future.complete(SimpleNamespace(status=4))
    assert (events[-1]["seq"], events[-1]["state"], events[-1].get("reason")) == (2, "aborted", ABORT_FAR_FROM_GOAL)


def test_feedback_pose_xy_reads_map_pose_only():
    assert feedback_pose_xy(_feedback(1.0, x=1.5, y=-2.5).feedback) == (1.5, -2.5)
    assert feedback_pose_xy(_feedback(1.0, x=1, y=2, frame="/map").feedback) == (1.0, 2.0)
    assert feedback_pose_xy(_feedback(1.0).feedback) is None
    assert feedback_pose_xy(None) is None
    for frame in ("odom", "", None, 5):
        assert feedback_pose_xy(_feedback(1.0, x=1.5, y=2.5, frame=frame).feedback) is None
    for x, y in ((float("nan"), 0.0), (0.0, float("inf")), (True, 0.0), ("1", 0.0), (None, 0.0)):
        assert feedback_pose_xy(_feedback(1.0, x=0.0, y=0.0).feedback) == (0.0, 0.0)
        broken = _feedback(1.0, x=0.0, y=0.0).feedback
        broken.current_pose.pose.position.x = x
        broken.current_pose.pose.position.y = y
        assert feedback_pose_xy(broken) is None


def test_active_goal_key_is_the_accepted_goal_uuid_until_the_end():
    """«ГОЛОВА» называет цель консоли «с пульта»: ключ — ``goal_id.uuid`` принятой цели, как у ``nav_activity``."""
    bridge, client, _events, _terminals, _clock = _make()
    assert bridge.active_goal_key() is None
    assert bridge.send_goal(REQ) is None
    assert bridge.active_goal_key() is None  # Nav2 ещё не ответил — идентификатора нет
    _, _, fut = client.sent[-1]
    handle = _Handle(accepted=True)
    handle.goal_id = SimpleNamespace(uuid=list(range(16)))
    fut.complete(handle)
    assert bridge.active_goal_key() == bytes(range(16)).hex()
    handle.result_future.complete(SimpleNamespace(status=4))
    assert bridge.active_goal_key() is None


# --- причина отказа из итога цели: Nav2 1.5 называет её сам (error_code / error_msg) -------------
#
# Nav2 Humble отдаёт пустой итог (``std_msgs/Empty result``) — причины нет, оператор видит «сдался».

ERROR_NAMES = {
    208: "nav2_error_planner_no_valid_path",
    105: "nav2_error_controller_failed_to_make_progress",
}
NAV_LOGGER = "rob_box_quest.nav2_goal"


def _result(status, error_code=None, error_msg=""):
    """Ответ на цель: с ``error_code`` — итог Nav2 1.5, без него — пустой итог Nav2 Humble."""
    result = SimpleNamespace(result=SimpleNamespace())
    if error_code is not None:
        result = SimpleNamespace(error_code=error_code, error_msg=error_msg)
    return SimpleNamespace(status=status, result=result)


def _warnings(caplog):
    return [record.getMessage() for record in caplog.records if record.levelno >= logging.WARNING]


def test_aborted_goal_carries_the_reason_nav2_named(caplog):
    bridge, client, events, terminals, _ = _make(error_names=ERROR_NAMES)
    _, handle = _accepted(bridge, client, REQ)
    with caplog.at_level(logging.INFO, logger=NAV_LOGGER):
        nav2_words = "GridBased: failed to create plan,\n no valid path found"
        handle.result_future.complete(_result(6, 208, nav2_words))
    assert events[-1] == {
        "type": "nav_status", "state": "aborted", "seq": 1, "x": 2.0, "y": 3.0, "yaw": 0.5, "ts_ms": 123,
        "reason": "nav2_error_planner_no_valid_path",
    }
    assert terminals == [True]
    assert not bridge.has_active_goal()
    # В журнале — и причина, и код, и слова самого Nav2 одной строкой.
    (warning,) = _warnings(caplog)
    assert "seq=1" in warning
    assert "nav2_error_planner_no_valid_path" in warning
    assert "208" in warning
    assert "GridBased: failed to create plan, no valid path found" in warning


def test_aborted_goal_of_nav2_without_error_codes_has_no_reason(caplog):
    """Nav2 Humble: итог пуст — событие такое же, как до появления причин."""
    bridge, client, events, _, _ = _make(error_names={})
    _, handle = _accepted(bridge, client, REQ)
    with caplog.at_level(logging.INFO, logger=NAV_LOGGER):
        handle.result_future.complete(_result(6))
    assert _states(events)[-1] == "aborted"
    assert "reason" not in events[-1]
    assert _warnings(caplog) == []


def test_aborted_goal_with_the_none_code_has_no_reason(caplog):
    """Nav2 1.5 сдался, но кода не поставил (``NONE``) — причину не выдумываем."""
    bridge, client, events, _, _ = _make(error_names=ERROR_NAMES)
    _, handle = _accepted(bridge, client, REQ)
    with caplog.at_level(logging.INFO, logger=NAV_LOGGER):
        handle.result_future.complete(_result(6, 0, ""))
    assert _states(events)[-1] == "aborted"
    assert "reason" not in events[-1]
    assert _warnings(caplog) == []


def test_error_code_outside_the_table_reaches_the_client_as_a_number():
    bridge, client, events, _, _ = _make(error_names=ERROR_NAMES)
    _, handle = _accepted(bridge, client, REQ)
    handle.result_future.complete(_result(6, 4242, "something new"))
    assert events[-1]["reason"] == "nav2_error_4242"


def test_bridge_without_a_table_still_reports_the_code():
    bridge, client, events, _, _ = _make()
    _, handle = _accepted(bridge, client, REQ)
    handle.result_future.complete(_result(6, 105, "Failed to make progress"))
    assert events[-1]["reason"] == "nav2_error_105"


def test_non_terminal_result_with_an_error_code_is_aborted_with_that_reason():
    bridge, client, events, _, _ = _make(error_names=ERROR_NAMES)
    _, handle = _accepted(bridge, client, REQ)
    handle.result_future.complete(_result(0, 105, "Failed to make progress"))
    assert _states(events)[-1] == "aborted"
    assert events[-1]["reason"] == "nav2_error_controller_failed_to_make_progress"


@pytest.mark.parametrize("status,state", [(4, "succeeded"), (5, "canceled")])
def test_only_an_aborted_goal_takes_its_reason_from_the_result(status, state, caplog):
    """«Доехал» и «отменено» — не отказ: код в итоге, даже если он там есть, причиной не становится."""
    bridge, client, events, _, _ = _make(error_names=ERROR_NAMES)
    _, handle = _accepted(bridge, client, REQ)
    with caplog.at_level(logging.INFO, logger=NAV_LOGGER):
        handle.result_future.complete(_result(status, 208, "stale"))
    assert _states(events)[-1] == state
    assert "reason" not in events[-1]
    assert _warnings(caplog) == []


def test_succeeded_far_from_the_goal_keeps_its_own_reason():
    """Сверка прибытия (#5741) сильнее кода в итоге: Nav2 сказал «доехал», причина — «не у цели»."""
    bridge, client, events, _, _ = _make(error_names=ERROR_NAMES)
    fb_cb, handle = _accepted(bridge, client, REQ)
    fb_cb(_feedback(5.4, x=7.4, y=3.0))
    handle.result_future.complete(_result(4, 208, "stale"))
    assert events[-1]["state"] == "aborted"
    assert events[-1]["reason"] == ABORT_FAR_FROM_GOAL


def test_result_that_cannot_be_read_keeps_its_transport_reason():
    bridge, client, events, _, _ = _make(error_names=ERROR_NAMES)
    _, handle = _accepted(bridge, client, REQ)
    handle.result_future.complete(exc=RuntimeError("link lost"))
    assert _states(events)[-1] == "aborted"
    assert events[-1]["reason"] == "result_failed: link lost"


def test_preempted_goal_result_with_an_error_code_is_dropped_silently(caplog):
    """Итог вытесненной цели никому не уходит — и «Nav2 сдался» про неё в журнал не пишется."""
    bridge, client, events, terminals, _ = _make(error_names=ERROR_NAMES)
    _, old_handle = _accepted(bridge, client, REQ)
    bridge.send_goal(NavGoalRequest(seq=2, x=5.0, y=5.0, yaw=0.0))
    with caplog.at_level(logging.INFO, logger=NAV_LOGGER):
        old_handle.result_future.complete(_result(6, 105, "Failed to make progress"))
    assert [(e["seq"], e["state"]) for e in events] == [(1, "accepted")]
    assert terminals == []
    assert _warnings(caplog) == []
    assert bridge.has_active_goal()


class _FakeGoal:
    def __init__(self):
        self.pose = SimpleNamespace(
            header=SimpleNamespace(frame_id="", stamp=None),
            pose=SimpleNamespace(
                position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
        )


def _install_fake_ros(monkeypatch, result_constants):
    """Подложить ``nav2_msgs.action`` и ``rclpy.action``: мост соберётся на них, как на настоящих."""
    made = {}

    def action_client(node, action_type, name):
        made["args"] = (node, action_type, name)
        made["client"] = _Client()
        return made["client"]

    def action(constants):
        return SimpleNamespace(Goal=_FakeGoal, Result=type("Result", (), dict(constants)))

    actions = ModuleType("nav2_msgs.action")
    for action_name, constants in result_constants.items():
        setattr(actions, action_name, action(constants))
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


def _fake_node():
    clock = SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: "stamp"))
    return SimpleNamespace(get_clock=lambda: clock)


def test_created_bridge_names_reasons_by_the_installed_nav2_msgs(monkeypatch, caplog):
    """Таблица причин берётся из установленного ``nav2_msgs`` при сборке моста — чисел в коде консоли нет."""
    made, actions = _install_fake_ros(
        monkeypatch,
        {
            "NavigateToPose": {"NONE": 0, "TF_ERROR": 9002},
            "ComputePathToPose": {"NONE": 0, "NO_VALID_PATH": 208},
            "FollowPath": {"NONE": 0, "FAILED_TO_MAKE_PROGRESS": 105},
        },
    )
    events = []
    node = _fake_node()
    with caplog.at_level(logging.INFO, logger=NAV_LOGGER):
        bridge = create_nav2_goal_bridge(node, emit=events.append)
    assert made["args"] == (node, actions.NavigateToPose, NAV2_ACTION_NAME)
    assert any("error_code" in record.getMessage() and ": 3" in record.getMessage() for record in caplog.records)
    for seq, code, reason in (
        (1, 208, "nav2_error_planner_no_valid_path"),
        (2, 105, "nav2_error_controller_failed_to_make_progress"),
        (3, 9002, "nav2_error_navigator_tf_error"),
    ):
        _, handle = _accepted(bridge, made["client"], NavGoalRequest(seq=seq, x=1.0, y=1.0, yaw=0.0))
        handle.result_future.complete(_result(6, code, "why"))
        assert (events[-1]["seq"], events[-1]["state"], events[-1]["reason"]) == (seq, "aborted", reason)
    # Цель ушла в Nav2 настоящим сообщением из того же пакета.
    goal = made["client"].sent[0][0]
    assert isinstance(goal, _FakeGoal)
    assert goal.pose.header.frame_id == "map"


def test_created_bridge_on_nav2_without_error_codes_says_so_and_gives_no_reason(monkeypatch, caplog):
    """Nav2 Humble: констант в итогах нет — мост так и пишет в журнал, отказ остаётся без причины."""
    made, _ = _install_fake_ros(monkeypatch, {"NavigateToPose": {}, "ComputePathToPose": {}, "FollowPath": {}})
    events = []
    with caplog.at_level(logging.INFO, logger=NAV_LOGGER):
        bridge = create_nav2_goal_bridge(_fake_node(), emit=events.append)
    assert any("без кода" in record.getMessage() for record in caplog.records)
    _, handle = _accepted(bridge, made["client"], REQ)
    handle.result_future.complete(_result(6))
    assert events[-1]["state"] == "aborted"
    assert "reason" not in events[-1]
