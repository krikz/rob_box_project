"""drive_goals.DriveGoals (#3151, #6302): общие правила nav-цели и стыковки консоли — без rclpy."""

from __future__ import annotations

from unittest.mock import MagicMock

from rob_box_quest.core.nav_goal import NavGoalRequest
from rob_box_quest.drive_goals import DriveGoals

REQ = NavGoalRequest(seq=1, x=1.0, y=2.0, yaw=0.0)


def _goals(emergency=False):
    state = {"emergency": emergency}
    goals = DriveGoals(MagicMock(), lambda: state["emergency"])
    return goals, state


def _dock(refusal=None, send=None, cancel=True, active=False):
    dock = MagicMock()
    dock.refusal.return_value = refusal
    dock.send.return_value = send
    dock.cancel.return_value = cancel
    dock.has_active.return_value = active
    return dock


def _nav2(cancel=True):
    nav2 = MagicMock()
    nav2.send_goal.return_value = None
    nav2.cancel.return_value = cancel
    return nav2


def test_without_bridges_everything_is_honestly_unavailable():
    goals, _ = _goals()
    assert goals.nav_goal("quest:x", REQ) == "nav2_unavailable"
    assert goals.nav_cancel("quest:x") is False
    assert goals.dock_request("quest:x", 1, "dock") == "dock_unavailable"
    assert goals.dock_cancel("quest:x") is False
    assert goals.dock_active() is False
    assert goals.stop_all() == []
    goals.check_timeout()  # не падает


def test_emergency_lock_blocks_both():
    goals, _ = _goals(emergency=True)
    goals.nav2 = _nav2()
    goals.dock = _dock()
    assert goals.nav_goal("quest:x", REQ) == "emergency_active"
    assert goals.dock_request("quest:x", 1, "dock") == "emergency_active"
    goals.nav2.send_goal.assert_not_called()
    goals.dock.send.assert_not_called()


def test_dock_is_sent_after_own_nav_goal_is_cancelled():
    goals, _ = _goals()
    calls = []
    goals.nav2 = _nav2()
    goals.nav2.cancel.side_effect = lambda: calls.append("nav_cancel") or True
    goals.dock = _dock()
    goals.dock.send.side_effect = lambda seq, action: calls.append(("send", seq, action))
    assert goals.dock_request("quest:x", 3, "undock") is None
    assert calls == ["nav_cancel", ("send", 3, "undock")]


def test_refused_dock_does_not_stop_the_nav_goal():
    """Отказ стыковки (сервер не готов / уже занят) робота не останавливает."""
    goals, _ = _goals()
    goals.nav2 = _nav2()
    goals.dock = _dock(refusal="dock_busy")
    assert goals.dock_request("quest:x", 3, "dock") == "dock_busy"
    goals.nav2.cancel.assert_not_called()
    goals.dock.send.assert_not_called()


def test_new_nav_goal_cancels_docking():
    goals, _ = _goals()
    goals.nav2 = _nav2()
    goals.dock = _dock()
    assert goals.nav_goal("quest:x", REQ) is None
    goals.dock.cancel.assert_called_once_with()
    goals.nav2.send_goal.assert_called_once_with(REQ)


def test_cancels_go_to_their_bridges():
    goals, _ = _goals()
    goals.nav2 = _nav2(cancel=False)
    goals.dock = _dock(cancel=True)
    assert goals.nav_cancel("quest:x") is False
    assert goals.dock_cancel("quest:x") is True


def test_emergency_stop_cancels_both_and_says_what():
    goals, _ = _goals()
    goals.nav2 = _nav2(cancel=True)
    goals.dock = _dock(cancel=True)
    assert goals.stop_all() == ["nav-цель", "стыковка"]
    goals.dock.cancel.return_value = False
    goals.nav2.cancel.return_value = False
    assert goals.stop_all() == []


def test_host_timer_checks_both_timeouts():
    goals, _ = _goals()
    goals.nav2 = _nav2()
    goals.dock = _dock()
    goals.check_timeout()
    goals.nav2.check_timeout.assert_called_once_with()
    goals.dock.check_timeout.assert_called_once_with()


def test_dock_active_comes_from_the_docking_bridge():
    goals, _ = _goals()
    goals.dock = _dock(active=True)
    assert goals.dock_active() is True
