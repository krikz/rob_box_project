"""QuestBridge ↔ цели консоли (#6302): мост узла держит DriveGoals как ``bridge.goals``; стоп и тик идут через них."""

from __future__ import annotations

from unittest.mock import MagicMock

# Фикстура ``quest_node_mod`` (ROS-заглушки) приходит из test/unit/conftest.py.
from rob_box_quest.core.nav_goal import NavGoalRequest

REQ = NavGoalRequest(seq=1, x=1.0, y=2.0, yaw=0.0)


class _WS:
    def broadcast_frame(self, ui_name, payload):
        return 1

    def get_active_sessions(self):
        return 1


def _bridge(mod):
    return mod.QuestBridge(
        node=MagicMock(),
        cmd_vel_quest_pub=MagicMock(),
        cmd_vel_emergency_pub=MagicMock(),
        ws_server=_WS(),
    )


def _dock():
    dock = MagicMock()
    dock.refusal.return_value = None
    dock.send.return_value = None
    dock.cancel.return_value = True
    dock.has_active.return_value = True
    return dock


def test_bridge_carries_the_console_goals(quest_node_mod):
    bridge = _bridge(quest_node_mod)
    assert bridge.goals.dock is None
    assert bridge.goals.dock_request("quest:x", 1, "dock") == "dock_unavailable"


def test_emergency_lock_of_the_bridge_blocks_docking_and_emergency_stop_cancels_it(quest_node_mod):
    bridge = _bridge(quest_node_mod)
    bridge.goals.dock = _dock()
    bridge.emergency_stop()
    bridge.goals.dock.cancel.assert_called_once_with()
    assert bridge.goals.dock_request("quest:x", 1, "dock") == "emergency_active"
    bridge.reset()  # оператор явно снял стоп
    assert bridge.goals.dock_request("quest:x", 1, "dock") is None


def test_attached_nav2_is_the_goals_nav2_and_a_new_goal_cancels_docking(quest_node_mod):
    bridge = _bridge(quest_node_mod)
    nav2 = MagicMock()
    nav2.send_goal.return_value = None
    bridge.attach_nav2(nav2)
    bridge.goals.dock = _dock()
    assert bridge.goals.nav2 is nav2
    assert bridge.nav_goal("quest:x", REQ) is None
    bridge.goals.dock.cancel.assert_called_once_with()


def test_host_timer_checks_the_docking_timeout_too(quest_node_mod):
    bridge = _bridge(quest_node_mod)
    bridge.goals.dock = _dock()
    bridge.nav2_check_timeout()
    bridge.goals.dock.check_timeout.assert_called_once_with()
