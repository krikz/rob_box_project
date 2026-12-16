"""Сторож сирот FollowPath: срабатывание ноды целиком — отмена цели и ноль туда, куда пишет Nav2 (#4458, #5455).

Решение «гасить ли» проверяет test_followpath_orphan.py на чистой функции. Здесь — проводка ноды: такт,
запрос отмены по ``goal_id`` и нулевая скорость. Со сглаживателем Nav2 в цепочке ноль идёт на его вход
(``/cmd_vel_nav``), без него — прямо на вход navigation у twist_mux (``/cmd_vel``).
"""

import types
from pathlib import Path

import pytest

from rob_box_nav_common.follow_path_halt import NAV_CMD_VEL_TOPIC, NAV_RAW_CMD_VEL_TOPIC, ZERO_TWIST_REPEATS
from rob_box_teleop import followpath_orphan as fo
from rob_box_teleop.followpath_watchdog_node import FOLLOW_STATUS_TOPIC, PARENT_STATUS_TOPICS, FollowPathWatchdogNode

REPO = Path(__file__).resolve().parents[3]
NAV2 = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
_TO_POSE = PARENT_STATUS_TOPICS[0][1]
ORPHAN = 7


def _status(node, topic, goal_id, code):
    goal_info = types.SimpleNamespace(
        goal_id=types.SimpleNamespace(uuid=bytes([goal_id]) * 16), stamp=types.SimpleNamespace(sec=100, nanosec=0)
    )
    message = types.SimpleNamespace(status_list=[types.SimpleNamespace(goal_info=goal_info, status=code)])
    for subscribed_topic, callback in node.subscriptions:
        if subscribed_topic == topic:
            callback(message)


@pytest.fixture
def orphaned(node_params):
    """Родительская цель отменена, FollowPath едет: сирота. Часы ноды — в руках теста."""
    node_params["nav2_params_file"] = str(NAV2)
    # Здесь проверяется сторож сирот; сторож локализации (#5379) — в test_localization_guard_runner.py.
    node_params["localization_guard_enabled"] = False
    node = FollowPathWatchdogNode()
    node.clock = {"t": 100.0}
    node._now = lambda: node.clock["t"]
    node._cancel_client.service_is_ready.return_value = True
    _status(node, _TO_POSE, 1, fo.STATUS_CANCELED)
    _status(node, FOLLOW_STATUS_TOPIC, ORPHAN, fo.STATUS_EXECUTING)
    return node


def _wait_out_the_orphan(node):
    node._tick()  # сирота замечена, отсчёт пошёл
    node.clock["t"] += node._timeout + 0.2
    node._tick()  # дольше порога — отмена и ноль


def _zeros(node):
    return {topic: publisher.messages for topic, publisher in node.publishers}


@pytest.mark.parametrize(
    "subscribers, zero_topic, silent_topic",
    [
        ([], NAV_CMD_VEL_TOPIC, NAV_RAW_CMD_VEL_TOPIC),
        (["velocity_smoother"], NAV_RAW_CMD_VEL_TOPIC, NAV_CMD_VEL_TOPIC),
        (["rosbag2_recorder"], NAV_CMD_VEL_TOPIC, NAV_RAW_CMD_VEL_TOPIC),
    ],
)
def test_orphan_is_cancelled_and_zero_goes_where_nav2_writes(orphaned, subscribers, zero_topic, silent_topic):
    orphaned.graph_subscribers = {NAV_RAW_CMD_VEL_TOPIC: subscribers}
    _wait_out_the_orphan(orphaned)
    request = orphaned._cancel_client.call_async.call_args.args[0]
    assert bytes(request.goal_info.goal_id.uuid) == bytes([ORPHAN]) * 16
    sent = _zeros(orphaned)
    assert len(sent[zero_topic]) == ZERO_TWIST_REPEATS
    assert all((twist.linear.x, twist.angular.z) == (0.0, 0.0) for twist in sent[zero_topic])
    assert sent[silent_topic] == []
    warning = orphaned.get_logger().warning.call_args.args[0]
    assert "#4458 сирота FollowPath goal_id=" in warning and f"ноль в {zero_topic}" in warning


def test_zero_is_repeated_when_the_cancel_is_confirmed(orphaned):
    orphaned.graph_subscribers = {NAV_RAW_CMD_VEL_TOPIC: ["velocity_smoother"]}
    _wait_out_the_orphan(orphaned)
    done = orphaned._cancel_client.call_async.return_value.add_done_callback.call_args.args[0]
    done(types.SimpleNamespace(result=lambda: types.SimpleNamespace(return_code=0)))
    sent = _zeros(orphaned)
    assert len(sent[NAV_RAW_CMD_VEL_TOPIC]) == 2 * ZERO_TWIST_REPEATS
    assert sent[NAV_CMD_VEL_TOPIC] == []


def test_orphan_is_left_alone_until_the_timeout(orphaned):
    orphaned._tick()
    orphaned.clock["t"] += orphaned._timeout - 0.2
    orphaned._tick()
    assert orphaned._cancel_client.call_async.call_count == 0
    assert all(messages == [] for messages in _zeros(orphaned).values())
