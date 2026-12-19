"""Сторож локализации в ноде followpath_watchdog (#5379, шаг 2): подписки, отмена целей, ноль скорости, журнал.

Решение «закрыт / открыт» проверяет test_localization_guard.py на чистой логике. Здесь — проводка: что нода слушает,
что и когда отменяет, куда шлёт ноль.
"""

import json
import types
from pathlib import Path

import pytest

from rob_box_nav_common.follow_path_halt import NAV_CMD_VEL_TOPIC
from rob_box_teleop import followpath_orphan as fo
from rob_box_teleop.followpath_watchdog_node import FOLLOW_STATUS_TOPIC, PARENT_STATUS_TOPICS, FollowPathWatchdogNode
from rob_box_nav_common import localization_guard_status as guard_status
from rob_box_teleop import localization_guard_runner as runner
from rob_box_teleop.localization_guard_runner import LOC_TOPIC, ODOM_TOPIC

_TO_POSE = PARENT_STATUS_TOPICS[0][1]
NAV2 = Path(__file__).resolve().parents[3] / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"


def _status(node, topic, goal_id, code):
    goal_info = types.SimpleNamespace(
        goal_id=types.SimpleNamespace(uuid=bytes([goal_id]) * 16), stamp=types.SimpleNamespace(sec=100, nanosec=0)
    )
    message = types.SimpleNamespace(status_list=[types.SimpleNamespace(goal_info=goal_info, status=code)])
    for subscribed_topic, callback in node.subscriptions:
        if subscribed_topic == topic:
            callback(message)


def _publish(node, topic):
    for subscribed_topic, callback in node.subscriptions:
        if subscribed_topic == topic:
            callback(types.SimpleNamespace())


def _guarded_node(node_params):
    node_params["nav2_params_file"] = str(NAV2)
    node = FollowPathWatchdogNode()
    clock = {"t": 100.0}
    node._now = lambda: clock["t"]
    node._loc_guard._now = lambda: clock["t"]
    node._cancel_client.service_is_ready.return_value = True
    for client in node._loc_guard._clients.values():
        client.service_is_ready.return_value = True
    node.graph_subscribers = {}
    node.clock = clock
    return node


@pytest.fixture
def guarded(node_params):
    return _guarded_node(node_params)


@pytest.fixture
def guarded_factory(node_params):
    """Нода создаётся в тесте: подмены модуля (QoS) делаются до неё."""
    return lambda: _guarded_node(node_params)


def _feed(node, seconds, odom=True, loc_every=None):
    """``seconds`` секунд тактов по 0.1 с; /odom на каждый такт, поза узла — раз в ``loc_every`` с."""
    steps = int(round(seconds / 0.1))
    for step in range(steps):
        node.clock["t"] = round(node.clock["t"] + 0.1, 6)
        if odom:
            _publish(node, ODOM_TOPIC)
        if loc_every and step % int(round(loc_every / 0.1)) == 0:
            _publish(node, LOC_TOPIC)
        node._tick()


def _nav_cancels(node):
    return node._loc_guard._clients["navigate_to_pose"].call_async.call_count


def test_guard_listens_to_odom_and_map_node_pose(guarded):
    topics = {topic for topic, _ in guarded.subscriptions}
    assert {ODOM_TOPIC, LOC_TOPIC} <= topics


def test_goal_while_map_node_is_not_up_is_cancelled_with_zero_speed(guarded):
    _status(guarded, _TO_POSE, 1, fo.STATUS_EXECUTING)
    _status(guarded, FOLLOW_STATUS_TOPIC, 2, fo.STATUS_EXECUTING)
    guarded._tick()
    request = guarded._loc_guard._clients["navigate_to_pose"].call_async.call_args.args[0]
    assert request is not None  # нулевой goal_id — «все цели» action
    assert guarded._cancel_client.call_async.call_count == 1  # follow_path — тем же клиентом, что у сирот
    sent = {topic: publisher.messages for topic, publisher in guarded.publishers}
    assert sent[NAV_CMD_VEL_TOPIC] and all(t.linear.x == 0.0 and t.angular.z == 0.0 for t in sent[NAV_CMD_VEL_TOPIC])
    warnings = " ".join(str(c.args[0]) for c in guarded.get_logger().warning.call_args_list)
    assert "#5379 navigate_to_pose: локализации нет (start)" in warnings


def test_cancel_is_repeated_at_most_once_a_second_while_closed(guarded):
    _status(guarded, _TO_POSE, 1, fo.STATUS_EXECUTING)
    _feed(guarded, 2.5, odom=False)
    assert _nav_cancels(guarded) == 3  # 100.1, 101.1, 102.1


def test_live_localization_lets_goals_run(guarded):
    _feed(guarded, 2.0, loc_every=1.0)  # открылся
    assert not guarded._loc_guard.state.closed
    _status(guarded, _TO_POSE, 1, fo.STATUS_EXECUTING)
    _feed(guarded, 3.0, loc_every=1.0)
    assert _nav_cancels(guarded) == 0
    infos = " ".join(str(c.args[0]) for c in guarded.get_logger().info.call_args_list)
    assert "#5379 локализация жива" in infos


def test_odom_gap_mid_goal_cancels_and_logs_the_reason(guarded):
    _feed(guarded, 2.0, loc_every=1.0)
    _status(guarded, _TO_POSE, 1, fo.STATUS_EXECUTING)
    _feed(guarded, 0.7, odom=False)  # контейнер rtabmap перезапускается
    assert guarded._loc_guard.state.closed and guarded._loc_guard.state.reason == "odom_gap"
    assert _nav_cancels(guarded) == 1
    warnings = " ".join(str(c.args[0]) for c in guarded.get_logger().warning.call_args_list)
    assert "#5379 локализация мертва (odom_gap)" in warnings


def test_disabled_guard_neither_listens_nor_cancels(node_params):
    node_params["localization_guard_enabled"] = False
    node_params["nav2_params_file"] = str(NAV2)
    node = FollowPathWatchdogNode()
    assert not {ODOM_TOPIC, LOC_TOPIC} & {topic for topic, _ in node.subscriptions}
    node._now = lambda: 100.0
    _status(node, _TO_POSE, 1, fo.STATUS_EXECUTING)
    node._tick()
    assert node._cancel_client.call_async.call_count == 0


# -- состояние на шине: тул навигации и консоль читают, почему поездку сняли (#5379) ------------------------------
@pytest.fixture
def latched_qos(monkeypatch):
    """QoS издателя как простой объект с полями, которыми его создали."""
    monkeypatch.setattr(runner, "QoSProfile", lambda **kwargs: types.SimpleNamespace(**kwargs))
    monkeypatch.setattr(runner, "DurabilityPolicy", types.SimpleNamespace(TRANSIENT_LOCAL="transient_local"))
    monkeypatch.setattr(runner, "ReliabilityPolicy", types.SimpleNamespace(RELIABLE="reliable"))


def _states(node):
    messages = [publisher.messages for topic, publisher in node.publishers if topic == guard_status.TOPIC][0]
    return [json.loads(message.data) for message in messages]


def test_state_topic_is_latched_and_starts_lost_until_localization_is_seen(latched_qos, guarded_factory):
    node = guarded_factory()
    qos = node.publisher_qos[guard_status.TOPIC]
    assert (qos.depth, qos.durability, qos.reliability) == (1, "transient_local", "reliable")
    first = _states(node)
    assert len(first) == 1 and first[0]["state"] == "lost" and first[0]["reason"] == "start"
    assert first[0]["v"] == guard_status.VERSION


def test_every_transition_is_published_once_with_the_reason_on_the_wire(latched_qos, guarded_factory):
    node = guarded_factory()
    wall = {"t": 1797370000.0}
    node._loc_guard.wall = lambda: wall["t"]
    wall["t"] += 2.0
    _feed(node, 2.0, loc_every=1.0)  # открылся
    _feed(node, 3.0, loc_every=1.0)  # открыт — новых сообщений нет
    wall["t"] += 5.0
    _feed(node, 0.7, odom=False)  # /odom молчит
    states = _states(node)
    assert [(s["state"], s["reason"]) for s in states] == [("lost", "start"), ("alive", ""), ("lost", "odom")]
    assert states[1]["since"] == 1797370002.0 and states[2]["since"] == 1797370007.0
    assert all(s["t"] >= s["since"] for s in states)


def test_quiet_map_node_pose_goes_out_as_localization_pose(latched_qos, guarded_factory):
    node = guarded_factory()
    _feed(node, 2.0, loc_every=1.0)
    _feed(node, 10.5)  # /odom идёт, позы узла нет больше 10 с
    assert _states(node)[-1]["reason"] == "localization_pose"


def test_disabled_guard_publishes_no_state(node_params):
    node_params["localization_guard_enabled"] = False
    node_params["nav2_params_file"] = str(NAV2)
    node = FollowPathWatchdogNode()
    assert guard_status.TOPIC not in {topic for topic, _ in node.publishers}
