"""Нулевая скорость остановки идёт туда же, куда пишет Nav2 (#5455).

Со сглаживателем Nav2 в цепочке в ``/cmd_vel`` двадцать раз в секунду пишет он сам. Ноль, опубликованный рядом,
живёт до его следующего сообщения: колёса получают «стоп — снова вперёд». Поэтому остановка (сторож сирот
FollowPath и тулы навигации) кладёт ноль на вход сглаживателя, а без него — прямо в mux, как раньше.
"""

import types

import pytest

from rob_box_core import follow_path_halt as fph


class _Publisher:
    def __init__(self, topic):
        self.topic = topic
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class _Node:
    """Узел с графом: кто подписан на тему — задаёт тест."""

    def __init__(self, subscribers=None, graph_error=None):
        self.publishers = {}
        self.subscribers = subscribers or {}
        self.graph_error = graph_error
        self.graph_calls = []

    def create_publisher(self, message_type, topic, depth):
        assert depth == 10
        self.publishers[topic] = _Publisher(topic)
        return self.publishers[topic]

    def get_subscriptions_info_by_topic(self, topic):
        self.graph_calls.append(topic)
        if self.graph_error is not None:
            raise self.graph_error
        return [types.SimpleNamespace(node_name=name) for name in self.subscribers.get(topic, [])]


class _Twist:
    def __init__(self):
        self.linear = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)


def _sent(node):
    return {topic: len(publisher.messages) for topic, publisher in node.publishers.items()}


def test_both_publishers_exist_before_the_first_halt():
    """Издатель, созданный в момент остановки, первое сообщение теряет: подписчик его ещё не видит."""
    node = _Node()
    fph.HaltTwist(node, _Twist)
    assert set(node.publishers) == {fph.NAV_CMD_VEL_TOPIC, fph.NAV_RAW_CMD_VEL_TOPIC}
    assert node.graph_calls == []


def test_without_the_smoother_the_zero_goes_straight_into_the_mux():
    node = _Node()
    assert fph.HaltTwist(node, _Twist).publish() == "/cmd_vel"
    assert _sent(node) == {"/cmd_vel": fph.ZERO_TWIST_REPEATS, "/cmd_vel_nav": 0}


def test_with_the_smoother_in_the_chain_the_zero_goes_to_its_input_only():
    node = _Node({"/cmd_vel_nav": ["velocity_smoother"]})
    assert fph.HaltTwist(node, _Twist).publish() == "/cmd_vel_nav"
    assert _sent(node) == {"/cmd_vel": 0, "/cmd_vel_nav": fph.ZERO_TWIST_REPEATS}
    zero = node.publishers["/cmd_vel_nav"].messages[0]
    assert (zero.linear.x, zero.angular.z) == (0.0, 0.0)


def test_a_recorder_on_the_raw_topic_is_not_the_smoother():
    """Стенд пишет /cmd_vel_nav в bag и в метрики: ноль не должен уйти в тему, которую колёса не слушают."""
    node = _Node({"/cmd_vel_nav": ["rosbag2_recorder", "nav_bench"]})
    assert fph.HaltTwist(node, _Twist).publish() == "/cmd_vel"
    assert _sent(node) == {"/cmd_vel": fph.ZERO_TWIST_REPEATS, "/cmd_vel_nav": 0}


def test_the_chain_is_asked_about_at_every_halt():
    """Nav2 перезапускают, не трогая сторожа: ответ графа нельзя запомнить на всю жизнь узла."""
    node = _Node()
    halt = fph.HaltTwist(node, _Twist)
    assert halt.publish() == "/cmd_vel"
    node.subscribers["/cmd_vel_nav"] = ["velocity_smoother"]
    assert halt.publish() == "/cmd_vel_nav"
    node.subscribers["/cmd_vel_nav"] = []
    assert halt.publish() == "/cmd_vel"
    assert node.graph_calls == ["/cmd_vel_nav"] * 3


@pytest.mark.parametrize("error", [RuntimeError("граф недоступен"), AttributeError("нет такого метода")])
def test_a_failed_graph_query_does_not_cost_the_stop(error):
    node = _Node({"/cmd_vel_nav": ["velocity_smoother"]}, graph_error=error)
    assert fph.HaltTwist(node, _Twist).publish() == "/cmd_vel"
    assert _sent(node) == {"/cmd_vel": fph.ZERO_TWIST_REPEATS, "/cmd_vel_nav": 0}


def test_names_match_the_nav2_start_script():
    """Имена темы и узла — те, что ставит start_nav2_direct.sh: разошлись — ноль уйдёт мимо сглаживателя."""
    from pathlib import Path

    script_path = Path(__file__).resolve().parents[3] / "docker/main/scripts/nav2/start_nav2_direct.sh"
    if not script_path.exists():
        # Скрипт запуска Nav2 живёт в rob_box_project. В CI ядра он есть после scripts/ci/robot_overlay.sh,
        # в чистом чекауте ядра сверять не с чем.
        pytest.skip("нет чекаута робота: сверка имён с start_nav2_direct.sh идёт после robot_overlay.sh")
    script = script_path.read_text(encoding="utf-8")
    raw = fph.NAV_RAW_CMD_VEL_TOPIC.lstrip("/")
    direct = fph.NAV_CMD_VEL_TOPIC.lstrip("/")
    assert f"SMOOTHER_REMAP=(-r cmd_vel:={raw} -r cmd_vel_smoothed:={direct})" in script
    assert f"-r __node:={fph.VELOCITY_SMOOTHER_NODE}" in script
