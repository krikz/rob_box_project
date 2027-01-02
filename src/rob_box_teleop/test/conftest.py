"""
conftest.py — Mock ROS2/rclpy dependencies for rob_box_teleop unit tests.

Loaded before any module that imports rclpy (mirrors the rob_box_voice
pattern). FakeNode keeps a parameter registry and records published
messages so tests can assert on topics without a ROS2 runtime.

Speech goes through rob_box_core.speech_client, which builds a real
``SpeechRequest``: the real rosidl package when it is built (CI), otherwise a
stub assembled from the repository's ``.msg`` files (Windows, no ROS).
"""

import sys
import types
from unittest.mock import MagicMock

import pytest

from rob_box_core.msg_stub import install_dialog_msgs_stub

DIALOG_MSGS = install_dialog_msgs_stub()
#: ``builtin_interfaces/Time`` of whichever message build is at hand (the real
#: one validates the type of ``SpeechRequest.stamp`` on assignment).
_TIME = type(DIALOG_MSGS.SpeechRequest().stamp)


# Per-test parameter overrides; a test sets them before instantiating the node.
PARAM_OVERRIDES = {}


@pytest.fixture
def node_params():
    """Reset PARAM_OVERRIDES and force non-SBUS node construction."""
    PARAM_OVERRIDES.clear()
    PARAM_OVERRIDES["use_sbus"] = False
    yield PARAM_OVERRIDES
    PARAM_OVERRIDES.clear()


class FakePublisher:
    """Records every published message for assertions."""

    def __init__(self, topic):
        self.topic = topic
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class FakeClock:
    """rclpy Clock stub: ``now().to_msg()`` is a real ``builtin_interfaces/Time``."""

    def now(self):
        return self

    def to_msg(self):
        return _TIME(sec=7, nanosec=5)


class FakeNode:
    """Minimal rclpy.node.Node stub with a parameter registry."""

    def __init__(self, name, **kwargs):
        self._name = name
        self._params = {}
        self._logger = MagicMock()
        self.publishers = []

    def get_logger(self):
        return self._logger

    def declare_parameter(self, name, default=None):
        self._params[name] = PARAM_OVERRIDES.get(name, default)
        return MagicMock()

    def get_parameter(self, name):
        return types.SimpleNamespace(value=self._params.get(name))

    def create_publisher(self, msg_type, topic, depth):
        pub = FakePublisher(topic)
        self.publishers.append((topic, pub))
        # QoS издателя: тесты защёлкнутых тем (#5379) проверяют, как издатель создан.
        self.__dict__.setdefault("publisher_qos", {})[topic] = depth
        return pub

    def create_subscription(self, msg_type, topic, callback, *args, **kwargs):
        self.__dict__.setdefault("subscriptions", []).append((topic, callback))
        # QoS и группа обратных вызовов: тесты ворот (#5301) проверяют, как подписка создана.
        self.__dict__.setdefault("subscription_options", {})[topic] = (args, kwargs)
        return MagicMock()

    def destroy_subscription(self, subscription):
        self.__dict__.setdefault("destroyed_subscriptions", []).append(subscription)
        return True

    def create_timer(self, period, callback):
        self.__dict__.setdefault("timers", []).append((period, callback))
        return MagicMock()

    def create_service(self, *args, **kwargs):
        return MagicMock()

    def create_client(self, *args, **kwargs):
        return MagicMock()

    def get_subscriptions_info_by_topic(self, topic):
        # Граф: кто подписан на тему. Тест кладёт имена узлов в node.graph_subscribers[topic] (#5455).
        names = self.__dict__.get("graph_subscribers", {}).get(topic, [])
        return [types.SimpleNamespace(node_name=name) for name in names]

    def get_name(self):
        return self._name

    def get_clock(self):
        return FakeClock()


class FakeTwist:
    """geometry_msgs/Twist with real numeric attributes."""

    def __init__(self):
        self.linear = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)


class FakeBool:
    """std_msgs/Bool with a real data attribute."""

    def __init__(self):
        self.data = False


class FakeString:
    """std_msgs/String with a real data attribute: each message is its own object."""

    def __init__(self):
        self.data = ""


def _install_ros_mocks():
    mock_rclpy = MagicMock()
    mock_rclpy_node = MagicMock()
    mock_rclpy_node.Node = FakeNode
    mock_rclpy.qos = MagicMock()

    mock_sensor_msgs = MagicMock()
    mock_sensor_msgs_msg = MagicMock()
    mock_sensor_msgs_msg.Joy = MagicMock

    mock_geometry_msgs = MagicMock()
    mock_geometry_msgs_msg = MagicMock()
    mock_geometry_msgs_msg.Twist = FakeTwist

    mock_std_msgs = MagicMock()
    mock_std_msgs_msg = MagicMock()
    mock_std_msgs_msg.Bool = FakeBool
    mock_std_msgs_msg.String = FakeString

    # Tf2Lookup(buffer) в yaw_at_goal_node импортирует rclpy.time / rclpy.duration.
    # Без модулей в sys.modules конструктор падает в юнит-тесте, и #4788 подсунул
    # lambda s: s — на роботе lookup_transform(float) даёт TypeError каждый тик.
    time_mod = types.ModuleType("rclpy.time")

    class Time:
        def __init__(self, *, nanoseconds=0):
            self.nanoseconds = nanoseconds

    time_mod.Time = Time
    duration_mod = types.ModuleType("rclpy.duration")

    class Duration:
        def __init__(self, *, nanoseconds=0):
            self.nanoseconds = nanoseconds

    duration_mod.Duration = Duration
    # База групп обратных вызовов: от неё наследуют ворота rob_box_nav_common.message_gate (#5301).
    callback_groups_mod = types.ModuleType("rclpy.callback_groups")

    class CallbackGroup:
        def __init__(self):
            self.entities = set()

    callback_groups_mod.CallbackGroup = CallbackGroup
    tf2_mod = MagicMock()

    class _Tf2LookupExc(Exception):
        pass

    class _Tf2ConnectivityExc(Exception):
        pass

    class _Tf2ExtrapolationExc(Exception):
        pass

    tf2_mod.LookupException = _Tf2LookupExc
    tf2_mod.ConnectivityException = _Tf2ConnectivityExc
    tf2_mod.ExtrapolationException = _Tf2ExtrapolationExc
    # Заданы явно: monkeypatch из pytest 9 удаляет атрибут, которого до него не было, и у MagicMock это навсегда.
    tf2_mod.Buffer = MagicMock()
    tf2_mod.TransformListener = MagicMock()

    mocks = {
        "rclpy": mock_rclpy,
        "rclpy.node": mock_rclpy_node,
        "rclpy.qos": mock_rclpy.qos,
        "rclpy.time": time_mod,
        "rclpy.duration": duration_mod,
        "rclpy.callback_groups": callback_groups_mod,
        "sensor_msgs": mock_sensor_msgs,
        "sensor_msgs.msg": mock_sensor_msgs_msg,
        "geometry_msgs": mock_geometry_msgs,
        "geometry_msgs.msg": mock_geometry_msgs_msg,
        "std_msgs": mock_std_msgs,
        "std_msgs.msg": mock_std_msgs_msg,
        # proximity_guard_node (#4365): одометрия и TF — только типы, сообщения в тестах — SimpleNamespace
        "nav_msgs": MagicMock(),
        "nav_msgs.msg": MagicMock(),
        "tf2_ros": tf2_mod,
        # proximity_guard_node (#6715): своя подписка на /tf_static — только тип сообщения
        "tf2_msgs": MagicMock(),
        "tf2_msgs.msg": MagicMock(),
        # docking_zone (#6302): тип отклика сервера стыковки
        "nav2_msgs": MagicMock(),
        "nav2_msgs.action": MagicMock(),
        # followpath_watchdog_node: статусы action. Числа статусов код не берёт из этого модуля.
        "action_msgs": MagicMock(),
        "action_msgs.msg": MagicMock(),
        "action_msgs.srv": MagicMock(),
    }
    for name, mock in mocks.items():
        sys.modules.setdefault(name, mock)


_install_ros_mocks()
