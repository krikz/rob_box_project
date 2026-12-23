"""command_node исполняет намерение, решённое диалогом (``/dialog/intent``), а реплик сам не читает (ADR-0150 PR-5).

Перенесено из ``test/test_command_node.py``: тот файл CI не собирал (``collect_ignore_glob`` в ``test/conftest.py``), и
22 из 32 проверок сгнили - узел давно не слушает ``/voice/stt/utterance`` (``stt_callback``) и не классифицирует текст
сам (``classify_intent``, ``patterns``): фразы разбирает ``CommandParser`` ядра, их проверяет
``test/unit/core/test_command_parser.py``. Здесь - то, что осталось у узла: подписка и топики, разбор ``Intent``,
раздача по обработчикам, направления, публикации. Без rclpy: ROS - заглушки, как в ``test_issue_3835_stop_is_silent``.
"""
from __future__ import annotations

import importlib
import math
import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import MagicMock

import pytest

from rob_box_dialog_host.command_parser import Command, IntentType
from rob_box_nav_common.motion_halt import MOTION_ACTIONS, cancel_service

_STUBBED = ("rclpy", "rclpy.action", "action_msgs", "action_msgs.srv", "geometry_msgs", "geometry_msgs.msg",
            "nav2_msgs", "nav2_msgs.action")


class _FakeNode:
    """База узла вместо ``rclpy.node.Node``: имя, параметры по умолчанию, подписки, издатели, клиенты - в журнал."""

    def __init__(self, name):
        self.node_name = name
        self.subscribed = []
        self.published = {}
        self.services = {}

    def declare_parameter(self, name, value):
        setattr(self, f"_param_{name}", value)

    def get_parameter(self, name):
        return SimpleNamespace(value=getattr(self, f"_param_{name}"))

    def create_subscription(self, msg_type, topic, callback, qos):
        self.subscribed.append((topic, callback))
        return MagicMock(name=f"sub:{topic}")

    def create_publisher(self, msg_type, topic, qos):
        publisher = MagicMock(name=f"pub:{topic}")
        self.published[topic] = publisher
        return publisher

    def create_client(self, srv_type, service):
        client = MagicMock(name=f"client:{service}")
        self.services[service] = client
        return client

    def get_logger(self):
        return MagicMock()


class _String:
    def __init__(self):
        self.data = ""


@pytest.fixture
def node(monkeypatch):
    """``CommandNode`` через настоящий ``__init__`` поверх заглушек ROS; модуль выгружается после теста."""
    for name in _STUBBED:
        monkeypatch.setitem(sys.modules, name, MagicMock(name=name))
    node_module = ModuleType("rclpy.node")
    node_module.Node = _FakeNode
    monkeypatch.setitem(sys.modules, "rclpy.node", node_module)
    std_msgs = ModuleType("std_msgs")
    std_msgs_msg = ModuleType("std_msgs.msg")
    std_msgs_msg.String = _String
    monkeypatch.setitem(sys.modules, "std_msgs", std_msgs)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", std_msgs_msg)
    monkeypatch.delitem(sys.modules, "rob_box_voice.command_node", raising=False)
    module = importlib.import_module("rob_box_voice.command_node")
    yield module.CommandNode()
    sys.modules.pop("rob_box_voice.command_node", None)
    package = sys.modules.get("rob_box_voice")
    if package is not None and hasattr(package, "command_node"):
        delattr(package, "command_node")


def _feedback(node) -> str:
    return node.feedback_pub.publish.call_args.args[0].data


def test_listens_only_to_dialog_intent(node):
    assert node.node_name == "command_node"
    assert node.subscribed == [("/dialog/intent", node.intent_callback)]
    # #3911: состояние диалога не читает; реплики - тоже: адресацию и Tier-1 решает dialog_node
    assert not hasattr(node, "dialogue_state_sub")
    assert not hasattr(node, "stt_sub")


def test_publishes_intent_feedback_and_voice_cmd_vel(node):
    assert set(node.published) == {"/voice/command/intent", "/voice/command/feedback", "/cmd_vel_voice"}
    assert node.intent_pub is node.published["/voice/command/intent"]
    assert node.feedback_pub is node.published["/voice/command/feedback"]


def test_admitted_intent_is_published_and_executed(node):
    node.execute_command = MagicMock()
    msg = SimpleNamespace(
        kind="move",
        epoch=2,
        turn_id="u7",
        args_json='{"entities": {"direction": "вперёд"}, "text": "робот, вперёд"}',
    )

    node.intent_callback(msg)

    command = node.execute_command.call_args.args[0]
    assert (command.intent, command.entities) == (IntentType.NAVIGATE, {"direction": "вперёд"})
    assert node.intent_pub.publish.call_args.args[0].data == "navigate:1.00"


def test_unknown_intent_kind_is_neither_published_nor_executed(node):
    node.execute_command = MagicMock()

    node.intent_callback(SimpleNamespace(kind="dance", epoch=0, turn_id="", args_json="{}"))

    node.execute_command.assert_not_called()
    node.intent_pub.publish.assert_not_called()


@pytest.mark.parametrize("navigation", [True, False])
def test_stop_from_dialog_cancels_every_motion_action(node, navigation):
    """#7002: «стой» снимал только ``navigate_to_pose``, а поворот на месте и короткий шаг доезжали до конца."""
    node.enable_navigation = navigation
    clients = {action: node.services[cancel_service(action)] for action in MOTION_ACTIONS}

    node.intent_callback(
        SimpleNamespace(kind="stop_motion", epoch=1, turn_id="u8", args_json='{"entities": {}, "text": "стой"}')
    )

    assert [action for action, client in clients.items() if client.call_async.call_count == 1] == list(MOTION_ACTIONS)
    assert {"spin", "drive_on_heading", "backup"} <= set(clients)


_HANDLERS = {
    IntentType.NAVIGATE: "handle_navigate",
    IntentType.STOP: "handle_stop",
    IntentType.STATUS: "handle_status",
    IntentType.MAP: "handle_map",
    IntentType.VISION: "handle_vision",
    IntentType.FOLLOW: "handle_follow",
}


@pytest.mark.parametrize("intent", list(IntentType), ids=lambda intent: intent.value)
def test_execute_command_calls_exactly_its_handler(node, intent):
    for handler in _HANDLERS.values():
        setattr(node, handler, MagicMock(name=handler))
    command = Command(intent=intent, text="", entities={}, confidence=1.0)

    node.execute_command(command)

    for handled_intent, handler in _HANDLERS.items():
        if handled_intent is intent:
            getattr(node, handler).assert_called_once_with(command)
        else:
            getattr(node, handler).assert_not_called()  # UNKNOWN не исполняется вовсе


@pytest.mark.parametrize(
    ("direction", "goal", "feedback"),
    [
        ("вперёд", (1.0, 0.0, 0.0), "Двигаюсь вперёд"),
        ("вперед", (1.0, 0.0, 0.0), "Двигаюсь вперёд"),
        ("назад", (-1.0, 0.0, 0.0), "Двигаюсь назад"),
        ("налево", (0.0, 0.0, math.pi / 2), "Поворачиваю налево"),
        ("влево", (0.0, 0.0, math.pi / 2), "Поворачиваю влево"),
        ("направо", (0.0, 0.0, -math.pi / 2), "Поворачиваю направо"),
        ("вправо", (0.0, 0.0, -math.pi / 2), "Поворачиваю вправо"),
    ],
)
def test_direction_becomes_relative_nav2_goal(node, direction, goal, feedback):
    node.send_relative_nav2_goal = MagicMock()

    node.handle_direction(direction)

    node.send_relative_nav2_goal.assert_called_once()
    assert node.send_relative_nav2_goal.call_args.args == pytest.approx(goal)
    assert _feedback(node) == feedback


def test_unknown_direction_says_so_and_does_not_move(node):
    node.send_relative_nav2_goal = MagicMock()

    node.handle_direction("куда-то")

    node.send_relative_nav2_goal.assert_not_called()
    assert _feedback(node) == "Не понимаю куда куда-то"


def test_navigate_with_direction_goes_to_handle_direction(node):
    node.handle_direction = MagicMock()

    node.handle_navigate(Command(IntentType.NAVIGATE, "налево", {"direction": "налево"}, 1.0))

    node.handle_direction.assert_called_once_with("налево")


def test_navigate_with_navigation_disabled_says_unavailable(node):
    node.enable_navigation = False
    node.handle_direction = MagicMock()

    node.handle_navigate(Command(IntentType.NAVIGATE, "вперёд", {"direction": "вперёд"}, 1.0))

    node.handle_direction.assert_not_called()
    assert _feedback(node) == "Навигация недоступна"


def test_publish_intent_is_value_and_confidence(node):
    node.publish_intent(Command(IntentType.STOP, "стоп", {}, 0.9))

    assert node.intent_pub.publish.call_args.args[0].data == "stop:0.90"


def test_publish_feedback_is_plain_text(node):
    node.publish_feedback("Тестовый feedback")

    assert _feedback(node) == "Тестовый feedback"
