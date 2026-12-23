"""«СТОП» и «ОТМЕНА» мостика останавливают и чужую поездку (robot_halt.py).

Поездку, начатую голосом, ТАРС или поиском, цели консоли не видят. Проверяем обе дороги «стой»: намерение в
``/dialog/intent`` и отмену целей Nav2 — и то, что сбой или отсутствие одной другую не трогает.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import MagicMock

import pytest

# Общий «стой» лежит в соседнем пакете: на dev-машине без colcon кладём его на путь.
_NAV_COMMON_SRC = Path(__file__).resolve().parents[3] / "rob_box_nav_common"
if (_NAV_COMMON_SRC / "rob_box_nav_common" / "__init__.py").is_file() and str(_NAV_COMMON_SRC) not in sys.path:
    sys.path.insert(0, str(_NAV_COMMON_SRC))

from rob_box_nav_common.motion_halt import MOTION_ACTIONS, cancel_service  # noqa: E402

from rob_box_quest.robot_halt import INTENT_TOPIC, RobotHalt, create_robot_halt, halt_robot  # noqa: E402


class _Node:
    """Узел: помнит, что опубликовано и какие сервисы вызваны."""

    def __init__(self) -> None:
        self.published: list[tuple[str, object]] = []
        self.called: list[str] = []
        self.logger = MagicMock()

    def get_logger(self):
        return self.logger

    def create_publisher(self, _msg_type, topic, _qos):
        return SimpleNamespace(publish=lambda message: self.published.append((topic, message)))

    def create_client(self, _srv_type, service):
        def call_async(_request):
            self.called.append(service)
            return MagicMock()

        return SimpleNamespace(service_is_ready=lambda: True, call_async=call_async)


@pytest.fixture()
def ros_types(monkeypatch):
    """Сообщение намерения и сервис отмены: на dev-машине их нет, а в образе они настоящие."""
    messages = ModuleType("rob_box_dialog_msgs.msg")
    messages.Intent = SimpleNamespace
    services = ModuleType("action_msgs.srv")
    services.CancelGoal = SimpleNamespace(Request=SimpleNamespace)
    monkeypatch.setitem(sys.modules, "rob_box_dialog_msgs", ModuleType("rob_box_dialog_msgs"))
    monkeypatch.setitem(sys.modules, "rob_box_dialog_msgs.msg", messages)
    monkeypatch.setitem(sys.modules, "action_msgs", ModuleType("action_msgs"))
    monkeypatch.setitem(sys.modules, "action_msgs.srv", services)


ALL_CANCELS = [cancel_service(action) for action in MOTION_ACTIONS]


def test_stop_goes_to_the_dialog_and_to_every_motion_action(ros_types) -> None:
    node = _Node()

    assert create_robot_halt(node)("СТОП с мостика") is True

    [(topic, intent)] = node.published
    assert topic == INTENT_TOPIC
    assert intent.kind == "stop_motion"
    assert json.loads(intent.args_json)["text"] == "СТОП с мостика"
    assert node.called == ALL_CANCELS


@pytest.mark.parametrize("missing", ["rob_box_dialog_msgs.msg", "action_msgs.srv"])
def test_image_without_one_package_still_stops_by_the_other_road(ros_types, monkeypatch, missing) -> None:
    monkeypatch.setitem(sys.modules, missing, None)
    node = _Node()

    assert create_robot_halt(node)("СТОП с мостика") is True

    intent_sent = missing != "rob_box_dialog_msgs.msg"
    assert len(node.published) == int(intent_sent)
    assert node.called == ([] if intent_sent else ALL_CANCELS)


def test_image_without_both_packages_says_nothing_was_sent(ros_types, monkeypatch) -> None:
    monkeypatch.setitem(sys.modules, "rob_box_dialog_msgs.msg", None)
    monkeypatch.setitem(sys.modules, "action_msgs.srv", None)
    node = _Node()

    assert create_robot_halt(node)("СТОП с мостика") is False
    assert node.published == [] and node.called == []


def test_failure_of_one_road_does_not_block_the_other() -> None:
    cancel_goals = MagicMock()

    assert RobotHalt(send_intent=MagicMock(side_effect=RuntimeError("x")), cancel_goals=cancel_goals)("СТОП") is True
    cancel_goals.assert_called_once_with("СТОП")


def test_failure_of_both_roads_is_reported() -> None:
    broken = MagicMock(side_effect=RuntimeError("x"))

    assert RobotHalt(send_intent=broken, cancel_goals=broken)("СТОП") is False
    assert broken.call_count == 2


def test_bridge_without_the_halt_is_not_an_error() -> None:
    assert halt_robot(object(), "СТОП") is False


def test_bridge_halt_gets_the_reason() -> None:
    bridge = SimpleNamespace(robot_halt=MagicMock(return_value=True))

    assert halt_robot(bridge, "ОТМЕНА с мостика") is True
    bridge.robot_halt.assert_called_once_with("ОТМЕНА с мостика")
