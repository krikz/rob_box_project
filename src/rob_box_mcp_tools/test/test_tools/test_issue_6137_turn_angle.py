"""#6137: «повернись налево на 50 градусов» - угол поворота у ``move_direction`` и итог «повернулся», а не «приехал».

Стенд HIL 17.12.2026 (образы №46): «Роббокс, повернись налево на пятьдесят градусов» → модель вызвала
``move_direction {"direction": "налево"}`` - угла в параметрах не было, робот повернул на 80,7° (цель ±π/2) и сказал
«Приехал.». Контракт:

  1. ``angle`` для налево/направо: цель - текущий курс ± угол (знак задаёт направление, не знак числа);
  2. без угла - прежние 90°; не число - 90°; пределы [5, 180];
  3. вперёд/назад угол не трогает;
  4. итог: поле ``kind`` (``turn``/``move``), у поворота ``turn_deg`` и сообщение «Повернулся: …».

Модуль грузится через importlib, как в тесте #5160.
"""

import importlib.util
import math
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from rob_box_mcp_tools import map_pose as mp
from rob_box_mcp_tools.core import action_outcome as ao

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"


@pytest.fixture
def nav(monkeypatch):
    for name in (
        "rclpy",
        "rclpy.action",
        "geometry_msgs",
        "geometry_msgs.msg",
        "nav2_msgs",
        "nav2_msgs.action",
        "action_msgs",
        "action_msgs.srv",
        "action_msgs.msg",
    ):
        monkeypatch.setitem(sys.modules, name, MagicMock())
    tools_pkg = types.ModuleType("rob_box_mcp_tools.tools")
    tools_pkg.__path__ = [str(_PKG / "tools")]
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.tools", tools_pkg)
    monkeypatch.delitem(sys.modules, "rob_box_mcp_tools.tools.navigation", raising=False)
    spec = importlib.util.spec_from_file_location(
        "rob_box_mcp_tools.tools.navigation", _PKG / "tools" / "navigation.py"
    )
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, spec.name, module)
    spec.loader.exec_module(module)
    return module


class _Future:
    def __init__(self, result):
        self._result = result

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self._result


class _NavClient:
    """Фейк Nav2: запоминает цели и отвечает успехом."""

    def __init__(self):
        self.goals = []

    def wait_for_server(self, timeout_sec=0.0):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        self.goals.append(goal)
        handle = type("Handle", (), {})()
        handle.accepted = True
        handle.get_result_async = lambda: _Future(type("Result", (), {"status": ao.GOAL_STATUS_SUCCEEDED})())
        return _Future(handle)


class _Node:
    def get_logger(self):
        return type("Logger", (), {"info": lambda *a: None, "warning": lambda *a: None})()

    def get_clock(self):
        return type("Clock", (), {"now": lambda self: type("Stamp", (), {"to_msg": lambda self: 0})()})()


def _tool(nav, yaw=0.0):
    tool = nav.MoveDirectionTool.__new__(nav.MoveDirectionTool)
    tool.node = _Node()
    tool.nav_client = _NavClient()
    tool.controller_halt = lambda *args, **kwargs: None
    tool._pose_source = lambda: mp.MapPose(mp.POSE_STATUS_OK, mp.MAP_FRAME, x=1.0, y=2.0, theta=yaw)
    tool.log_info = lambda *args, **kwargs: None
    tool.log_warning = lambda *args, **kwargs: None
    return tool


def _goal_yaw(goal):
    orientation = goal.pose.pose.orientation
    return 2.0 * math.atan2(orientation.z, orientation.w)


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@pytest.mark.parametrize(
    ("direction", "angle", "expected_deg"),
    [
        ("налево", 50, 50.0),
        ("направо", 50, -50.0),
        ("налево", -30, 30.0),
        ("направо", 180, -180.0),
        ("налево", 45.5, 45.5),
    ],
)
def test_turn_goal_uses_requested_angle(nav, direction, angle, expected_deg):
    tool = _tool(nav, yaw=0.3)
    result = tool.execute(direction, angle=angle)
    assert result.success
    (goal,) = tool.nav_client.goals
    assert _wrap(_goal_yaw(goal) - 0.3) == pytest.approx(_wrap(math.radians(expected_deg)), abs=1e-6)
    x, y = goal.pose.pose.position.x, goal.pose.pose.position.y
    assert (x, y) == pytest.approx((1.0, 2.0)), "поворот на месте: точка цели - там, где робот"


@pytest.mark.parametrize("angle", [None, "много", float("nan")])
def test_turn_without_usable_angle_is_ninety(nav, angle):
    tool = _tool(nav)
    kwargs = {} if angle is None else {"angle": angle}
    tool.execute("налево", **kwargs)
    (goal,) = tool.nav_client.goals
    assert _goal_yaw(goal) == pytest.approx(math.pi / 2, abs=1e-6)


@pytest.mark.parametrize(("value", "expected"), [(1, 5.0), (0, 5.0), (400, 180.0), (-90, 90.0), ("30", 30.0)])
def test_clamp_turn_degrees(nav, value, expected):
    assert nav.clamp_turn_degrees(value) == expected


def test_forward_ignores_angle(nav):
    tool = _tool(nav, yaw=0.0)
    result = tool.execute("вперёд", distance=0.5, angle=45)
    assert result.success
    (goal,) = tool.nav_client.goals
    assert goal.pose.pose.position.x == pytest.approx(1.5)
    assert _goal_yaw(goal) == pytest.approx(0.0, abs=1e-6)
    assert result.data[nav.MOVE_KIND_FIELD] == nav.MOVE_KIND_MOVE
    assert "turn_deg" not in result.data
    assert result.message.startswith("Приехал")


def test_turn_result_is_turned_not_arrived(nav):
    result = _tool(nav).execute("направо", angle=50)
    assert result.success
    assert result.data[nav.MOVE_KIND_FIELD] == nav.MOVE_KIND_TURN
    assert result.data["turn_deg"] == 50.0
    assert result.message == "Повернулся: направо на 50°"


def test_angle_parameter_is_declared(nav):
    tool = nav.MoveDirectionTool.__new__(nav.MoveDirectionTool)
    names = [parameter.name for parameter in tool.parameters]
    assert names == ["direction", "distance", "angle"]
    angle = tool.parameters[2]
    assert angle.required is False and angle.default == nav.DEFAULT_TURN_DEG
