"""#6137: поворот на месте и короткий шаг ``move_direction`` - действиями ``behavior_server`` Nav2.

Стенд HIL 17.12.2026 (образы №48): «повернись налево на 50 градусов» - +41,5° по истине Gazebo, «направо» - −80,7°,
«вперёд на полметра» - 0,27 м: цель ``NavigateToPose`` закрывалась на входе в допуски ``general_goal_checker``
(0,22 рад, 0,25 м). Контракт:

  1. налево/направо - ``spin`` с ``target_yaw`` = ±угол (налево плюс), срок - угол на нижней скорости и запас;
  2. вперёд/назад до 1,5 м - ``drive_on_heading``/``backup`` (путь и скорость положительные); длиннее - ``NavigateToPose``;
  3. идущая поездка перед действием снимается (и гасится контроллер); занятый руль - отказ до действия;
  4. исход - как у поездки: вид Nav2 в ``outcome``, ``kind`` (turn/move), ``turn_deg``, ``via`` - имя действия;
  5. «стой» снимает и действия behavior_server: при снятом действии - «Останавливаюсь», а не «и так стою».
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
        "rclpy", "rclpy.action", "geometry_msgs", "geometry_msgs.msg", "nav2_msgs", "nav2_msgs.action",
        "action_msgs", "action_msgs.srv", "action_msgs.msg",
    ):
        monkeypatch.setitem(sys.modules, name, MagicMock())
    tools_pkg = types.ModuleType("rob_box_mcp_tools.tools")
    tools_pkg.__path__ = [str(_PKG / "tools")]
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.tools", tools_pkg)
    modules = {}
    for short in ("nav_behaviors", "navigation"):
        full = f"rob_box_mcp_tools.tools.{short}"
        monkeypatch.delitem(sys.modules, full, raising=False)
        spec = importlib.util.spec_from_file_location(full, _PKG / "tools" / f"{short}.py")
        module = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(sys.modules, full, module)
        spec.loader.exec_module(module)
        modules[short] = module
    return types.SimpleNamespace(**modules)


class _Future:
    def __init__(self, result, done=True):
        self._result, self._done = result, done

    def add_done_callback(self, callback):
        if self._done:
            callback(self)

    def result(self):
        return self._result


class _Goal:
    """Цель действия: поля как у сообщений nav2_msgs (target, speed, target_yaw, time_allowance)."""

    def __init__(self):
        self.target = types.SimpleNamespace(x=None, y=None, z=None)
        self.time_allowance = types.SimpleNamespace(sec=None, nanosec=None)
        self.speed = None
        self.target_yaw = None


class _ActionClient:
    """Фейк клиента действия: запоминает цель, отвечает статусом; ``destroy`` - отметка."""

    def __init__(self, kind, name, status=ao.GOAL_STATUS_SUCCEEDED, server=True, accepted=True, answered=True):
        self.kind, self.name = kind, name
        self.status, self.server, self.accepted, self.answered = status, server, accepted, answered
        self.goals, self.destroyed, self.cancelled = [], False, False

    def wait_for_server(self, timeout_sec=0.0):
        return self.server

    def send_goal_async(self, goal, feedback_callback=None):
        self.goals.append(goal)
        handle = types.SimpleNamespace(
            accepted=self.accepted,
            get_result_async=lambda: _Future(types.SimpleNamespace(status=self.status), done=self.answered),
            cancel_goal_async=lambda: setattr(self, "cancelled", True),
        )
        return _Future(handle)

    def destroy(self):
        self.destroyed = True


def _runner(nav, monkeypatch, **client_kwargs):
    """``BehaviorRunner`` с фейковыми клиентами; цели - объекты :class:`_Goal`."""
    made = []
    for action in ("Spin", "DriveOnHeading", "BackUp"):
        setattr(sys.modules["nav2_msgs.action"], action, types.SimpleNamespace(Goal=_Goal, __name__=action))

    def make(kind, name):
        client = _ActionClient(kind, name, **client_kwargs)
        made.append(client)
        return client

    runner = nav.nav_behaviors.BehaviorRunner(MagicMock(), make_client=make)
    runner.made = made
    return runner


# ---------------------------------------------------------------- BehaviorRunner


@pytest.mark.unit
def test_spin_goal_is_the_relative_yaw_with_an_allowance(nav, monkeypatch):
    runner = _runner(nav, monkeypatch)
    res = runner.spin(math.radians(50.0))
    assert res.success is True and res.data["behavior"] == "spin" and res.data["outcome"] == ao.NAV_SUCCEEDED
    (client,) = runner.made
    assert client.name == "spin" and not client.destroyed
    goal = client.goals[0]
    assert goal.target_yaw == pytest.approx(math.radians(50.0))
    expected = math.radians(50.0) / nav.nav_behaviors.SPIN_MIN_VEL_RAD_S + nav.nav_behaviors.BEHAVIOR_SLACK_S
    assert goal.time_allowance.sec == int(expected)


@pytest.mark.unit
@pytest.mark.parametrize("backward, name", [(False, "drive_on_heading"), (True, "backup")])
def test_straight_step_is_a_positive_distance_and_speed(nav, monkeypatch, backward, name):
    runner = _runner(nav, monkeypatch)
    res = runner.straight(0.5, backward=backward)
    assert res.success is True and res.data["behavior"] == name
    goal = runner.made[0].goals[0]
    assert (goal.target.x, goal.target.y, goal.target.z) == (0.5, 0.0, 0.0)
    assert goal.speed == nav.nav_behaviors.STRAIGHT_SPEED_MPS > 0


@pytest.mark.unit
@pytest.mark.parametrize("kwargs, kind", [
    ({"server": False}, ao.NAV_SERVER_UNAVAILABLE),
    ({"accepted": False}, ao.NAV_REJECTED),
    ({"status": ao.GOAL_STATUS_ABORTED}, ao.NAV_ABORTED),
    ({"status": ao.GOAL_STATUS_CANCELED}, ao.NAV_CANCELED),
])
def test_failures_are_nav2_outcomes(nav, monkeypatch, kwargs, kind):
    runner = _runner(nav, monkeypatch, **kwargs)
    res = runner.spin(1.0)
    assert res.success is False and res.data["outcome"] == kind and res.data["behavior"] == "spin"
    assert not runner.made[0].destroyed


def _clock(monkeypatch, nav, elapsed_s):
    """Часы ``nav_behaviors``: между отправкой цели и итогом проходит ``elapsed_s``."""
    ticks = iter([100.0, 100.0 + elapsed_s])
    monkeypatch.setattr(nav.nav_behaviors.time, "monotonic", lambda: next(ticks, 100.0 + elapsed_s))


@pytest.mark.unit
@pytest.mark.parametrize("call, message", [
    (lambda runner: runner.spin(-1.3), "Не развернулся: тесно, в развороте препятствие"),
    (lambda runner: runner.straight(0.5), "Не проехал: впереди препятствие"),
    (lambda runner: runner.straight(0.5, backward=True), "Не отъехал: сзади препятствие"),
])
def test_aborted_long_before_the_allowance_is_an_obstacle(nav, monkeypatch, call, message):
    """Стенд 19.12.2026 09:10Z: «Collision Ahead - Exiting Spin» через 1,0 с при сроке 16,5 с, а исход говорил «Nav2
    прервал навигацию». Вид исхода остаётся ``aborted`` (по нему фраза ядра), добавлены ``blocked`` и внятная фраза."""
    runner = _runner(nav, monkeypatch, status=ao.GOAL_STATUS_ABORTED)
    _clock(monkeypatch, nav, 1.0)
    res = call(runner)
    assert res.success is False and res.data["outcome"] == ao.NAV_ABORTED and res.data["reason"] == ao.NAV_ABORTED
    assert res.data["blocked"] is True and res.message == message


@pytest.mark.unit
def test_aborted_at_the_allowance_is_not_called_an_obstacle(nav, monkeypatch):
    runner = _runner(nav, monkeypatch, status=ao.GOAL_STATUS_ABORTED)
    _clock(monkeypatch, nav, nav.nav_behaviors.spin_allowance_s(1.0))
    res = runner.spin(1.0)
    assert res.success is False and res.data["outcome"] == ao.NAV_ABORTED and "blocked" not in res.data


@pytest.mark.unit
def test_clients_are_kept_one_per_action_and_never_destroyed(nav, monkeypatch):
    """Стенд HIL 19.12.2026: клиент, снятый из потока тула, ронял исполнитель mcp_server. Клиент - один на действие на
    всю жизнь узла: второй поворот берёт тот же, шаг назад - свой."""
    runner = _runner(nav, monkeypatch)
    runner.spin(0.5)
    runner.spin(-0.5)
    runner.straight(0.3, backward=True)
    assert [client.name for client in runner.made] == ["spin", "backup"]
    assert len(runner.made[0].goals) == 2
    assert not any(client.destroyed for client in runner.made)


@pytest.mark.unit
def test_lost_answer_cancels_the_goal(nav, monkeypatch):
    monkeypatch.setattr(nav.nav_behaviors, "RESULT_GRACE_S", 0.0)
    monkeypatch.setattr(nav.nav_behaviors, "BEHAVIOR_SLACK_S", 0.05)
    runner = _runner(nav, monkeypatch, answered=False)
    res = runner.straight(0.0)
    assert res.success is False and res.data["outcome"] == ao.NAV_TIMEOUT
    assert runner.made[0].cancelled


@pytest.mark.unit
def test_turn_yaw_sign_is_the_side(nav):
    assert nav.nav_behaviors.turn_yaw(1.0, 90.0) == pytest.approx(math.pi / 2)
    assert nav.nav_behaviors.turn_yaw(-1.0, -45.0) == pytest.approx(-math.pi / 4)


# ---------------------------------------------------------------- MoveDirectionTool


class _Behaviors:
    """Фейк исполнителя действий: что просили и чем ответить."""

    def __init__(self, success=True, outcome=ao.NAV_SUCCEEDED):
        self.calls = []
        self.success, self.outcome = success, outcome

    def _result(self, name):
        from rob_box_mcp_tools.base import MCPToolResult

        return MCPToolResult(success=self.success, data={"outcome": self.outcome, "behavior": name})

    def spin(self, yaw):
        self.calls.append(("spin", yaw))
        return self._result("spin")

    def straight(self, distance, backward=False):
        self.calls.append(("backup" if backward else "drive_on_heading", distance))
        return self._result("backup" if backward else "drive_on_heading")


class _CancelClient:
    """Фейк сервиса отмены целей: ответ по очереди."""

    def __init__(self, goals_canceling=()):
        self.goals_canceling = list(goals_canceling)
        self.calls = 0

    def wait_for_service(self, timeout_sec=0.0):
        return True

    def call_async(self, request):
        self.calls += 1
        return _Future(types.SimpleNamespace(return_code=ao.CANCEL_ERROR_NONE, goals_canceling=self.goals_canceling))


class _Halt:
    def __init__(self):
        self.calls = []

    def __call__(self, reason, rounds=2):
        self.calls.append(reason)
        return ao.CANCEL_NO_ACTIVE_GOAL


class _NavClient:
    def __init__(self):
        self.goals = []

    def wait_for_server(self, timeout_sec=0.0):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        self.goals.append(goal)
        handle = types.SimpleNamespace(
            accepted=True,
            get_result_async=lambda: _Future(types.SimpleNamespace(status=ao.GOAL_STATUS_SUCCEEDED)),
            cancel_goal_async=lambda: None,
        )
        return _Future(handle)


def _move_tool(nav, behaviors=None, cancel=None, locks=None):
    tool = nav.navigation.MoveDirectionTool.__new__(nav.navigation.MoveDirectionTool)
    tool.node = MagicMock()
    tool.nav_client = _NavClient()
    tool.controller_halt = _Halt()
    tool.twist_locks = locks or types.SimpleNamespace(block=lambda: None)
    tool.goal_watch = None
    tool.localization_watch = None
    tool._pose_source = lambda: mp.MapPose(mp.POSE_STATUS_OK, "map", x=0.0, y=0.0, theta=0.0)
    tool.behaviors = behaviors or _Behaviors()
    tool.nav_cancel_client = cancel or _CancelClient()
    return tool


@pytest.mark.unit
@pytest.mark.parametrize("direction, angle, yaw", [
    ("налево", 50, math.radians(50.0)),
    ("направо", None, -math.pi / 2),
    ("налево", 180, math.pi),
])
def test_turns_are_spins(nav, direction, angle, yaw):
    tool = _move_tool(nav)
    res = tool.execute(direction, 1.0, angle) if angle is not None else tool.execute(direction)
    assert res.success is True and tool.behaviors.calls == [("spin", pytest.approx(yaw))]
    assert res.data["kind"] == "turn" and res.data["via"] == "spin" and res.data["turn_deg"] == abs(math.degrees(yaw))
    assert res.message.startswith("Повернулся: ") and tool.nav_client.goals == []


@pytest.mark.unit
@pytest.mark.parametrize("direction, distance, action", [
    ("вперёд", 0.5, "drive_on_heading"),
    ("назад", 1.0, "backup"),
    ("вперёд", 1.5, "drive_on_heading"),
])
def test_short_steps_are_straight_behaviors(nav, direction, distance, action):
    tool = _move_tool(nav)
    res = tool.execute(direction, distance)
    assert res.success is True and tool.behaviors.calls == [(action, distance)]
    assert res.data["kind"] == "move" and res.data["via"] == action and res.message == f"Приехал: {direction} {distance}м"
    assert tool.nav_client.goals == []


@pytest.mark.unit
def test_long_step_stays_a_navigation_goal(nav):
    tool = _move_tool(nav)
    res = tool.execute("вперёд", 3.0)
    assert res.success is True and tool.behaviors.calls == [] and len(tool.nav_client.goals) == 1
    assert res.data["kind"] == "move" and "via" not in res.data


@pytest.mark.unit
def test_running_trip_is_cancelled_before_the_spin(nav):
    cancel = _CancelClient(goals_canceling=[object()])
    tool = _move_tool(nav, cancel=cancel)
    assert tool.execute("налево", 1.0, 30).success
    assert cancel.calls == 1 and tool.controller_halt.calls == ["move_direction"]


@pytest.mark.unit
def test_idle_navigation_is_left_alone(nav):
    tool = _move_tool(nav)
    assert tool.execute("направо", 1.0, 45).success
    assert tool.nav_cancel_client.calls == 1 and tool.controller_halt.calls == []


@pytest.mark.unit
def test_held_wheel_refuses_before_the_behavior(nav):
    tool = _move_tool(nav, locks=types.SimpleNamespace(block=lambda: ao.NAV_LOCK_HELD))
    res = tool.execute("налево")
    assert res.success is False and res.data["outcome"] == ao.NAV_LOCK_HELD
    assert tool.behaviors.calls == [] and tool.nav_cancel_client.calls == 0


@pytest.mark.unit
def test_failed_spin_keeps_the_outcome_and_kind(nav):
    tool = _move_tool(nav, behaviors=_Behaviors(success=False, outcome=ao.NAV_ABORTED))
    res = tool.execute("налево", 1.0, 90)
    assert res.success is False and res.data["outcome"] == ao.NAV_ABORTED and res.data["kind"] == "turn"
    assert not (res.message or "").startswith("Повернулся")


@pytest.mark.unit
def test_constructor_wires_the_behaviors(nav):
    node = MagicMock()
    tool = nav.navigation.MoveDirectionTool(node)
    assert isinstance(tool.behaviors, nav.nav_behaviors.BehaviorRunner)
    stop = nav.navigation.StopNavigationTool(node)
    assert isinstance(stop.behavior_halt, nav.nav_behaviors.BehaviorHalt)


# ---------------------------------------------------------------- «стой»


@pytest.mark.unit
@pytest.mark.parametrize("behavior_kind, expected", [
    (ao.CANCEL_CONFIRMED, ao.CANCEL_CONFIRMED),
    (ao.CANCEL_NO_ACTIVE_GOAL, ao.CANCEL_NO_ACTIVE_GOAL),
])
def test_stop_also_cancels_behaviors(nav, behavior_kind, expected):
    stop = nav.navigation.StopNavigationTool.__new__(nav.navigation.StopNavigationTool)
    stop.node = MagicMock()
    stop.cancel_client = _CancelClient()
    stop.controller_halt = _Halt()
    asked = []
    stop.behavior_halt = lambda reason: asked.append(reason) or behavior_kind
    res = stop.execute()
    assert res.success is True and asked == ["stop_navigation"]
    assert res.data["outcome"] == expected and res.data["behavior_halt"] == behavior_kind


@pytest.mark.unit
def test_behavior_halt_cancels_all_three_actions(nav):
    node = MagicMock()
    halt = nav.nav_behaviors.BehaviorHalt(node)
    names = [call.args[1] for call in node.create_client.call_args_list]
    assert names == ["/spin/_action/cancel_goal", "/drive_on_heading/_action/cancel_goal", "/backup/_action/cancel_goal"]
    halt._clients = {
        "spin": _CancelClient(goals_canceling=[object()]),
        "drive_on_heading": _CancelClient(),
        "backup": _CancelClient(),
    }
    assert halt("стой") == ao.CANCEL_CONFIRMED
    halt._clients = {name: _CancelClient() for name in ("spin", "drive_on_heading", "backup")}
    assert halt("стой") == ao.CANCEL_NO_ACTIVE_GOAL
