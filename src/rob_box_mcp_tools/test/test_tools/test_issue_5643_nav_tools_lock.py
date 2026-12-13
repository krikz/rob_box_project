"""#5643: «вперёд на метр» и поездка по координатам не шлют цель, пока twist_mux глушит cmd_vel.

Проверку замков ``/joystick_lock`` и ``/teleop_lock`` до цели (#4694) делал только тул поездки к точке. Два других
тула движения слали цель в Nav2 сразу: при занятом руле Nav2 её принимает и командует впустую до срока тула
(стенд HIL 13.12, #5634, проба ``qC3``: 20 с команд Nav2, на выходе ``twist_mux`` ни одной ненулевой, робот стоит).
Здесь — все три тула и сторож по исходнику: каждый ``execute``, который шлёт цель, сначала спрашивает замки.
"""

import ast
import importlib.util
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.execute import ActionRequest, owner_event
from rob_box_dialog.respond import ActionResult, phrase_from_result
from rob_box_llm.provider import ToolResult
from rob_box_mcp_tools.core import action_outcome as ao

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"
_NAVIGATION = _PKG / "tools" / "navigation.py"
_LIE = ("риехал", "Я уже на точке", "Еду")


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
    spec = importlib.util.spec_from_file_location("rob_box_mcp_tools.tools.navigation", _NAVIGATION)
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, spec.name, module)
    spec.loader.exec_module(module)
    return module


class _Future:
    def __init__(self, result):
        self._result = result

    def add_done_callback(self, cb):
        cb(self)

    def result(self):
        return self._result


class _NavClient:
    """Фейк Nav2: цель принимает и сразу отвечает SUCCEEDED; все цели запоминает."""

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


class _Locks:
    def __init__(self, kind):
        self.kind = kind
        self.calls = 0

    def block(self):
        self.calls += 1
        return self.kind


class _PoseSource:
    """Поза на карте по запросу; считает, сколько раз её спросили."""

    def __init__(self, nav):
        self._nav = nav
        self.calls = 0

    def __call__(self):
        self.calls += 1
        return self._nav.MapPose("ok", "map", x=1.0, y=2.0, theta=0.0)


def _coords_tool(nav, client, locks):
    tool = nav.NavigateToCoordinatesTool.__new__(nav.NavigateToCoordinatesTool)
    tool.node = MagicMock()
    tool.nav_client = client
    tool.controller_halt = lambda reason, rounds=2: ao.CANCEL_NO_ACTIVE_GOAL
    tool.localization_watch = None
    tool.twist_locks = locks
    return tool


def _move_tool(nav, client, locks):
    tool = nav.MoveDirectionTool.__new__(nav.MoveDirectionTool)
    tool.node = MagicMock()
    tool.nav_client = client
    tool.controller_halt = lambda reason, rounds=2: ao.CANCEL_NO_ACTIVE_GOAL
    tool.twist_locks = locks
    tool._pose_source = _PoseSource(nav)
    return tool


def _spoken(tool_name, args, mcp_result):
    """Результат тула → фраза кода, как в живом ходе (та же цепочка, что в тестах #4344 и #4694)."""
    request = ActionRequest("t1/1", 0, "personality", tool_name, args, kn.TOOL_CLASSES[tool_name], 120.0)
    tool_result = ToolResult(
        tool_call_id="c1",
        content=mcp_result.to_json(),
        is_error=not mcp_result.success,
        data=mcp_result.data,
        message=mcp_result.message,
    )
    event = owner_event(request, tool_result)
    result = ActionResult(
        request.turn_id, 0, "personality", tool_name, request.cls, event.status, event.reason, event.data
    )
    return phrase_from_result(result).text


def _not_a_lie(text):
    assert text
    assert not any(word in text for word in _LIE), text


# ---------------------------------------------------------------- поездка по координатам


@pytest.mark.unit
def test_coordinates_with_held_lock_send_no_goal_and_say_the_wheel_is_taken(nav):
    client = _NavClient()
    locks = _Locks(ao.NAV_LOCK_HELD)
    args = {"x": 1.0, "y": 2.0}
    res = _coords_tool(nav, client, locks).execute(**args)
    assert client.goals == []
    assert locks.calls == 1
    assert res.success is False
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCK_HELD
    assert res.data[kn.NAV_TARGET_FIELD] == "(1.0, 2.0)"
    assert res.message == "Руль занят, не поеду"
    assert _spoken("navigate_to_coordinates", args, res) == "Руль занят, не поеду к точке (1.0, 2.0)."


@pytest.mark.unit
def test_coordinates_with_unseen_lock_send_no_goal(nav):
    client = _NavClient()
    args = {"x": 1.0, "y": 2.0}
    res = _coords_tool(nav, client, _Locks(ao.NAV_LOCK_UNKNOWN)).execute(**args)
    assert client.goals == []
    assert res.success is False
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCK_UNKNOWN
    assert _spoken("navigate_to_coordinates", args, res) == "Не вижу замок, не поеду к точке (1.0, 2.0)."


@pytest.mark.unit
def test_coordinates_with_free_locks_send_the_goal(nav):
    client = _NavClient()
    locks = _Locks(None)
    res = _coords_tool(nav, client, locks).execute(1.0, 2.0)
    assert len(client.goals) == 1
    assert locks.calls == 1
    assert res.success is True
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_SUCCEEDED
    assert res.data[kn.NAV_TARGET_FIELD] == "(1.0, 2.0)"


# ---------------------------------------------------------------- движение в направлении


@pytest.mark.unit
@pytest.mark.parametrize("direction", ["вперёд", "назад", "налево", "направо"])
def test_move_with_held_lock_sends_no_goal_and_asks_no_pose(nav, direction):
    """Руль занят: цель не уходит, позу на карте не спрашиваем (считать точку незачем), робот не говорит «приехал»."""
    client = _NavClient()
    locks = _Locks(ao.NAV_LOCK_HELD)
    tool = _move_tool(nav, client, locks)
    res = tool.execute(direction, 1.0)
    assert client.goals == []
    assert locks.calls == 1
    assert tool._pose_source.calls == 0
    assert res.success is False
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCK_HELD
    assert res.message == "Руль занят, не поеду"
    _not_a_lie(_spoken("move_direction", {"direction": direction}, res))


@pytest.mark.unit
def test_move_with_unseen_lock_sends_no_goal(nav):
    client = _NavClient()
    tool = _move_tool(nav, client, _Locks(ao.NAV_LOCK_UNKNOWN))
    res = tool.execute("вперёд", 1.0)
    assert client.goals == []
    assert tool._pose_source.calls == 0
    assert res.success is False
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCK_UNKNOWN
    _not_a_lie(_spoken("move_direction", {"direction": "вперёд"}, res))


@pytest.mark.unit
def test_move_with_free_locks_sends_the_goal_in_map(nav):
    client = _NavClient()
    locks = _Locks(None)
    tool = _move_tool(nav, client, locks)
    res = tool.execute("вперёд", 1.0)
    assert len(client.goals) == 1
    assert locks.calls == 1
    assert tool._pose_source.calls == 1
    assert res.success is True
    assert res.data["goal_frame_id"] == "map"
    assert res.data["goal_x"] == pytest.approx(2.0)
    assert res.data["goal_y"] == pytest.approx(2.0)


@pytest.mark.unit
def test_unknown_direction_is_refused_before_the_lock_is_asked(nav):
    """Опечатка в направлении — ошибка вызова, а не «руль занят»: замки ждать (до 2 с) незачем."""
    locks = _Locks(ao.NAV_LOCK_HELD)
    res = _move_tool(nav, _NavClient(), locks).execute("вбок", 1.0)
    assert res.success is False
    assert "Неизвестное направление" in res.error
    assert locks.calls == 0


@pytest.mark.unit
def test_tool_built_without_constructor_still_drives(nav):
    """Тул, собранный в обход конструктора (старые тесты), замков не имеет — поведение прежнее, цель уходит."""
    client = _NavClient()
    tool = nav.NavigateToCoordinatesTool.__new__(nav.NavigateToCoordinatesTool)
    tool.node = MagicMock()
    tool.nav_client = client
    tool.controller_halt = lambda reason, rounds=2: ao.CANCEL_NO_ACTIVE_GOAL
    assert tool.execute(1.0, 2.0).success is True
    assert len(client.goals) == 1


@pytest.mark.unit
@pytest.mark.parametrize("tool_name", ["NavigateToCoordinatesTool", "MoveDirectionTool"])
def test_constructor_wires_real_locks_and_unseen_lock_refuses(nav, tool_name):
    """Проводка в ``__init__``: у тула настоящие ``TwistMuxLocks``; узел без сообщений о замках — цели нет."""
    tool = getattr(nav, tool_name)(MagicMock())
    assert isinstance(tool.twist_locks, nav.TwistMuxLocks)
    tool.twist_locks._wait_timeout_sec = 0.0  # не ждать первое сообщение 2 с: его у подставного узла не будет
    client = _NavClient()
    tool.nav_client = client
    res = tool.execute(1.0, 2.0) if tool_name == "NavigateToCoordinatesTool" else tool.execute("вперёд", 1.0)
    assert client.goals == []
    assert res.success is False
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCK_UNKNOWN


# ---------------------------------------------------------------- сторож по исходнику


def _calls_in(function, name):
    """Номера строк вызовов функции ``name`` внутри ``function``."""
    return sorted(
        node.lineno
        for node in ast.walk(function)
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == name
    )


def _assigns_twist_locks(function):
    for node in ast.walk(function):
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if (
                    isinstance(target, ast.Attribute)
                    and target.attr == "twist_locks"
                    and isinstance(target.value, ast.Name)
                    and target.value.id == "self"
                ):
                    return True
    return False


def _goal_senders():
    """Классы ``navigation.py``, чей ``execute`` шлёт цель: имя → (execute, __init__)."""
    tree = ast.parse(_NAVIGATION.read_text(encoding="utf-8"))
    senders = {}
    for node in tree.body:
        if not isinstance(node, ast.ClassDef):
            continue
        methods = {item.name: item for item in node.body if isinstance(item, ast.FunctionDef)}
        execute = methods.get("execute")
        if execute is not None and _calls_in(execute, "_send_nav_goal"):
            senders[node.name] = (execute, methods.get("__init__"))
    return senders


@pytest.mark.unit
def test_every_tool_that_sends_a_goal_asks_the_locks_first():
    """Новый тул движения без проверки замков повторил бы #5643: сторож читает исходник, а не список имён."""
    senders = _goal_senders()
    assert set(senders) == {"NavigateToWaypointTool", "NavigateToCoordinatesTool", "MoveDirectionTool"}
    for name, (execute, init) in senders.items():
        refusals = _calls_in(execute, "_lock_refusal")
        goals = _calls_in(execute, "_send_nav_goal")
        assert refusals, f"{name}.execute шлёт цель и не спрашивает замки twist_mux"
        assert refusals[0] < goals[0], f"{name}.execute спрашивает замки после отправки цели"
        assert init is not None and _assigns_twist_locks(init), f"{name}.__init__ не ставит self.twist_locks"


@pytest.mark.unit
def test_lock_refusal_reports_the_lock_kind_and_logs_what_was_not_started(nav):
    logged = []
    tool = types.SimpleNamespace(twist_locks=_Locks(ao.NAV_LOCK_HELD), log_warning=logged.append)
    res = nav._lock_refusal(tool, "Движение вперёд не начато")
    assert res.success is False
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCK_HELD
    assert logged == [f"Движение вперёд не начато: {ao.NAV_LOCK_HELD}"]
    assert nav._lock_refusal(types.SimpleNamespace(twist_locks=_Locks(None)), "x") is None
    assert nav._lock_refusal(types.SimpleNamespace(), "x") is None
