"""#4435: после провала NavigateToPose наш слой гасит controller_server («сирота» FollowPath).

HIL 05.11: bt_navigator под нагрузкой не дождался подтверждения цели FollowPath
(``default_server_timeout`` 20 мс), бросил NavigateToPose («Goal failed»), а controller_server
ещё 108 с вёл робота по поздно принятой цели. Правило: исход NavigateToPose ≠ успех (после
того как цель ушла в Nav2) → отмена всех целей ``follow_path`` + нулевой ``cmd_vel``.
Тесты — поведение слоя на фейках action-клиента и сервиса отмены, без ROS.
"""

import importlib.util
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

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
    monkeypatch.delitem(sys.modules, "rob_box_mcp_tools.tools.navigation", raising=False)
    spec = importlib.util.spec_from_file_location(
        "rob_box_mcp_tools.tools.navigation", _PKG / "tools" / "navigation.py"
    )
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, spec.name, module)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "_HALT_ROUND_GAP_SEC", 0.0)
    monkeypatch.setattr(module, "_HALT_CANCEL_TIMEOUT_SEC", 0.05)
    return module


# ---------------------------------------------------------------- фейки


class _Future:
    def __init__(self, result, done=True):
        self._result, self._done = result, done

    def add_done_callback(self, cb):
        if self._done:
            cb(self)

    def result(self):
        return self._result


class _GoalHandle:
    def __init__(self, accepted=True, result=None, result_done=True):
        self.accepted = accepted
        self._result_future = _Future(result, done=result_done)
        self.cancel_calls = 0

    def get_result_async(self):
        return self._result_future

    def cancel_goal_async(self):
        self.cancel_calls += 1


class _NavClient:
    """Фейк action-клиента NavigateToPose."""

    def __init__(self, server=True, send_future=None):
        self.server, self.send_future = server, send_future

    def wait_for_server(self, timeout_sec=0.0):
        return self.server

    def send_goal_async(self, goal, feedback_callback=None):
        return self.send_future


def _status_client(status, accepted=True):
    return _NavClient(send_future=_Future(_GoalHandle(accepted=accepted, result=types.SimpleNamespace(status=status))))


class _Halt:
    """Фейк ``ControllerHalt``: запоминает вызовы."""

    def __init__(self, kind=ao.CANCEL_CONFIRMED):
        self.kind, self.calls = kind, []

    def __call__(self, reason, rounds=2):
        self.calls.append((reason, rounds))
        return self.kind


def _cancel_resp(code, canceling=()):
    return types.SimpleNamespace(return_code=code, goals_canceling=list(canceling))


class _CancelClient:
    """Фейк сервиса ``/follow_path/_action/cancel_goal``: ответы по очереди на каждый вызов."""

    def __init__(self, responses, ready=True):
        self.responses, self.ready, self.calls = list(responses), ready, 0

    def wait_for_service(self, timeout_sec=0.0):
        return self.ready

    def call_async(self, request):
        self.calls += 1
        return _Future(self.responses.pop(0))


def _real_halt(nav, cancel_client):
    node = MagicMock()
    halt = nav.ControllerHalt(node)
    halt._cancel_client = cancel_client
    return halt, node


# ---------------------------------------------------------------- _send_nav_goal: когда гасить


def _go(nav, client, halt):
    return nav._send_nav_goal(client, MagicMock(), 1.0, 2.0, 0.0, timeout=0.05, halt=halt)


@pytest.mark.unit
@pytest.mark.parametrize(
    "status, kind",
    [
        (ao.GOAL_STATUS_ABORTED, ao.NAV_ABORTED),
        (ao.GOAL_STATUS_CANCELED, ao.NAV_CANCELED),
        (ao.GOAL_STATUS_UNKNOWN, ao.NAV_UNKNOWN_STATUS),
    ],
)
def test_failed_nav_goal_halts_controller(nav, status, kind):
    """Сценарий HIL 3b: NavigateToPose ABORTED → гасим контроллер, исход гашения в данных."""
    halt = _Halt()
    res = _go(nav, _status_client(status), halt)
    assert res.success is False and res.data["outcome"] == kind
    assert halt.calls == [(kind, 2)]
    assert res.data["controller_halt"] == ao.CANCEL_CONFIRMED


@pytest.mark.unit
def test_result_timeout_cancels_nav_goal_and_halts_controller(nav):
    handle = _GoalHandle(result=None, result_done=False)
    halt = _Halt()
    res = _go(nav, _NavClient(send_future=_Future(handle)), halt)
    assert res.data["outcome"] == ao.NAV_TIMEOUT
    assert handle.cancel_calls == 1
    assert [c[0] for c in halt.calls] == [ao.NAV_TIMEOUT]


@pytest.mark.unit
def test_no_reply_to_send_goal_halts_controller(nav):
    """Цель могла дойти до Nav2 позже — гасим и в этом случае."""
    halt = _Halt(kind=ao.CANCEL_NO_ACTIVE_GOAL)
    res = _go(nav, _NavClient(send_future=_Future(None)), halt)
    assert res.data["outcome"] == ao.NAV_NO_RESPONSE
    assert [c[0] for c in halt.calls] == [ao.NAV_NO_RESPONSE]
    assert res.data["controller_halt"] == ao.CANCEL_NO_ACTIVE_GOAL


@pytest.mark.unit
@pytest.mark.parametrize(
    "client",
    [
        _status_client(ao.GOAL_STATUS_SUCCEEDED),
        _status_client(ao.GOAL_STATUS_SUCCEEDED, accepted=False),
        _NavClient(server=False),
    ],
    ids=["succeeded", "rejected", "no_server"],
)
def test_no_halt_when_nothing_was_started_or_goal_reached(nav, client):
    halt = _Halt()
    res = _go(nav, client, halt)
    assert halt.calls == []
    assert "controller_halt" not in (res.data or {})


# ---------------------------------------------------------------- ControllerHalt: что делает


@pytest.mark.unit
def test_halt_cancels_all_follow_path_goals_and_zeroes_cmd_vel(nav):
    cancel = _CancelClient([_cancel_resp(ao.CANCEL_ERROR_NONE, [object()]), _cancel_resp(ao.CANCEL_ERROR_NONE)])
    halt, node = _real_halt(nav, cancel)
    kind = halt("aborted")
    assert kind == ao.CANCEL_CONFIRMED
    assert cancel.calls == 1  # один круг: позднее подтверждение 1.5.4 гасит сам (стенд 22.12, §12.2)
    pub = node.create_publisher.return_value
    assert pub.publish.call_count == nav._ZERO_TWIST_REPEATS
    for call in pub.publish.call_args_list:
        assert call.args[0] is nav.Twist.return_value  # Twist() — все скорости нулевые
    node.create_client.assert_called_once_with(nav.CancelGoal, "/follow_path/_action/cancel_goal")
    # #5481: два издателя сразу — прямой и на вход сглаживателя; куда пойдёт ноль, решает граф при остановке.
    assert [call.args for call in node.create_publisher.call_args_list] == [
        (nav.Twist, "/cmd_vel", 10),
        (nav.Twist, "/cmd_vel_nav", 10),
    ]
    node.get_logger.return_value.warning.assert_called_once()


class _GraphNode:
    """Узел с графом: кто подписан на вход сглаживателя — задаёт тест (#5481)."""

    def __init__(self, raw_subscribers=()):
        self.raw_subscribers = list(raw_subscribers)
        self.sent = {}
        self.lines = []

    def create_client(self, *_args):
        return MagicMock()

    def create_publisher(self, _message_type, topic, _depth):
        self.sent[topic] = []
        return types.SimpleNamespace(publish=self.sent[topic].append)

    def get_subscriptions_info_by_topic(self, topic):
        assert topic == "/cmd_vel_nav"
        return [types.SimpleNamespace(node_name=name) for name in self.raw_subscribers]

    def get_logger(self):
        return types.SimpleNamespace(warning=self.lines.append, info=self.lines.append)


@pytest.mark.unit
@pytest.mark.parametrize(
    "raw_subscribers, zero_topic, silent_topic",
    [
        (["velocity_smoother"], "/cmd_vel_nav", "/cmd_vel"),  # сглаживатель в цепочке — ноль на его вход
        ([], "/cmd_vel", "/cmd_vel_nav"),  # сглаживателя нет — ноль прямо в mux, как раньше
        (["rosbag2_recorder"], "/cmd_vel", "/cmd_vel_nav"),  # чужой подписчик темы сглаживателем не считается
    ],
)
def test_halt_puts_the_zero_where_nav2_writes(nav, raw_subscribers, zero_topic, silent_topic):
    """#5481: со сглаживателем в цепочке ноль тула в ``/cmd_vel`` жил бы до его следующего сообщения (≤ 50 мс)."""
    node = _GraphNode(raw_subscribers)
    halt = nav.ControllerHalt(node)
    halt._cancel_client = _CancelClient(
        [_cancel_resp(ao.CANCEL_ERROR_NONE, [object()]), _cancel_resp(ao.CANCEL_ERROR_NONE)]
    )
    assert halt("aborted") == ao.CANCEL_CONFIRMED
    assert len(node.sent[zero_topic]) == nav._ZERO_TWIST_REPEATS
    assert node.sent[silent_topic] == []
    assert node.lines == [
        f"#4435 halt контроллера (aborted): отмена follow_path ['{ao.CANCEL_CONFIRMED}']"
        f" -> {ao.CANCEL_CONFIRMED}, ноль в {zero_topic}"
    ]


@pytest.mark.unit
def test_halt_is_one_round_by_default_and_more_on_request(nav):
    """Стенд HIL 22.12.2026 (§12.2): Nav2 1.5.4 сам отменяет цель, принятую после таймаута подтверждения, —
    второй круг «на позднее подтверждение» Humble снят. Явное ``rounds`` по-прежнему крутит столько кругов."""
    assert nav._HALT_ROUNDS_ON_FAILURE == 1
    cancel = _CancelClient(
        [
            _cancel_resp(ao.CANCEL_ERROR_UNKNOWN_GOAL_ID),
            _cancel_resp(ao.CANCEL_ERROR_NONE, [object()]),
            _cancel_resp(ao.CANCEL_ERROR_NONE),
        ]
    )
    halt, _ = _real_halt(nav, cancel)
    assert halt("aborted") == ao.CANCEL_NO_ACTIVE_GOAL and cancel.calls == 1
    assert halt("aborted", rounds=2) == ao.CANCEL_CONFIRMED and cancel.calls == 3


@pytest.mark.unit
def test_halt_idle_controller_reports_no_active_goal(nav):
    cancel = _CancelClient([_cancel_resp(ao.CANCEL_ERROR_NONE)])
    halt, node = _real_halt(nav, cancel)
    assert halt("aborted") == ao.CANCEL_NO_ACTIVE_GOAL
    node.get_logger.return_value.info.assert_called_once()


@pytest.mark.unit
def test_halt_without_cancel_service_still_publishes_zero(nav):
    cancel = _CancelClient([], ready=False)
    halt, node = _real_halt(nav, cancel)
    assert halt("aborted", rounds=1) == ao.SVC_UNAVAILABLE
    assert cancel.calls == 0
    assert node.create_publisher.return_value.publish.call_count == nav._ZERO_TWIST_REPEATS


# ---------------------------------------------------------------- тулы: проводка


@pytest.mark.unit
@pytest.mark.parametrize("tool_name", ["NavigateToCoordinatesTool", "MoveDirectionTool"])
def test_tool_built_by_constructor_halts_on_abort(nav, tool_name):
    """Проводка в ``__init__``: настоящий ControllerHalt тула гасит контроллер при ABORTED."""
    tool = getattr(nav, tool_name)(MagicMock())
    tool.twist_locks = types.SimpleNamespace(block=lambda: None)  # #5643: замков у подставного узла нет, свободны
    tool.nav_client = _status_client(ao.GOAL_STATUS_ABORTED)
    if tool_name == "MoveDirectionTool":
        # #5160: цель уходит только с позой на карте; иначе тул отказывает до Nav2.
        tool._pose_source = lambda: nav.MapPose("ok", "map", x=0.0, y=0.0, theta=0.0)
    cancel = _CancelClient([_cancel_resp(ao.CANCEL_ERROR_NONE, [object()]), _cancel_resp(ao.CANCEL_ERROR_NONE)])
    tool.controller_halt._cancel_client = cancel
    # #6137: шаг до 1,5 м идёт действием behavior_server; цель NavigateToPose у move_direction - длинный проезд.
    res = tool.execute(1.0, 2.0) if tool_name == "NavigateToCoordinatesTool" else tool.execute("вперёд", 3.0)
    assert res.success is False and res.data["outcome"] == ao.NAV_ABORTED
    assert res.data["controller_halt"] == ao.CANCEL_CONFIRMED and cancel.calls == 1


@pytest.mark.unit
def test_waypoint_tool_halts_on_abort(nav):
    store = MagicMock()
    store.get_waypoint.return_value = {"x": 1.0, "y": 2.0, "theta": 0.0, "frame_id": "map"}
    tool = nav.NavigateToWaypointTool(MagicMock(), store)
    tool.twist_locks = types.SimpleNamespace(block=lambda: None)  # #4694: в CI нет std_msgs, замки свободны
    tool.nav_client = _status_client(ao.GOAL_STATUS_ABORTED)
    halt = _Halt()
    tool.controller_halt = halt
    res = tool.execute("кухня")
    assert res.success is False and halt.calls == [(ao.NAV_ABORTED, 2)]


def _stop(nav, nav_cancel_resp, halt):
    nav._CANCEL_ALL_TIMEOUT_SEC = 0.05
    tool = nav.StopNavigationTool.__new__(nav.StopNavigationTool)
    tool.node = MagicMock()
    tool.cancel_client = _CancelClient([nav_cancel_resp])
    tool.controller_halt = halt
    return tool.execute()


@pytest.mark.unit
def test_stop_navigation_halts_orphan_without_nav_goal(nav):
    """«Стоп» при сироте: NavigateToPose целей нет, а контроллер ехал — это остановка, не «и так стою»."""
    halt = _Halt(kind=ao.CANCEL_CONFIRMED)
    res = _stop(nav, _cancel_resp(ao.CANCEL_ERROR_UNKNOWN_GOAL_ID), halt)
    assert halt.calls == [("stop_navigation", 1)]
    assert res.success is True and res.message == "Останавливаюсь"
    assert res.data == {"outcome": ao.CANCEL_CONFIRMED, "controller_halt": ao.CANCEL_CONFIRMED}


@pytest.mark.unit
def test_stop_navigation_idle_everywhere_says_already_standing(nav):
    halt = _Halt(kind=ao.CANCEL_NO_ACTIVE_GOAL)
    res = _stop(nav, _cancel_resp(ao.CANCEL_ERROR_NONE), halt)
    assert res.success is True and "и так стою" in res.message
    assert res.data["outcome"] == ao.CANCEL_NO_ACTIVE_GOAL


@pytest.mark.unit
def test_stop_navigation_halts_controller_even_if_nav_cancel_fails(nav):
    halt = _Halt()
    res = _stop(nav, _cancel_resp(ao.CANCEL_ERROR_REJECTED), halt)
    assert res.success is False and halt.calls == [("stop_navigation", 1)]


# ---------------------------------------------------------------- издатели нуля: одна пара на узел


@pytest.mark.unit
def test_controller_halts_share_one_pair_of_zero_publishers_per_node(nav):
    """Рантайм-аудит 21.12.2026: у ``mcp_server`` по девять издателей ``/cmd_vel`` и ``/cmd_vel_nav`` — свой
    ``HaltTwist`` у каждого тула поездки. Теперь одна пара на узел; у другого узла — своя."""
    node, other = MagicMock(), MagicMock()
    halts = [nav.ControllerHalt(node) for _ in range(9)]
    topics = [c.args[1] for c in node.create_publisher.call_args_list]
    assert sorted(topics) == ["/cmd_vel", "/cmd_vel_nav"]
    assert len({id(h._halt_twist) for h in halts}) == 1
    nav.ControllerHalt(other)
    assert sorted(c.args[1] for c in other.create_publisher.call_args_list) == ["/cmd_vel", "/cmd_vel_nav"]
    assert nav.halt_twist(other) is not nav.halt_twist(node)
