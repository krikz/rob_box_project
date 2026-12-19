"""#5379: сторож локализации снял «вперёд на метр» — робот говорит «потерял, где нахожусь на карте, — стою».

До правки ``move_direction`` ехал без ``LocalizationWatch``: цель, которую снял сторож локализации (#5912), тул отдавал
как ``canceled``, и звучало «Не доехал: движение отменили.», хотя никто не отменял. Точки у ``move_direction`` нет,
фраза - ключ класса ``motion.rejected.<причина>``: ``localization_guard`` и ``localization_lost`` есть в каталоге с
ядра 0.7.87 (core#119).
"""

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
from rob_box_mcp_tools.core import localization_check as lc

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

    def add_done_callback(self, cb):
        cb(self)

    def result(self):
        return self._result


class _NavClient:
    """Фейк Nav2. ``during`` — что приходит в сторож, пока «едем» (до ответа на цель)."""

    def __init__(self, status, during=None):
        self._status, self._during = status, during

    def wait_for_server(self, timeout_sec=0.0):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        if self._during:
            self._during()
        handle = types.SimpleNamespace(
            accepted=True,
            get_result_async=lambda: _Future(types.SimpleNamespace(status=self._status)),
            cancel_goal_async=lambda: None,
        )
        return _Future(handle)


class _Watch:
    def __init__(self):
        self.track, self.stopped = None, []

    def start(self):
        self.track = lc.LocalizationTrack()
        return self.track

    def stop(self, track):
        self.stopped.append(track)


class _FreeLocks:
    def block(self):
        return None


def _move_tool(nav, client, watch, halts):
    tool = nav.MoveDirectionTool.__new__(nav.MoveDirectionTool)
    tool.node = MagicMock()
    tool.nav_client = client
    tool.controller_halt = lambda reason, rounds=2: halts.append(reason) or ao.CANCEL_NO_ACTIVE_GOAL
    tool.twist_locks = _FreeLocks()
    tool.localization_watch = watch
    tool._pose_source = lambda: nav.MapPose("ok", "map", x=1.0, y=2.0, theta=0.0)
    return tool


def _spoken(mcp_result):
    """Результат тула → фраза кода, как в живом ходе (та же цепочка, что в тестах #4344 и #5643)."""
    tool_name = kn.MOVE_DIRECTION_TOOL
    request = ActionRequest(
        "t1/1", 0, "personality", tool_name, {"direction": "вперёд"}, kn.TOOL_CLASSES[tool_name], 120.0
    )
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


@pytest.mark.unit
def test_move_direction_listens_to_the_guard_for_the_trip(nav):
    """Конструктор ставит ``LocalizationWatch``: подписки — только на время поездки, постоянных нет."""
    node = MagicMock()
    tool = nav.MoveDirectionTool(node, pose_source=lambda: nav.MapPose("ok", "map", x=0.0, y=0.0, theta=0.0))
    assert isinstance(tool.localization_watch, nav.LocalizationWatch)
    assert node.create_subscription.call_count == 0 or all(
        call.args[1] != "/navigation/localization_guard" for call in node.create_subscription.call_args_list
    )


@pytest.mark.unit
def test_move_cancelled_by_the_guard_says_the_map_is_lost(nav):
    watch, halts = _Watch(), []
    client = _NavClient(ao.GOAL_STATUS_CANCELED, during=lambda: watch.track.on_guard("lost", "odom"))
    res = _move_tool(nav, client, watch, halts).execute("вперёд", 1.0)
    assert res.success is False
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCALIZATION_GUARD
    assert res.data["guard_reason"] == "odom"
    assert watch.stopped == [watch.track]
    assert _spoken(res) == "Не доехал: потерял, где нахожусь на карте, — стою."


@pytest.mark.unit
def test_move_with_lost_localization_is_not_reported_as_arrived(nav):
    """Nav2 ответил успехом, а ICP-одометрия за поездку терялась (#4495): не «приехал», а «не уверен»."""
    watch, halts = _Watch(), []

    def odometry_lost():
        # серия потерянных кадров длиннее допуска (rtabmap шлёт потерянный кадр с ковариацией 9999)
        for _ in range(lc.LIMITS.max_lost_run + 1):
            watch.track.on_odom_covariance(lc.LIMITS.odom_lost_covariance)

    client = _NavClient(ao.GOAL_STATUS_SUCCEEDED, during=odometry_lost)
    res = _move_tool(nav, client, watch, halts).execute("вперёд", 1.0)
    assert res.success is False
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCALIZATION_LOST
    assert _spoken(res) == "Не уверен, что доехал: потерял, где нахожусь на карте."


@pytest.mark.unit
def test_cancel_without_the_guard_stays_a_cancel(nav, monkeypatch):
    """«Стой» человека: сторож открыт — исход прежний ``canceled`` и прежняя фраза."""
    monkeypatch.setattr(nav, "_GUARD_GRACE_SEC", 0.0)
    monkeypatch.setattr(nav.time, "sleep", lambda seconds: None)
    watch, halts = _Watch(), []
    client = _NavClient(ao.GOAL_STATUS_CANCELED, during=lambda: watch.track.on_guard("alive"))
    res = _move_tool(nav, client, watch, halts).execute("вперёд", 1.0)
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_CANCELED
    assert _spoken(res) == "Не доехал: движение отменили."


@pytest.mark.unit
def test_class_phrases_for_the_guard_have_no_slots():
    """Фраза класса звучит у тула движения без точки: слотов в ней быть не может (как у ``motion.rejected.lock_*``)."""
    from rob_box_dialog import phrases

    for reason in (ao.NAV_LOCALIZATION_GUARD, ao.NAV_LOCALIZATION_LOST):
        (variant,) = phrases.catalog()[f"motion.rejected.{reason}"]
        assert "{" not in variant
