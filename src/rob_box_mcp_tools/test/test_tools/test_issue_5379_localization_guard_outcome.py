"""#5379: поездку снял сторож локализации — тул говорит «потерял, где нахожусь на карте, — стою», а не «отменили».

Сторож в ноде ``followpath_watchdog`` закрывается, когда ``/odom`` или поза узла карты молчат, снимает цели Nav2 и
публикует защёлкнутое состояние ``/navigation/localization_guard``. Тул слушает его на время поездки вместе с
сигналами #4495. Вид исхода ``localization_guard`` — контракт с ядром (``kn.NAV_FAILURE_OUTCOMES``): пока пин ядра его
не знает, тул отдаёт прежнее ``canceled``.
"""

import importlib.util
import json
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools import localization_watch as lw
from rob_box_mcp_tools.core import action_outcome as ao
from rob_box_mcp_tools.core import localization_check as lc
from rob_box_nav_common import localization_guard_status as guard_status

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"


# ---------------------------------------------------------------- трек поездки


@pytest.mark.unit
def test_track_remembers_that_the_guard_was_closed_during_the_trip():
    track = lc.LocalizationTrack()
    assert track.guard_lost_reason() is None
    track.on_guard("alive")
    track.on_guard("lost", "odom")
    track.on_guard("alive")  # открылся снова — поездку он уже снял
    assert track.guard_lost_reason() == "odom"
    detail = track.verdict().detail
    assert detail["guard"] == "alive" and detail["guard_lost_reason"] == "odom"


@pytest.mark.unit
def test_guard_state_does_not_change_the_verdict_on_the_pose():
    """Вердикт #4495 — о позе по сигналам одометрии и карты; состояние сторожа идёт отдельно."""
    track = lc.LocalizationTrack()
    track.on_guard("lost", "start")
    assert track.verdict().status == lc.LOC_UNCHECKED


@pytest.mark.unit
def test_watch_feeds_only_well_formed_guard_messages():
    track = lc.LocalizationTrack()
    lw._on_guard(track, types.SimpleNamespace(data="не json"))
    lw._on_guard(track, types.SimpleNamespace(data=json.dumps({"v": 99, "state": "lost"})))
    assert track.guard_lost_reason() is None
    lw._on_guard(track, types.SimpleNamespace(data=guard_status.payload(True, "localization_pose", 2.0, 1.0)))
    assert track.guard_lost_reason() == "localization_pose"


@pytest.mark.unit
def test_watch_subscribes_to_the_latched_guard_topic_for_the_trip(monkeypatch):
    """Подписка на время поездки, защёлкнутая: состояние, отправленное до поездки, приходит сразу."""
    qos = types.SimpleNamespace(
        QoSProfile=lambda **kwargs: types.SimpleNamespace(**kwargs),
        DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL="transient_local"),
        ReliabilityPolicy=types.SimpleNamespace(RELIABLE="reliable"),
    )
    monkeypatch.setitem(sys.modules, "rclpy", sys.modules.get("rclpy") or types.ModuleType("rclpy"))
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos)
    monkeypatch.setitem(sys.modules, "std_msgs", types.ModuleType("std_msgs"))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", types.SimpleNamespace(String="String"))
    node = MagicMock()
    watch = lw.LocalizationWatch(node)
    track = watch.start()
    calls = [c for c in node.create_subscription.call_args_list if c.args[1] == guard_status.TOPIC]
    assert len(calls) == 1
    latched = calls[0].args[3]
    assert (latched.depth, latched.durability, latched.reliability) == (1, "transient_local", "reliable")
    calls[0].args[2](types.SimpleNamespace(data=guard_status.payload(True, "odom", 2.0, 1.0)))
    assert track.guard_lost_reason() == "odom"
    watch.stop(track)
    assert node.destroy_subscription.call_count >= 1


# ---------------------------------------------------------------- контракт с ядром


@pytest.mark.unit
def test_outcome_is_registered_only_when_the_core_knows_it(monkeypatch):
    """Копия модуля с ядром, которое знает вид: вид в таблице тула; с нынешним пином — по ``guard_outcome_supported``."""
    assert (ao.NAV_LOCALIZATION_GUARD in ao._NAV_FAILURES) == ao.guard_outcome_supported()
    monkeypatch.setattr(kn, "NAV_FAILURE_OUTCOMES", (*kn.NAV_FAILURE_OUTCOMES, ao.NAV_LOCALIZATION_GUARD))
    spec = importlib.util.spec_from_file_location("_ao_with_guard", _PKG / "core" / "action_outcome.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.guard_outcome_supported()
    outcome = module.nav_outcome(module.NAV_LOCALIZATION_GUARD)
    assert outcome.kind == "localization_guard" and not outcome.success
    assert "потерял" in outcome.message


# ---------------------------------------------------------------- тул на фейке Nav2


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


@pytest.fixture
def core_knows_guard(monkeypatch):
    """Пин ядра с видом ``localization_guard`` (ядро 0.7.85): список ядра и таблица тула."""
    monkeypatch.setattr(kn, "NAV_FAILURE_OUTCOMES", (*kn.NAV_FAILURE_OUTCOMES, ao.NAV_LOCALIZATION_GUARD))
    monkeypatch.setitem(
        ao._NAV_FAILURES,
        ao.NAV_LOCALIZATION_GUARD,
        ("Цель снял сторож локализации (#5379)", "Не доехал: потерял, где нахожусь на карте, — стою"),
    )


def _waypoint_tool(nav, client, watch, halts):
    tool = nav.NavigateToWaypointTool.__new__(nav.NavigateToWaypointTool)
    tool.node = MagicMock()
    tool.nav_client = client
    tool.controller_halt = lambda reason, rounds=2: halts.append(reason) or ao.CANCEL_NO_ACTIVE_GOAL
    tool.localization_watch = watch
    tool.waypoint_store = types.SimpleNamespace(
        get_waypoint=lambda name: {"x": 14.75, "y": 3.5, "theta": 1.57, "frame_id": "map"} if name == "R1" else None,
        list_waypoints=lambda: [{"name": "R1"}],
    )
    return tool


@pytest.mark.unit
def test_trip_cancelled_by_the_guard_is_reported_as_lost_map(nav, core_knows_guard):
    watch, halts = _Watch(), []
    client = _NavClient(ao.GOAL_STATUS_CANCELED, during=lambda: watch.track.on_guard("lost", "odom"))
    res = _waypoint_tool(nav, client, watch, halts).execute("R1")
    assert res.success is False
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCALIZATION_GUARD
    assert res.data["guard_reason"] == "odom" and res.data[kn.NAV_TARGET_FIELD] == "R1"
    assert halts == [ao.NAV_CANCELED]  # контроллер гасится, как при любой отмене
    assert watch.stopped == [watch.track]


@pytest.mark.unit
def test_guard_state_that_arrives_after_the_result_is_still_seen(nav, core_knows_guard, monkeypatch):
    """Состояние сторожа и итог Nav2 идут разными путями: тул ждёт состояние, пока подписки поездки живы."""
    watch, halts = _Watch(), []
    waited = []

    def late_guard(seconds):
        waited.append(seconds)
        if watch.stopped:
            raise AssertionError("подписки уже сняты")
        watch.track.on_guard("lost", "localization_pose")

    monkeypatch.setattr(nav.time, "sleep", late_guard)
    res = _waypoint_tool(nav, _NavClient(ao.GOAL_STATUS_CANCELED), watch, halts).execute("R1")
    assert waited and res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCALIZATION_GUARD
    assert res.data["guard_reason"] == "localization_pose"


@pytest.mark.unit
def test_cancel_without_the_guard_stays_a_cancel(nav, core_knows_guard, monkeypatch):
    """«Стой» человека: сторож открыт — исход прежний ``canceled`` (его поздний итог ядро не озвучивает)."""
    monkeypatch.setattr(nav, "_GUARD_GRACE_SEC", 0.0)
    monkeypatch.setattr(nav.time, "sleep", lambda seconds: None)
    watch, halts = _Watch(), []
    client = _NavClient(ao.GOAL_STATUS_CANCELED, during=lambda: watch.track.on_guard("alive"))
    res = _waypoint_tool(nav, client, watch, halts).execute("R1")
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_CANCELED


@pytest.mark.unit
def test_pin_without_the_outcome_keeps_the_old_cancel(nav, monkeypatch):
    """Пин ядра без вида ``localization_guard``: тул говорит ``canceled``, причина — в данных для журнала."""
    monkeypatch.setattr(kn, "NAV_FAILURE_OUTCOMES", tuple(k for k in kn.NAV_FAILURE_OUTCOMES if k != "localization_guard"))
    monkeypatch.delitem(ao._NAV_FAILURES, ao.NAV_LOCALIZATION_GUARD, raising=False)
    watch, halts = _Watch(), []
    client = _NavClient(ao.GOAL_STATUS_CANCELED, during=lambda: watch.track.on_guard("lost", "odom"))
    res = _waypoint_tool(nav, client, watch, halts).execute("R1")
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_CANCELED
    assert res.data["localization_detail"]["guard_lost_reason"] == "odom"
