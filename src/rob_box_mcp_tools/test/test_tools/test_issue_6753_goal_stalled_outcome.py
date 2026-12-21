"""#6753: цель снял сторож продвижения — тул говорит «к точке не пробраться — остановился», а не «отменили».

Сторож в ноде ``followpath_watchdog`` снимает ``navigate_to_pose``, путь до которой не сокращается (цель за стеной), и
публикует защёлкнутое срабатывание ``/navigation/goal_progress`` с ``goal_id`` цели. Тул слушает его на время поездки
вместе с сигналами #4495 и сторожем #5379; своё срабатывание узнаёт по ``goal_id`` принятой цели. Вид исхода
``goal_stalled`` — контракт с ядром (``kn.NAV_FAILURE_OUTCOMES``): пока пин ядра его не знает, тул отдаёт ``canceled``.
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
from rob_box_nav_common import goal_progress_status as progress_status

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"
_GOAL = bytes(range(16))
_OTHER = bytes([7]) * 16


def _stall(goal: bytes, sent_at: float = 2.0e9) -> dict:
    return progress_status.parse(progress_status.payload(goal.hex(), 9.4, 9.1, 31.0, "нет продвижения 31 с", sent_at))


# ---------------------------------------------------------------- трек поездки


@pytest.mark.unit
def test_track_takes_only_the_stall_of_its_own_goal():
    """Защёлка отдаёт прошлое срабатывание — о чужой цели; своё — по ``goal_id`` принятой цели."""
    track = lc.LocalizationTrack()
    track.on_goal_progress(_stall(_OTHER))
    track.on_goal_accepted(_GOAL.hex())
    assert track.goal_stalled() is None
    track.on_goal_progress(_stall(_GOAL))
    stalled = track.goal_stalled()
    assert stalled["goal_id"] == _GOAL.hex() and stalled["stalled_s"] == 31.0
    assert track.verdict().detail["goal_stalled"] == {"remaining_m": 9.4, "best_m": 9.1, "stalled_s": 31.0}


@pytest.mark.unit
def test_without_goal_id_a_stall_sent_before_the_trip_is_not_ours():
    """Цель без ``goal_id`` (у ответа нет поля): своё срабатывание — отправленное не раньше начала поездки."""
    track = lc.LocalizationTrack()
    started = track._started_wall
    track.on_goal_progress(_stall(_OTHER, sent_at=started - 60.0))
    assert track.goal_stalled() is None
    track.on_goal_progress(_stall(_OTHER, sent_at=started + 40.0))
    assert track.goal_stalled() is not None


@pytest.mark.unit
def test_stall_does_not_change_the_verdict_on_the_pose():
    track = lc.LocalizationTrack()
    track.on_goal_accepted(_GOAL.hex())
    track.on_goal_progress(_stall(_GOAL))
    assert track.verdict().status == lc.LOC_UNCHECKED


@pytest.mark.unit
def test_watch_feeds_only_well_formed_stall_messages():
    track = lc.LocalizationTrack()
    track.on_goal_accepted(_GOAL.hex())
    lw._on_goal_progress(track, types.SimpleNamespace(data="не json"))
    lw._on_goal_progress(track, types.SimpleNamespace(data=json.dumps({"v": 99, "state": "stalled"})))
    assert track.goal_stalled() is None
    lw._on_goal_progress(track, types.SimpleNamespace(data=progress_status.payload(_GOAL.hex(), 5.0, 4.8, 30.0, "", 1.0)))
    assert track.goal_stalled()["remaining_m"] == 5.0


@pytest.mark.unit
def test_watch_subscribes_to_the_latched_stall_topic_for_the_trip(monkeypatch):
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
    calls = [c for c in node.create_subscription.call_args_list if c.args[1] == progress_status.TOPIC]
    assert len(calls) == 1
    latched = calls[0].args[3]
    assert (latched.depth, latched.durability, latched.reliability) == (1, "transient_local", "reliable")
    track.on_goal_accepted(_GOAL.hex())
    calls[0].args[2](types.SimpleNamespace(data=progress_status.payload(_GOAL.hex(), 5.0, 4.8, 30.0, "", 1.0)))
    assert track.goal_stalled() is not None
    watch.stop(track)
    assert node.destroy_subscription.call_count >= 1


# ---------------------------------------------------------------- контракт с ядром


@pytest.mark.unit
def test_outcome_is_registered_only_when_the_core_knows_it(monkeypatch):
    """Копия модуля с ядром, которое знает вид: вид в таблице тула; с нынешним пином — по ``stall_outcome_supported``."""
    assert (ao.NAV_GOAL_STALLED in ao._NAV_FAILURES) == ao.stall_outcome_supported()
    monkeypatch.setattr(kn, "NAV_FAILURE_OUTCOMES", (*kn.NAV_FAILURE_OUTCOMES, ao.NAV_GOAL_STALLED))
    spec = importlib.util.spec_from_file_location("_ao_with_stall", _PKG / "core" / "action_outcome.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.stall_outcome_supported()
    outcome = module.nav_outcome(module.NAV_GOAL_STALLED)
    assert outcome.kind == "goal_stalled" and not outcome.success
    assert "не пробраться" in outcome.message


@pytest.mark.unit
def test_outcome_kind_matches_the_core_name_when_the_core_has_it():
    """Ядро 0.7.199 вводит ``kn.NAV_GOAL_STALLED``: значение у тула то же."""
    if hasattr(kn, "NAV_GOAL_STALLED"):
        assert kn.NAV_GOAL_STALLED == ao.NAV_GOAL_STALLED


# ---------------------------------------------------------------- тул на фейке Nav2


class _Future:
    def __init__(self, result):
        self._result = result

    def add_done_callback(self, cb):
        cb(self)

    def result(self):
        return self._result


class _NavClient:
    """Фейк Nav2: цель с ``goal_id`` :data:`_GOAL`. ``during`` — что приходит, пока «едем» (до ответа на цель)."""

    def __init__(self, status, during=None):
        self._status, self._during = status, during

    def wait_for_server(self, timeout_sec=0.0):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        handle = types.SimpleNamespace(
            accepted=True,
            goal_id=types.SimpleNamespace(uuid=list(_GOAL)),
            get_result_async=self._result,
            cancel_goal_async=lambda: None,
        )
        return _Future(handle)

    def _result(self):
        if self._during:
            self._during()
        return _Future(types.SimpleNamespace(status=self._status))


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
def core_knows_stall(monkeypatch):
    """Пин ядра с видом ``goal_stalled`` (ядро 0.7.199): список ядра и таблица тула."""
    monkeypatch.setattr(kn, "NAV_FAILURE_OUTCOMES", (*kn.NAV_FAILURE_OUTCOMES, ao.NAV_GOAL_STALLED))
    monkeypatch.setitem(
        ao._NAV_FAILURES,
        ao.NAV_GOAL_STALLED,
        ("Цель снял сторож продвижения (#6753)", "Не доехал: к точке не пробраться — остановился"),
    )


def _waypoint_tool(nav, client, watch, halts):
    tool = nav.NavigateToWaypointTool.__new__(nav.NavigateToWaypointTool)
    tool.node = MagicMock()
    tool.nav_client = client
    tool.controller_halt = lambda reason, rounds=2: halts.append(reason) or ao.CANCEL_NO_ACTIVE_GOAL
    tool.localization_watch = watch
    tool.waypoint_store = types.SimpleNamespace(
        get_waypoint=lambda name: {"x": 14.75, "y": 3.5, "theta": 1.57, "frame_id": "map"} if name == "M1" else None,
        list_waypoints=lambda: [{"name": "M1"}],
    )
    return tool


@pytest.mark.unit
def test_trip_cancelled_by_the_progress_guard_is_reported_as_unreachable(nav, core_knows_stall):
    watch, halts = _Watch(), []
    client = _NavClient(ao.GOAL_STATUS_CANCELED, during=lambda: watch.track.on_goal_progress(_stall(_GOAL)))
    res = _waypoint_tool(nav, client, watch, halts).execute("M1")
    assert res.success is False
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_GOAL_STALLED
    assert res.data[kn.NAV_TARGET_FIELD] == "M1"
    assert (res.data["remaining_m"], res.data["best_m"], res.data["stalled_s"]) == (9.4, 9.1, 31.0)
    assert halts == [ao.NAV_CANCELED]  # контроллер гасится, как при любой отмене
    assert watch.stopped == [watch.track]


@pytest.mark.unit
def test_stall_that_arrives_after_the_result_is_still_seen(nav, core_knows_stall, monkeypatch):
    watch, halts = _Watch(), []
    waited = []

    def late_stall(seconds):
        waited.append(seconds)
        if watch.stopped:
            raise AssertionError("подписки уже сняты")
        watch.track.on_goal_progress(_stall(_GOAL))

    monkeypatch.setattr(nav.time, "sleep", late_stall)
    res = _waypoint_tool(nav, _NavClient(ao.GOAL_STATUS_CANCELED), watch, halts).execute("M1")
    assert waited and res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_GOAL_STALLED


@pytest.mark.unit
def test_latched_stall_of_a_previous_goal_keeps_the_cancel(nav, core_knows_stall, monkeypatch):
    """«Стой» человека, а в защёлке — срабатывание по прошлой цели: исход прежний ``canceled``."""
    monkeypatch.setattr(nav, "_GUARD_GRACE_SEC", 0.0)
    monkeypatch.setattr(nav.time, "sleep", lambda seconds: None)
    watch, halts = _Watch(), []
    client = _NavClient(ao.GOAL_STATUS_CANCELED, during=lambda: watch.track.on_goal_progress(_stall(_OTHER)))
    res = _waypoint_tool(nav, client, watch, halts).execute("M1")
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_CANCELED


@pytest.mark.unit
def test_lost_localization_wins_over_the_stall(nav, core_knows_stall, monkeypatch):
    """Оба сторожа сработали: причина «потерял карту» важнее — без позы и путь до цели не мерян."""
    monkeypatch.setattr(kn, "NAV_FAILURE_OUTCOMES", (*kn.NAV_FAILURE_OUTCOMES, ao.NAV_LOCALIZATION_GUARD))
    monkeypatch.setitem(ao._NAV_FAILURES, ao.NAV_LOCALIZATION_GUARD, ("сторож #5379", "потерял, где нахожусь на карте"))
    watch, halts = _Watch(), []

    def both():
        watch.track.on_guard("lost", "odom")
        watch.track.on_goal_progress(_stall(_GOAL))

    res = _waypoint_tool(nav, _NavClient(ao.GOAL_STATUS_CANCELED, during=both), watch, halts).execute("M1")
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCALIZATION_GUARD


@pytest.mark.unit
def test_pin_without_the_outcome_keeps_the_old_cancel(nav, monkeypatch):
    """Пин ядра без вида ``goal_stalled``: тул говорит ``canceled``, числа сторожа — в данных для журнала."""
    monkeypatch.setattr(kn, "NAV_FAILURE_OUTCOMES", tuple(k for k in kn.NAV_FAILURE_OUTCOMES if k != "goal_stalled"))
    monkeypatch.delitem(ao._NAV_FAILURES, ao.NAV_GOAL_STALLED, raising=False)
    monkeypatch.setattr(nav.time, "sleep", lambda seconds: None)
    watch, halts = _Watch(), []
    client = _NavClient(ao.GOAL_STATUS_CANCELED, during=lambda: watch.track.on_goal_progress(_stall(_GOAL)))
    res = _waypoint_tool(nav, client, watch, halts).execute("M1")
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_CANCELED
    assert res.data["localization_detail"]["goal_stalled"]["stalled_s"] == 31.0
