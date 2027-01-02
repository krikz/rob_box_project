"""Остаток пути идущей поездки (ADR-0165 §9.5): тул поездки шлёт его темой ``/navigation/trip_left`` раз в секунду.

По этому числу диалог отвечает на «далеко ещё?» и говорит в дороге «Ещё метров 15 — и столовая.». Числа неверного быть
не должно: первые секунды обратная связь Nav2 несёт остаток пути прежней цели (#5760), а после конца поездки - никакого.

Тесты - поведение слоя на фейках action-клиента и часов, без ROS.
"""

import importlib.util
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from rob_box_dialog_host import trip_left
from rob_box_mcp_tools import trip_left_topic
from rob_box_mcp_tools.core import action_outcome as ao

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"
_ROS_MODULES = (
    "rclpy", "rclpy.action", "geometry_msgs", "geometry_msgs.msg", "nav2_msgs", "nav2_msgs.action",
    "action_msgs", "action_msgs.srv", "action_msgs.msg",
)


@pytest.fixture
def nav(monkeypatch):
    for name in _ROS_MODULES:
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
    monkeypatch.delenv(ao.TRIP_CEILING_ENV, raising=False)
    return module


class _Future:
    def __init__(self, result, done=True):
        self._result, self._done = result, done

    def add_done_callback(self, callback):
        if self._done:
            callback(self)

    def result(self):
        return self._result


class _Drive:
    """Поездка на часах без ожидания: каждую секунду Nav2 отдаёт остаток пути ``left(секунда)`` (``None`` - молчит), на
    секунде ``arrives`` отвечает статусом ``status``."""

    def __init__(self, nav, monkeypatch, left, arrives, status=ao.GOAL_STATUS_SUCCEEDED):
        self.now, self.left, self.arrives, self.told, self.nodes = 0.0, left, arrives, [], []
        self.started = []  # когда сказали «поехал»
        self.goal = types.SimpleNamespace(
            accepted=True, goal_id=types.SimpleNamespace(uuid=[7] * 16), cancel_goal_async=lambda: None,
            get_result_async=lambda: _Future(types.SimpleNamespace(status=status), done=False),
        )
        drive = self

        class _Event:
            def set(self):
                raise AssertionError("будущее в этом стенде не завершается само")

            def wait(self, timeout=None):
                drive.now += timeout
                drive.feed()
                return drive.now >= drive.arrives

        clock = types.SimpleNamespace(monotonic=lambda: self.now, sleep=lambda seconds: None)
        monkeypatch.setattr(nav, "time", clock)
        monkeypatch.setattr(nav, "threading", types.SimpleNamespace(Event=_Event, Lock=nav.threading.Lock))
        monkeypatch.setattr(nav.trip_left_topic, "teller", self.teller)

    def feed(self):
        meters = self.left(self.now)
        if meters is not None:
            self.on_feedback(types.SimpleNamespace(feedback=types.SimpleNamespace(distance_remaining=meters)))

    def teller(self, node):
        self.nodes.append(node)

        def tell(left_m, started=False):
            if started:
                assert left_m is None, "путь в этот миг может быть ещё от прежней цели"
                self.started.append(self.now)
            else:
                self.told.append((self.now, left_m))

        return tell

    def wait_for_server(self, timeout_sec=0.0):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        self.on_feedback = feedback_callback
        return _Future(self.goal)


def _go(nav, drive, **kwargs):
    return nav._send_nav_goal(drive, MagicMock(), 1.0, 2.0, 0.0, halt=lambda *a, **k: ao.CANCEL_CONFIRMED, **kwargs)


@pytest.mark.unit
def test_way_left_is_told_every_second_once_the_path_is_its_own(nav, monkeypatch):
    """Поездка поверх другой (числа стенда 14.12): первую секунду Nav2 несёт 41 м прежней цели - их не говорим."""
    drive = _Drive(nav, monkeypatch, lambda at: 41.2 if at <= 1.0 else 12.1 - 0.2 * at, arrives=60.0)
    assert _go(nav, drive, ceiling=900.0).success
    *way, (ended_at, ended) = drive.told
    assert (ended_at, ended) == (60.0, None), "поездка кончилась - числа больше нет"
    assert [at for at, _ in way] == [float(second) for second in range(4, 60)]
    assert way[0][1] == pytest.approx(11.3) and way[-1][1] == pytest.approx(0.3)


@pytest.mark.unit
def test_number_of_a_silent_nav2_is_not_told_again(nav, monkeypatch):
    """Обратная связь встала на десятой секунде: число устарело, и хост его забудет (``trip_left.FRESH_S``)."""
    drive = _Drive(nav, monkeypatch, lambda at: 20.0 - 0.2 * at if at <= 10.0 else None, arrives=30.0)
    _go(nav, drive, ceiling=900.0)
    assert max(at for at, left_m in drive.told if left_m is not None) <= 11.0


@pytest.mark.unit
@pytest.mark.parametrize("status, arrives", [
    (ao.GOAL_STATUS_ABORTED, 20.0), (ao.GOAL_STATUS_CANCELED, 20.0), (ao.GOAL_STATUS_SUCCEEDED, 5000.0),
])
def test_end_is_told_however_the_trip_ended(nav, monkeypatch, status, arrives):
    """Не доехал, сняли, вышел срок - «далеко ещё?» после этого не ответит прошлым числом."""
    drive = _Drive(nav, monkeypatch, lambda at: 5.0, arrives=arrives, status=status)
    assert not _go(nav, drive, ceiling=900.0).success
    assert drive.told[-1][1] is None and len(drive.nodes) == 1


@pytest.mark.unit
def test_start_is_told_once_as_soon_as_there_is_a_way(nav, monkeypatch):
    """Робот 27.12.2026: цель принята через 0,1 с, а «Еду к точке холл.» звучало через 3 с. Пока путь не посчитан, Nav2
    шлёт ноль - это ещё не «поехал»."""
    drive = _Drive(nav, monkeypatch, lambda at: 0.0 if at <= 1.0 else 12.4 - 0.2 * at, arrives=60.0)
    assert _go(nav, drive, ceiling=900.0).success
    assert drive.started == [2.0]


@pytest.mark.unit
@pytest.mark.parametrize("left, kwargs", [(0.4, {"ceiling": 900.0}), (0.9, {})], ids=["у цели", "шаг на метр"])
def test_start_is_not_told_when_there_is_no_road(nav, monkeypatch, left, kwargs):
    """«Я уже на точке холл.» и «Проехал метр.» звучат без «Еду» перед ними."""
    drive = _Drive(nav, monkeypatch, lambda at: left, arrives=2.0)
    assert _go(nav, drive, **kwargs).success
    assert drive.started == []


# ---------------------------------------------------------------- издатель темы


@pytest.fixture
def string_msg(monkeypatch):
    package, module = types.ModuleType("std_msgs"), types.ModuleType("std_msgs.msg")
    module.String = type("String", (), {"data": ""})
    package.msg = module
    monkeypatch.setitem(sys.modules, "std_msgs", package)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", module)
    return module.String


@pytest.mark.unit
def test_message_is_the_one_the_core_reads(mock_node, string_msg):
    assert trip_left_topic.TOPIC == trip_left.TOPIC
    tell = trip_left_topic.teller(mock_node)
    tell(None, started=True)
    tell(12.345)
    tell(None)
    publisher = mock_node.get_publisher(trip_left.TOPIC)
    assert publisher.msg_type is string_msg
    assert [trip_left.parse(message.data) for message in publisher.published_messages] == [None, 12.35, None]
    assert [trip_left.begins(message.data) for message in publisher.published_messages] == [True, False, False]


@pytest.mark.unit
def test_trips_share_one_publisher(mock_node, string_msg):
    trip_left_topic.teller(mock_node)(3.0)
    publisher = mock_node.get_publisher(trip_left.TOPIC)
    trip_left_topic.teller(mock_node)(2.0)
    assert mock_node.get_publisher(trip_left.TOPIC) is publisher and len(publisher.published_messages) == 2


@pytest.mark.unit
def test_topic_that_fails_does_not_break_the_trip(mock_node, string_msg):
    tell = trip_left_topic.teller(mock_node)
    mock_node.get_publisher(trip_left.TOPIC).publish = MagicMock(side_effect=RuntimeError("узел гасят"))
    tell(3.0)
    assert any(trip_left.TOPIC in line for line in mock_node.get_logger().warning_messages)
