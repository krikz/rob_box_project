"""#5720: замок twist_mux, который замолчал, — не «свободно».

Узел пульта публикует ``/joystick_lock`` 20 Гц, пока открыт порт приёмника; приёмник вынули — замок замолкает
(#5763). ``TwistMuxLocks`` хранил последнее значение без времени прихода. Опыт на настоящем классе 14.12.2026:
через 3 с без сообщений после последнего False ``block()`` отвечал ``None`` — «ехать можно». Робот по голосу поехал
бы без приёмника пульта, то есть без дистанционного стопа.

Что защищает.

* Последнее False старше ``_LOCK_STALE_AFTER_SEC`` — ``NAV_LOCK_UNKNOWN`` («Не вижу замок, не поеду»), у любого из
  двух замков: оба публикуются 20 Гц (узел пульта, арбитр).
* Последнее True срока не имеет: twist_mux держит его без новых сообщений и глушит ``cmd_vel``.
* Замок заговорил снова — ехать можно.
* Перед ответом «не вижу замок» тул ждёт свежее сообщение тот же срок, что и первое: задержка обратных вызовов узла
  тулов на секунду-другую не срывает поездку, а замолчавший замок даёт отказ через этот срок, не раньше.
* Холодный старт без сообщений по-прежнему ``NAV_LOCK_UNKNOWN`` (#4694).
"""

import importlib.util
import sys
import threading
import time
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools.core import action_outcome as ao

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"
_NAVIGATION = _PKG / "tools" / "navigation.py"
JOYSTICK = "/joystick_lock"
TELEOP = "/teleop_lock"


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
        "std_msgs",
        "std_msgs.msg",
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


class _Clock:
    """Часы тула: время идёт, только когда его двигает тест."""

    def __init__(self) -> None:
        self.t = 1000.0

    def __call__(self) -> float:
        return self.t


class _Robot:
    """Подставной узел: помнит подписки на замки и «публикует» в них."""

    def __init__(self) -> None:
        self.node = MagicMock()
        self.callbacks = {}
        self.node.create_subscription.side_effect = self._subscribe

    def _subscribe(self, *arguments, **options):
        if len(arguments) >= 3:
            self.callbacks[arguments[1]] = arguments[2]
        return MagicMock()

    def say(self, topic: str, value: bool) -> None:
        self.callbacks[topic](types.SimpleNamespace(data=value))


@pytest.fixture
def scene(nav):
    """(робот, часы, замки): настоящие ``TwistMuxLocks`` на подставном узле, первое сообщение не ждём."""
    robot, clock = _Robot(), _Clock()
    locks = nav.TwistMuxLocks(robot.node, wait_timeout_sec=0.0, clock=clock)
    return robot, clock, locks


@pytest.mark.unit
def test_locks_listen_through_the_server_telemetry_feed(nav):
    """#6604: замки (2×20 Гц) слушает узел подачи телеметрии сервера, а не его большой исполнитель."""
    from rob_box_mcp_tools import telemetry_feed

    feed_node, server, clock = MagicMock(), MagicMock(), _Clock()
    server.telemetry_feed = telemetry_feed.TelemetryFeed(feed_node, MagicMock())
    locks = nav.TwistMuxLocks(server, wait_timeout_sec=0.0, clock=clock)

    server.create_subscription.assert_not_called()
    deliver = {call.args[1]: call.args[2] for call in feed_node.create_subscription.call_args_list}
    assert sorted(deliver) == sorted([JOYSTICK, TELEOP])
    deliver[JOYSTICK](types.SimpleNamespace(data=False))
    deliver[TELEOP](types.SimpleNamespace(data=False))
    clock.t += 0.05
    assert locks.block() is None


@pytest.mark.unit
def test_fresh_free_locks_let_the_goal_through(scene):
    robot, clock, locks = scene
    robot.say(JOYSTICK, False)
    robot.say(TELEOP, False)
    clock.t += 0.05

    assert locks.block() is None


@pytest.mark.unit
def test_joystick_lock_that_went_silent_is_not_free(scene):
    """Приёмник пульта вынули при невзведённом пульте: узел пульта замолчал, арбитр продолжает публиковать."""
    robot, clock, locks = scene
    robot.say(JOYSTICK, False)
    robot.say(TELEOP, False)
    assert locks.block() is None

    clock.t += 3.0
    robot.say(TELEOP, False)

    assert locks.block() == ao.NAV_LOCK_UNKNOWN


@pytest.mark.unit
def test_teleop_lock_that_went_silent_is_not_free(scene):
    robot, clock, locks = scene
    robot.say(JOYSTICK, False)
    robot.say(TELEOP, False)

    clock.t += 3.0
    robot.say(JOYSTICK, False)

    assert locks.block() == ao.NAV_LOCK_UNKNOWN


@pytest.mark.unit
def test_silent_lock_is_free_again_as_soon_as_it_speaks(scene):
    robot, clock, locks = scene
    robot.say(JOYSTICK, False)
    robot.say(TELEOP, False)
    clock.t += 60.0
    robot.say(TELEOP, False)
    assert locks.block() == ao.NAV_LOCK_UNKNOWN

    robot.say(JOYSTICK, False)  # приёмник вернули

    assert locks.block() is None


@pytest.mark.unit
@pytest.mark.parametrize("held", [JOYSTICK, TELEOP])
def test_held_lock_has_no_expiry(scene, held):
    """True держится без срока, как в twist_mux: приёмник вынули при взведённом пульте - «Руль занят»."""
    robot, clock, locks = scene
    other = TELEOP if held == JOYSTICK else JOYSTICK
    robot.say(held, True)
    robot.say(other, False)

    clock.t += 3600.0
    robot.say(other, False)

    assert locks.block() == ao.NAV_LOCK_HELD


@pytest.mark.unit
@pytest.mark.parametrize("silence, expected", [(1.9, None), (2.0, None), (2.01, "lock_unknown"), (5.0, "lock_unknown")])
def test_free_value_is_trusted_for_two_seconds(nav, scene, silence, expected):
    """Срок - 2 с при 20 Гц у издателей: сорок пропущенных сообщений подряд."""
    robot, clock, locks = scene
    assert nav._LOCK_STALE_AFTER_SEC == 2.0
    assert ao.NAV_LOCK_UNKNOWN == "lock_unknown"
    robot.say(JOYSTICK, False)
    robot.say(TELEOP, False)

    clock.t += silence
    robot.say(TELEOP, False)

    assert locks.block() == expected


@pytest.mark.unit
def test_cold_start_without_messages_is_still_unknown(scene):
    robot, clock, locks = scene
    assert locks.block() == ao.NAV_LOCK_UNKNOWN

    robot.say(JOYSTICK, False)  # пришёл только один замок

    assert locks.block() == ao.NAV_LOCK_UNKNOWN


@pytest.mark.unit
def test_stale_lock_gets_a_moment_to_speak_before_the_refusal(nav):
    """Обратные вызовы узла тулов задержались: свежее сообщение приходит, пока ``block`` ждёт, - поездка не сорвана."""
    robot = _Robot()
    locks = nav.TwistMuxLocks(robot.node, wait_timeout_sec=3.0, stale_after_sec=0.05)
    robot.say(JOYSTICK, False)
    robot.say(TELEOP, False)
    time.sleep(0.15)  # оба замка «замолчали»

    def late_messages() -> None:
        time.sleep(0.2)
        robot.say(JOYSTICK, False)
        robot.say(TELEOP, False)

    hand = threading.Thread(target=late_messages, daemon=True)
    started = time.monotonic()
    hand.start()
    answer = locks.block()
    waited = time.monotonic() - started
    hand.join(timeout=2.0)

    assert answer is None
    assert 0.15 <= waited < 2.0, f"ждал {waited:.2f} с: ответ должен прийти со свежим сообщением, а не по сроку"


@pytest.mark.unit
def test_lock_that_stays_silent_is_refused_after_the_wait_not_before(nav):
    robot = _Robot()
    locks = nav.TwistMuxLocks(robot.node, wait_timeout_sec=0.3, stale_after_sec=0.05)
    robot.say(JOYSTICK, False)
    robot.say(TELEOP, False)
    time.sleep(0.15)

    started = time.monotonic()
    answer = locks.block()
    waited = time.monotonic() - started

    assert answer == ao.NAV_LOCK_UNKNOWN
    assert 0.25 <= waited < 1.5, f"ждал {waited:.2f} с при сроке 0,3 с"


@pytest.mark.unit
@pytest.mark.parametrize("joystick, teleop, expected", [(True, False, "lock_held"), (False, False, None)])
def test_known_answer_is_given_at_once(nav, joystick, teleop, expected):
    robot = _Robot()
    locks = nav.TwistMuxLocks(robot.node, wait_timeout_sec=5.0)
    robot.say(JOYSTICK, joystick)
    robot.say(TELEOP, teleop)

    started = time.monotonic()
    answer = locks.block()

    assert answer == expected
    assert time.monotonic() - started < 1.0, "«занято» и «свободно» срока ожидания не ждут"


@pytest.mark.unit
def test_wait_ends_by_the_real_timeout_even_if_the_clock_stands_still(nav):
    """Часы тула подменяемы; ожидание сообщения идёт по настоящему времени и не зацикливается."""
    robot, clock = _Robot(), _Clock()
    locks = nav.TwistMuxLocks(robot.node, wait_timeout_sec=0.2, clock=clock)

    started = time.monotonic()
    answer = locks.block()

    assert answer == ao.NAV_LOCK_UNKNOWN
    assert time.monotonic() - started < 2.0


@pytest.mark.unit
def test_default_locks_use_the_two_second_term_and_the_monotonic_clock(nav):
    locks = nav.TwistMuxLocks(_Robot().node)

    assert locks._stale_after_sec == nav._LOCK_STALE_AFTER_SEC
    assert locks._wait_timeout_sec == nav._LOCK_FIRST_MSG_TIMEOUT_SEC
    assert locks._clock is nav.time.monotonic


@pytest.mark.unit
def test_move_tool_sends_no_goal_when_the_joystick_lock_went_silent(nav):
    """Насквозь: тул движения с настоящими замками; приёмник вынули - цели в Nav2 нет, исход ``lock_unknown``."""
    robot, clock = _Robot(), _Clock()
    tool = nav.MoveDirectionTool(robot.node)
    tool.twist_locks._clock = clock
    tool.twist_locks._wait_timeout_sec = 0.0
    tool.nav_client = MagicMock()
    robot.say(JOYSTICK, False)
    robot.say(TELEOP, False)

    clock.t += 3.0
    robot.say(TELEOP, False)
    result = tool.execute("вперёд", 1.0)

    assert result.success is False
    assert result.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCK_UNKNOWN
    tool.nav_client.send_goal_async.assert_not_called()
