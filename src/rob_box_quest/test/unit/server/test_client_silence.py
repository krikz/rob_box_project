"""Клиент консоли замолчал: аварийный стоп — только если консоль роботом управляла (issue #5642).

Стенд HIL 13.12.2026: сеанс без руля (эмулятор шлема, вкладка) раз в 179 с терял связь на полсекунды — заминка точки
Wi-Fi площадки (#5579), — сторож моста давал ``cmd_vel_emergency`` и ноль в ``cmd_vel_quest``, и робот, ехавший по
Nav2, вставал на 0,6 с. Три раза за проход большого этажа.

Что проверяем:

* правило ``console_was_driving``: команды телеопа, руль у арбитра за сеансом консоли, своя цель Nav2;
* ``TeleopController.command_age_s`` — возраст последней команды с зажатым dead-man;
* ``quest_node._on_client_silence`` (тело функции берём из исходника: узлу нужен ROS): зритель робота не
  останавливает, оператор — останавливает, сеансы закрываются в обоих случаях.
"""

from __future__ import annotations

import ast
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

import rob_box_quest
from rob_box_quest.core.teleop import DEADMAN_TIMEOUT_S, TeleopController
from rob_box_quest.server import client_silence
from rob_box_quest.server.client_silence import DRIVING_MEMORY_S, QUEST_CLIENT_PREFIX, console_was_driving
from rob_box_quest.server.session import WATCHDOG_TIMEOUT_S, server_client_id

# --- правило ----------------------------------------------------------------


def test_viewer_without_commands_floor_or_goal_was_not_driving() -> None:
    assert console_was_driving(command_age_s=None, arbiter_holder=None, nav_goal_active=False) is False


def test_operator_whose_commands_just_stopped_was_driving() -> None:
    """Сторож срабатывает через порог и до 0,1 с сверху после последнего кадра: команды оператора ещё «свежие»."""
    assert console_was_driving(command_age_s=WATCHDOG_TIMEOUT_S + 0.1, arbiter_holder=None, nav_goal_active=False)


def test_late_watchdog_timer_does_not_turn_the_operator_into_a_viewer() -> None:
    """Цикл узла занят, тишину заметили позже dead-man и хвоста остановки — оператор остаётся оператором."""
    assert DRIVING_MEMORY_S > DEADMAN_TIMEOUT_S + WATCHDOG_TIMEOUT_S
    assert console_was_driving(command_age_s=DRIVING_MEMORY_S, arbiter_holder=None, nav_goal_active=False)


def test_commands_long_ago_do_not_count() -> None:
    """Оператор давно снял взвод и просто смотрит: связь моргнула — робота не трогаем."""
    assert not console_was_driving(command_age_s=DRIVING_MEMORY_S + 0.01, arbiter_holder=None, nav_goal_active=False)


def test_floor_held_by_a_console_session_counts_even_without_commands() -> None:
    holder = server_client_id("0a596ed6-daee-4191-8cec-1fc0d5943a6a")
    assert holder.startswith(QUEST_CLIENT_PREFIX)
    assert console_was_driving(command_age_s=None, arbiter_holder=holder, nav_goal_active=False)


@pytest.mark.parametrize("holder", ["telegram:495039871", "joystick", ""])
def test_floor_held_by_someone_else_is_not_the_console_driving(holder: str) -> None:
    assert not console_was_driving(command_age_s=None, arbiter_holder=holder, nav_goal_active=False)


def test_own_nav_goal_counts() -> None:
    """Цель из шлема без оператора доезжать не должна (#3151): тишина клиента её отменяет."""
    assert console_was_driving(command_age_s=None, arbiter_holder=None, nav_goal_active=True)


def test_own_docking_counts() -> None:
    """Стыковка с мостика (#6302) ведёт робота так же, как цель Nav2: подъезд к станции — та же цель."""
    assert console_was_driving(command_age_s=None, arbiter_holder=None, nav_goal_active=False, dock_active=True)
    assert not console_was_driving(command_age_s=None, arbiter_holder=None, nav_goal_active=False, dock_active=False)


# --- возраст команды телеопа ------------------------------------------------


def test_command_age_is_none_before_any_command() -> None:
    assert TeleopController().command_age_s(100.0) is None


def test_command_age_counts_from_the_last_deadman_command() -> None:
    teleop = TeleopController()
    teleop.consume(0.2, 0.0, deadman=True, now_monotonic=100.0)
    teleop.consume(0.0, 0.0, deadman=True, now_monotonic=100.4)

    assert teleop.command_age_s(101.0) == pytest.approx(0.6)


def test_command_age_is_none_after_the_operator_released_the_stick() -> None:
    teleop = TeleopController()
    teleop.consume(0.2, 0.0, deadman=True, now_monotonic=100.0)
    teleop.consume(0.0, 0.0, deadman=False, now_monotonic=100.1)

    assert teleop.command_age_s(100.2) is None


def test_command_age_is_none_under_the_emergency_lock() -> None:
    teleop = TeleopController()
    teleop.consume(0.2, 0.0, deadman=True, now_monotonic=100.0)
    teleop.emergency_stop()

    assert teleop.command_age_s(100.1) is None


# --- quest_node._on_client_silence ------------------------------------------


def _load_on_client_silence(closed_servers: list):
    """Функция узла из исходника: импортировать quest_node нельзя — ему нужен ROS."""
    source = (Path(rob_box_quest.__file__).parent / "quest_node.py").read_text(encoding="utf-8")
    function = next(
        node
        for node in ast.parse(source).body
        if isinstance(node, ast.FunctionDef) and node.name == "_on_client_silence"
    )
    namespace = {
        "console_was_driving": console_was_driving,
        "close_sessions_on_client_silence": closed_servers.append,
    }
    exec(compile(ast.Module(body=[function], type_ignores=[]), "quest_node.py", "exec"), namespace)  # noqa: S102
    return namespace["_on_client_silence"]


def _node(*, command_age_s, arbiter_holder, nav_goal_active, dock_active=False):
    bridge = MagicMock()
    bridge._teleop.command_age_s.return_value = command_age_s
    bridge._nav2.has_active_goal.return_value = nav_goal_active
    bridge.goals.dock_active.return_value = dock_active
    server = SimpleNamespace(_arbiter_floor=SimpleNamespace(holder=lambda: arbiter_holder))
    logger = MagicMock()
    return SimpleNamespace(bridge=bridge, ws_server=server, get_logger=lambda: logger), logger


def test_silent_viewer_does_not_stop_the_robot_and_its_session_is_closed() -> None:
    closed: list = []
    on_client_silence = _load_on_client_silence(closed)
    node, logger = _node(command_age_s=None, arbiter_holder=None, nav_goal_active=False)

    on_client_silence(node, 100.0)

    node.bridge.publish_emergency.assert_not_called()
    node.bridge.emergency_stop.assert_not_called()
    assert closed == [node.ws_server]
    logger.warning.assert_not_called()
    assert "робота не трогаю" in logger.info.call_args.args[0]


def test_silent_operator_gets_the_emergency_stop_before_the_session_is_closed() -> None:
    closed: list = []
    on_client_silence = _load_on_client_silence(closed)
    node, logger = _node(command_age_s=0.65, arbiter_holder=None, nav_goal_active=False)
    order: list[str] = []
    node.bridge.publish_emergency.side_effect = lambda: order.append("publish_emergency")
    node.bridge.emergency_stop.side_effect = lambda: order.append("emergency_stop")

    on_client_silence(node, 100.0)
    order.append(f"closed:{len(closed)}")

    assert order == ["publish_emergency", "emergency_stop", "closed:1"]
    # Чужая поездка от пропавшей связи с площадкой не зависит: общий «стой» — только по кнопке (robot_halt.py).
    node.bridge.robot_halt.assert_not_called()
    assert "emergency stop" in logger.warning.call_args.args[0]
    node.bridge._teleop.command_age_s.assert_called_once_with(100.0)


def test_console_without_nav2_bridge_is_handled() -> None:
    """Образ без nav2_msgs: моста цели нет (``_nav2 is None``) — правило работает по остальным признакам."""
    closed: list = []
    on_client_silence = _load_on_client_silence(closed)
    node, _logger = _node(command_age_s=None, arbiter_holder=server_client_id("abc"), nav_goal_active=False)
    node.bridge._nav2 = None

    on_client_silence(node, 100.0)

    node.bridge.emergency_stop.assert_called_once_with()
    assert closed == [node.ws_server]


def test_silent_console_with_docking_in_progress_stops_the_robot() -> None:
    """Стыковка с мостика без оператора не доезжает: аварийный стоп её и отменяет (#6302)."""
    closed: list = []
    on_client_silence = _load_on_client_silence(closed)
    node, _logger = _node(command_age_s=None, arbiter_holder=None, nav_goal_active=False, dock_active=True)

    on_client_silence(node, 100.0)

    node.bridge.emergency_stop.assert_called_once_with()
    assert closed == [node.ws_server]


def test_docking_state_comes_from_the_console_goals() -> None:
    """Идёт ли стыковка, узел спрашивает у целей консоли (``bridge.goals``, drive_goals.py) — один раз на тишину."""
    closed: list = []
    on_client_silence = _load_on_client_silence(closed)
    node, _logger = _node(command_age_s=None, arbiter_holder=None, nav_goal_active=False)

    on_client_silence(node, 100.0)

    node.bridge.goals.dock_active.assert_called_once_with()
    node.bridge.emergency_stop.assert_not_called()


def test_node_watchdog_timer_hands_the_silence_to_the_rule() -> None:
    """``QuestNode._on_watchdog_timer`` сам ничего не решает: срабатывание уходит в ``_on_client_silence``."""
    source = (Path(rob_box_quest.__file__).parent / "quest_node.py").read_text(encoding="utf-8")
    node_class = next(
        node for node in ast.parse(source).body if isinstance(node, ast.ClassDef) and node.name == "QuestNode"
    )
    timer = next(
        node for node in node_class.body if isinstance(node, ast.FunctionDef) and node.name == "_on_watchdog_timer"
    )
    calls = [ast.unparse(node.func) for node in ast.walk(timer) if isinstance(node, ast.Call)]

    assert "self.bridge.watchdog_consume_trip" in calls
    assert "_on_client_silence" in calls
    assert "self.bridge.emergency_stop" not in calls


def test_rule_module_names_the_card() -> None:
    assert "#5642" in (client_silence.__doc__ or "")
