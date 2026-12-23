"""Когда начатый тул движения кончен: «стой» и новая команда кончают вызов целиком (``motion_calls``, #7025).

Стенд 23.12.2026: «стой», пока поиск человека смотрит, а не едет, снимать было нечего - через 2-3 с робот ехал к
следующему месту. Здесь - учёт вызовов без ROS; тулы движения поверх него - ``test_issue_7025_stop_ends_motion_call``.
"""

from __future__ import annotations

import json
import logging
import sys
import threading
import types
from contextlib import contextmanager
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools import motion_calls as mc
from rob_box_mcp_tools import motion_owner as mo
from rob_box_mcp_tools.base import MCPToolResult
from rob_box_mcp_tools.core import action_outcome as ao


class _Goal:
    """Цель, которую ждёт вызов: сколько раз её просили снять."""

    def __init__(self, broken=False):
        self.cancels, self.broken = 0, broken

    def cancel(self):
        self.cancels += 1
        if self.broken:
            raise RuntimeError("action client is gone")


@contextmanager
def _inside(call):
    """Код внутри исполняется как бы в потоке вызова ``call``."""
    token = mc._CURRENT.set(call)
    try:
        yield
    finally:
        mc._CURRENT.reset(token)


# ---------------------------------------------------------------- «стой»


def test_stop_ends_every_running_call_and_cancels_their_goals():
    calls, goal = mc.MotionCalls(), _Goal()
    with calls.running("find_person"):
        with calls.running("move_direction"), calls.cancel_on_end(goal.cancel):
            assert calls.stop() == ["find_person", "move_direction"]
            assert calls.ended() == ao.NAV_CANCELED and goal.cancels == 1
        assert calls.ended() == ao.NAV_CANCELED
        assert calls.claim() == ao.NAV_CANCELED, "после «стой» следующей цели нет"
    assert calls.stop() == []


def test_a_command_after_stop_drives():
    calls = mc.MotionCalls()
    with calls.running("find_person"):
        calls.stop()
        with calls.running("navigate_to_waypoint"):
            assert calls.ended() is None and calls.claim() is None
        assert calls.ended() == ao.NAV_CANCELED, "«стой» остаётся «стой», даже если потом дали новую команду"


def test_second_stop_names_nobody_but_cancels_the_goal_again():
    """Первая отмена могла не дойти: повторное «стой» снимает цель ещё раз."""
    calls, goal = mc.MotionCalls(), _Goal()
    with calls.running("navigate_to_waypoint"), calls.cancel_on_end(goal.cancel, nav2_replaces=True):
        assert calls.stop() == ["navigate_to_waypoint"]
        assert calls.stop() == [] and goal.cancels == 2


def test_stop_while_the_goal_flies_to_nav2_cancels_it_on_acceptance():
    calls, goal = mc.MotionCalls(), _Goal()
    with calls.running("navigate_to_waypoint"):
        assert calls.claim() is None
        calls.stop()
        with calls.cancel_on_end(goal.cancel, nav2_replaces=True):
            assert goal.cancels == 1


def test_a_goal_that_is_over_is_not_cancelled():
    calls, goal = mc.MotionCalls(), _Goal()
    with calls.running("find_person"):
        with calls.cancel_on_end(goal.cancel):
            pass
        calls.stop()
    assert goal.cancels == 0


def test_a_broken_cancel_does_not_spare_the_other_goals(caplog):
    calls, broken, good = mc.MotionCalls(), _Goal(broken=True), _Goal()
    with calls.running("find_person"), calls.cancel_on_end(broken.cancel):
        with calls.running("move_direction"), calls.cancel_on_end(good.cancel):
            with caplog.at_level(logging.WARNING):
                assert calls.stop() == ["find_person", "move_direction"]
    assert (broken.cancels, good.cancels) == (1, 1)
    assert "action client is gone" in caplog.text


# ---------------------------------------------------------------- новая команда


def test_new_command_preempts_older_calls_when_it_takes_the_wheel():
    calls = mc.MotionCalls()
    with calls.running("find_person"):
        with calls.running("navigate_to_waypoint"):
            assert calls.claim() is None
            assert calls.ended() is None, "новую команду старый вызов не вытесняет"
        assert calls.ended() == ao.NAV_PREEMPTED
        assert calls.claim() == ao.NAV_PREEMPTED, "руль у новой команды старый вызов не отбирает"


def test_a_command_that_never_reached_its_goal_preempts_nobody():
    """«Езжай в холл», а точки нет или руль занят: до цели не дошло - поиск идёт дальше."""
    calls = mc.MotionCalls()
    with calls.running("find_person"):
        with calls.running("navigate_to_waypoint"):
            pass
        assert calls.ended() is None and calls.claim() is None


def test_an_older_call_cannot_take_the_wheel_from_a_newer_one():
    calls = mc.MotionCalls()
    with calls.running("find_person") as older:
        with calls.running("navigate_to_waypoint") as newer:
            assert calls.claim() is None
            with _inside(older):
                assert calls.claim() == ao.NAV_PREEMPTED
            assert newer.ended is None


def test_a_new_command_on_its_way_to_the_goal_survives_the_next_goal_of_an_older_call():
    """Новая команда ещё проверяет точку, а поиск шлёт следующую цель: новая не кончена и возьмёт руль сама."""
    calls = mc.MotionCalls()
    with calls.running("find_person") as older:
        with calls.running("navigate_to_waypoint"):
            with _inside(older):
                assert calls.claim() is None
            assert calls.claim() is None
        assert calls.ended() == ao.NAV_PREEMPTED


def test_a_stopped_call_stays_stopped_when_a_new_command_comes():
    """О «стой» человеку докладывают, о вытеснении - нет: вид исхода от следующей команды не меняется."""
    calls = mc.MotionCalls()
    with calls.running("find_person"):
        calls.stop()
        with calls.running("navigate_to_waypoint"):
            assert calls.claim() is None
        assert calls.ended() == ao.NAV_CANCELED


@pytest.mark.parametrize("nav2_replaces, cancels", [(True, 0), (False, 1)])
def test_only_a_goal_nav2_would_not_replace_is_cancelled_by_the_new_command(nav2_replaces, cancels):
    """Поездку Nav2 меняет на новую без остановки; поворот и шаг шли бы рядом с новой поездкой."""
    calls, goal = mc.MotionCalls(), _Goal()
    with calls.running("move_direction"), calls.cancel_on_end(goal.cancel, nav2_replaces=nav2_replaces):
        with calls.running("navigate_to_waypoint"):
            assert calls.claim() is None
        assert goal.cancels == cancels


# ---------------------------------------------------------------- учёт


def test_outside_of_a_call_everything_is_as_before():
    """Тул, запущенный мимо ``mcp_server`` (тест, прямой вызов), учёта не имеет."""
    calls, goal = mc.MotionCalls(), _Goal()
    assert calls.ended() is None and calls.claim() is None
    with calls.cancel_on_end(goal.cancel):
        assert calls.stop() == [] and goal.cancels == 0


def test_a_call_is_seen_only_by_its_own_thread():
    calls = mc.MotionCalls()
    seen = {}

    def other():
        seen["ended"], seen["claim"] = calls.ended(), calls.claim()
        with calls.running("navigate_to_waypoint"):
            seen["new"] = calls.claim()

    with calls.running("find_person"):
        calls.stop()
        thread = threading.Thread(target=other)
        thread.start()
        thread.join(timeout=5.0)
        assert seen == {"ended": None, "claim": None, "new": None}
        assert calls.ended() == ao.NAV_CANCELED


def test_a_crashed_call_leaves_the_register():
    calls = mc.MotionCalls()
    with pytest.raises(RuntimeError):
        with calls.running("find_person"), calls.cancel_on_end(_Goal().cancel):
            raise RuntimeError("nav2 down")
    assert calls.stop() == [] and calls.ended() is None


def test_cancel_is_called_outside_of_the_lock():
    """Отмена уходит в rclpy и может вернуться в учёт из того же потока - взаимной блокировки нет."""
    calls, nested = mc.MotionCalls(), []

    def cancel():
        nested.append(calls.ended())
        with calls.running("move_direction"):
            nested.append("замок свободен")

    def scenario():
        with calls.running("find_person"), calls.cancel_on_end(cancel):
            calls.stop()

    thread = threading.Thread(target=scenario, daemon=True)
    thread.start()
    thread.join(timeout=5.0)
    assert not thread.is_alive() and nested == [ao.NAV_CANCELED, "замок свободен"]


# ---------------------------------------------------------------- исход остановленного вызова


def _failure(kind, **extra):
    outcome = ao.nav_outcome(kind)
    data = {**ao.nav_data(kind), **extra}
    return MCPToolResult(success=False, error=outcome.error, message=outcome.message, data=data)


def _run_and_stop(result):
    def execute():
        assert mc.CALLS.stop() == ["find_person"]
        return result

    return mc.run("find_person", execute)


@pytest.mark.parametrize("kind", [ao.NAV_ABORTED, ao.NAV_TIMEOUT, ao.NAV_REJECTED, "person_not_found"])
def test_a_failure_after_stop_is_canceled(kind):
    """«Стой», пока поиск смотрит, кончается «не нашёл», а снятая поездка - ABORTED: человеку это «остановился»."""
    data = {kn.NAV_OUTCOME_FIELD: kind, "reason": kind, "places_checked": 1}
    res = _run_and_stop(MCPToolResult(success=False, error="не нашёл", message="Не нашёл: Максим", data=data))
    canceled = ao.nav_outcome(ao.NAV_CANCELED)
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_CANCELED
    assert res.data["reason"] == ao.NAV_CANCELED and res.data[mc.STOPPED_FROM_FIELD] == kind
    assert (res.error, res.message) == (canceled.error, canceled.message)
    assert res.data["places_checked"] == 1, "остальные данные исхода остаются"


def test_a_turn_cut_by_stop_does_not_say_it_is_blocked():
    """``spin``, снятый через полсекунды, похож на «тесно»: ``behavior_server`` закрывает его раньше срока."""
    res = _run_and_stop(_failure(ao.NAV_ABORTED, blocked=True, behavior="spin", elapsed_s=0.5))
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_CANCELED and res.data[mc.STOPPED_FROM_FIELD] == ao.NAV_ABORTED
    assert "blocked" not in res.data and res.data["behavior"] == "spin"


def test_a_failure_without_an_outcome_kind_keeps_its_text():
    res = _run_and_stop(MCPToolResult(success=False, error="Точка «холл» не найдена"))
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_CANCELED
    assert res.data[mc.STOPPED_FROM_FIELD] == "Точка «холл» не найдена"


@pytest.mark.parametrize(
    "kind", [ao.NAV_CANCELED, ao.NAV_PREEMPTED, ao.NAV_LOCALIZATION_GUARD, ao.NAV_GOAL_STALLED]
)
def test_a_reason_more_important_than_stop_is_kept(kind):
    """Цель снял сторож (робот не знает, где стоит; путь закрыт) - это и надо сказать, а не «остановился»."""
    given = _failure(kind)
    error, message, data = given.error, given.message, dict(given.data)
    res = _run_and_stop(given)
    assert (res.error, res.message, res.data) == (error, message, data)


def test_a_trip_that_arrived_before_stop_stays_a_success():
    res = _run_and_stop(MCPToolResult(success=True, message="Приехал", data=ao.nav_data(ao.NAV_SUCCEEDED)))
    assert res.success is True and res.message == "Приехал" and mc.STOPPED_FROM_FIELD not in res.data


def test_a_preempted_call_and_a_call_nobody_ended_return_their_own_result():
    def overtaken():
        mc.run("navigate_to_waypoint", mc.CALLS.claim)
        return _failure(ao.NAV_ABORTED)

    for execute in (overtaken, lambda: _failure(ao.NAV_ABORTED)):
        res = mc.run("find_person", execute)
        assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_ABORTED and mc.STOPPED_FROM_FIELD not in res.data


# ---------------------------------------------------------------- кто на учёте


def test_the_owner_registers_motion_tools_only():
    """Учёт ведёт ``MotionOwner.run`` - через него ``mcp_server`` исполняет каждый тул."""
    owner = mo.MotionOwner(lambda tool: tool == "find_person")

    def run(tool):
        return owner.run("dialogue_node", tool, "turn-1", False, mc.CALLS.stop, lambda *_: "refused")

    assert run("find_person") == ["find_person"]
    assert run("speak_text") == [], "«стой» речи не касается"
    assert mc.CALLS.stop() == []


# ---------------------------------------------------------------- «стой» из диалога


@pytest.fixture
def groups(monkeypatch):
    """``rclpy.callback_groups``: каждый вызов - новая группа."""
    module = types.ModuleType("rclpy.callback_groups")
    module.MutuallyExclusiveCallbackGroup = lambda: object()
    if "rclpy" not in sys.modules:
        monkeypatch.setitem(sys.modules, "rclpy", types.ModuleType("rclpy"))
    monkeypatch.setitem(sys.modules, "rclpy.callback_groups", module)
    return module


def _intent(kind, args_json="{}"):
    from rob_box_dialog_msgs.msg import Intent

    message = Intent()
    message.kind, message.args_json = kind, args_json
    return message


def _attached():
    node = MagicMock()
    assert mc.attach(node) is node.create_subscription.return_value
    (_type, topic, on_intent, _qos), kwargs = node.create_subscription.call_args
    return node, topic, on_intent, kwargs


def test_the_node_listens_to_the_decided_intents_in_its_own_group(groups):
    """Группа по умолчанию у узла одна: «стой» ждал бы чужой обработчик."""
    _node, topic, _on_intent, kwargs = _attached()
    assert topic == mc.INTENT_TOPIC == "/dialog/intent"
    assert kwargs["callback_group"] is not None


def test_stop_motion_intent_ends_the_running_calls_and_is_logged(groups):
    node, _topic, on_intent, _kwargs = _attached()
    on_intent(_intent("stop_motion", json.dumps({"text": "стой", "entities": {}}, ensure_ascii=False)))
    node.get_logger.return_value.info.assert_not_called()

    def searching():
        on_intent(_intent("stop_motion"))
        return mc.CALLS.ended()

    assert mc.run("find_person", searching) == ao.NAV_CANCELED
    (line,), _ = node.get_logger.return_value.info.call_args
    assert "find_person" in line and "стой" in line


@pytest.mark.parametrize("kind, args_json", [("move", "{}"), ("follow", "{}"), ("dance", "{}"), ("stop_motion", "{")])
def test_other_intents_and_broken_ones_stop_nobody(groups, kind, args_json):
    _node, _topic, on_intent, _kwargs = _attached()

    def searching():
        on_intent(_intent(kind, args_json))
        return mc.CALLS.ended()

    assert mc.run("find_person", searching) is None
