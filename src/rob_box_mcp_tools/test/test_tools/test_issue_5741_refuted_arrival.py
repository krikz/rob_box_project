"""#5741: успех Nav2, который опровергает его же обратная связь, - не прибытие.

Nav2 Humble закрывает цель как SUCCEEDED, когда её ``follow_path`` отменили извне: узел дерева поведения на «отменено»
отвечает успехом. Стенд HIL 14.12.2026, образ робота: вторая команда поверх поездки получила «Уже стою на точке вахта»
через 0.055 с - робот стоял в 12 м от точки, обратная связь Nav2 за эту цель говорила о 41.4 м пути (в ответе тула -
наибольший остаток пути; последний тогда не записывался).

Тесты - поведение слоя на фейках action-клиента и часов, без ROS.
"""

import importlib.util
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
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


# ---------------------------------------------------------------- правило


@pytest.mark.unit
@pytest.mark.parametrize(
    "remaining_m, feedback_age_s, refuted",
    [
        (41.447, 0.005, True),  # числа стенда 14.12: «Уже стою на точке вахта» в 12 м от неё
        (26.0, 0.1, True),  # follow_path отменили посреди поездки
        (None, None, False),  # обратной связи не было - верим Nav2 (#4344: робот уже стоял на точке)
        (0.0, 0.01, False),
        (0.25, 0.01, False),  # допуск цели
        (1.25, 0.01, False),  # ровно допуск с запасом
        (1.26, 0.01, True),
        (26.0, 2.0, True),  # ровно на границе свежести
        (26.0, 2.01, False),  # обратная связь отстала - не свидетель
        (26.0, None, False),
        (None, 0.1, False),
        (float("nan"), 0.1, False),
    ],
)
def test_success_is_refuted_only_by_fresh_feedback_with_path_left(remaining_m, feedback_age_s, refuted):
    assert ao.arrival_refuted(remaining_m, feedback_age_s) is refuted


@pytest.mark.unit
def test_slack_covers_what_the_robot_drives_while_feedback_is_fresh():
    """Скорость Nav2 на роботе - до 0.2 м/с: за время свежести обратной связи робот проезжает меньше запаса."""
    assert 0.2 * ao.NAV_FEEDBACK_FRESH_S < ao.NAV_ARRIVAL_SLACK_M <= 2.0


# ---------------------------------------------------------------- фейки


class _Future:
    def __init__(self, result):
        self._result = result

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self._result


class _Clock:
    """Часы модуля: стоят, пока сценарий поездки их не подвинет."""

    def __init__(self):
        self.now = 1000.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


def _feedback(distance):
    return types.SimpleNamespace(feedback=types.SimpleNamespace(distance_remaining=distance))


class _GoalHandle:
    """Принятая цель: обратная связь приходит между принятием и результатом, как у Nav2.

    ``script`` - пары ``(секунда поездки, остаток пути)``; результат готов на секунде ``elapsed``.
    """

    accepted = True

    def __init__(self, clock, status, script, elapsed):
        self.goal_id = types.SimpleNamespace(uuid=[7] * 16)
        self._clock, self._status, self._script, self._elapsed = clock, status, list(script), elapsed
        self.on_feedback = None
        self.cancel_calls = 0

    def get_result_async(self):
        started = self._clock.now
        for at, distance in self._script:
            self._clock.now = started + at
            self.on_feedback(_feedback(distance))
        self._clock.now = started + self._elapsed
        return _Future(types.SimpleNamespace(status=self._status))

    def cancel_goal_async(self):
        self.cancel_calls += 1


class _NavClient:
    def __init__(self, handle):
        self.handle = handle

    def wait_for_server(self, timeout_sec=0.0):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        self.handle.on_feedback = feedback_callback
        return _Future(self.handle)


class _Halt:
    def __init__(self):
        self.calls = []

    def __call__(self, reason, rounds=2):
        self.calls.append(reason)
        return ao.CANCEL_CONFIRMED


def _go(nav, monkeypatch, elapsed, script, status=ao.GOAL_STATUS_SUCCEEDED, **kwargs):
    clock = _Clock()
    monkeypatch.setattr(nav, "time", clock)
    halt, node = _Halt(), MagicMock()
    client = _NavClient(_GoalHandle(clock, status, script, elapsed))
    result = nav._send_nav_goal(client, node, 1.0, 2.0, 0.0, halt=halt, **kwargs)
    return result, halt, node


def _warnings(node):
    return [call.args[0] for call in node.get_logger.return_value.warning.call_args_list]


def _arrival_lines(node):
    lines = [call.args[0] for call in node.get_logger.return_value.info.call_args_list]
    return [line for line in lines if "SUCCEEDED" in line]


# ---------------------------------------------------------------- слой поездки


@pytest.mark.unit
def test_instant_success_with_the_whole_path_left_is_not_an_arrival(nav, monkeypatch):
    """Как на стенде 14.12: SUCCEEDED через 0.055 с, обратная связь - 41.4 м до цели. Не «уже стою», а «не доехал»."""
    script = [(0.010, 0.0), (0.030, 41.447), (0.050, 41.447)]
    result, halt, node = _go(nav, monkeypatch, 0.055, script, ceiling=900.0)
    assert result.success is False
    assert result.data["outcome"] == ao.NAV_ABORTED and result.data["reason"] == ao.NAV_ABORTED
    assert result.data["refuted_success"] is True
    assert result.data["remaining_m"] == 41.447 and result.data["feedback_age_s"] == pytest.approx(0.005)
    assert result.data["start_distance_m"] == 41.447 and result.data["elapsed_s"] == pytest.approx(0.055)
    assert result.data["deadline_s"] == pytest.approx(429.5)  # 41.447 / 0.10 + 15
    assert kn.NAV_ARRIVAL_FIELD not in result.data
    assert result.message == "Не доехал: навигация прервана"
    assert "SUCCEEDED" in result.error and "41.4 м" in result.error
    # Гасить нечего: робота уже остановил тот, кто отменил follow_path; повторная отмена сняла бы следующую цель.
    assert halt.calls == [] and "controller_halt" not in result.data
    assert len(_warnings(node)) == 1 and _warnings(node)[0].startswith("#5741 Nav2 ответил SUCCEEDED")
    assert _arrival_lines(node) == []  # строка приезда - только у настоящего приезда


@pytest.mark.unit
def test_success_in_the_middle_of_a_trip_is_not_an_arrival(nav, monkeypatch):
    """follow_path отменили через 100 с пути: времени на дорогу хватило бы, а до цели ещё 26 м."""
    script = [(0.5, 41.4), (50.0, 33.0), (99.95, 26.0)]
    result, halt, _ = _go(nav, monkeypatch, 100.0, script, ceiling=900.0)
    assert result.success is False and result.data["outcome"] == ao.NAV_ABORTED
    assert result.data["refuted_success"] is True and result.data["remaining_m"] == 26.0
    assert result.data["feedback_age_s"] == pytest.approx(0.05) and result.data["elapsed_s"] == pytest.approx(100.0)
    assert halt.calls == []


@pytest.mark.unit
def test_arrival_after_a_dropped_detour_is_an_arrival(nav, monkeypatch):
    """Nav2 строил объезд в 41 м и бросил его: робот доехал за 20 с по короткому пути - это прибытие."""
    script = [(0.5, 5.0), (3.0, 41.0), (6.0, 3.0), (19.9, 0.2)]
    result, _, node = _go(nav, monkeypatch, 20.0, script, ceiling=900.0)
    assert result.success is True and result.data[kn.NAV_ARRIVAL_FIELD] == kn.NAV_ARRIVED
    assert result.data["start_distance_m"] == 41.0 and "refuted_success" not in result.data
    assert _warnings(node) == []


@pytest.mark.unit
def test_stale_feedback_does_not_refute_success(nav, monkeypatch):
    """Обратная связь встала за 10 с до результата: что было дальше, не знаем - верим Nav2, как раньше."""
    result, _, node = _go(nav, monkeypatch, 100.0, [(0.5, 41.4), (90.0, 26.0)], ceiling=900.0)
    assert result.success is True and result.data[kn.NAV_ARRIVAL_FIELD] == kn.NAV_ARRIVED
    assert _warnings(node) == []


@pytest.mark.unit
def test_quick_success_without_feedback_still_means_the_robot_was_there(nav, monkeypatch):
    """#4344: робот стоит на точке, Nav2 отвечает успехом за 30 мс, обратной связи нет - это «уже стою»."""
    result, halt, node = _go(nav, monkeypatch, 0.03, [])
    assert result.success is True and result.data[kn.NAV_ARRIVAL_FIELD] == kn.NAV_ALREADY_THERE
    assert "refuted_success" not in result.data and halt.calls == []
    assert _arrival_lines(node) == ["[navigate_to_pose] SUCCEEDED за 0.0 с, обратной связи не было"]


@pytest.mark.unit
@pytest.mark.parametrize("distances", [[0.0], [0.0, 0.12], [0.25], [1.25]])
def test_quick_success_next_to_the_goal_is_already_there(nav, monkeypatch, distances):
    script = [(0.01 * (number + 1), distance) for number, distance in enumerate(distances)]
    result, _, _ = _go(nav, monkeypatch, 0.03, script)
    assert result.success is True and result.data[kn.NAV_ARRIVAL_FIELD] == kn.NAV_ALREADY_THERE


@pytest.mark.unit
def test_trip_that_ends_at_the_goal_is_an_arrival(nav, monkeypatch):
    script = [(0.2, 0.0), (1.0, 36.422), (80.0, 12.0), (140.5, 0.3)]
    result, _, node = _go(nav, monkeypatch, 140.6, script, ceiling=900.0)
    assert result.success is True and result.data[kn.NAV_ARRIVAL_FIELD] == kn.NAV_ARRIVED
    assert result.data["start_distance_m"] == 36.422 and "refuted_success" not in result.data
    assert _warnings(node) == []
    assert _arrival_lines(node) == [
        "[navigate_to_pose] SUCCEEDED за 140.6 с, "
        "последняя обратная связь: до цели 0.30 м пути, за 0.10 с до результата"
    ]


@pytest.mark.unit
def test_real_abort_is_still_halted_as_before(nav, monkeypatch):
    """Правило касается только успеха: настоящий ABORTED по-прежнему гасит контроллер (#4435)."""
    result, halt, _ = _go(nav, monkeypatch, 0.055, [(0.03, 41.447)], status=ao.GOAL_STATUS_ABORTED)
    assert result.data["outcome"] == ao.NAV_ABORTED and "refuted_success" not in result.data
    assert halt.calls == [ao.NAV_ABORTED] and result.data["controller_halt"] == ao.CANCEL_CONFIRMED


@pytest.mark.unit
def test_refuted_success_reaches_the_dialog_as_not_reached(nav, monkeypatch):
    """Исход - один из тех, для которых у ядра есть фраза «Не доехал до точки …»."""
    result, _, _ = _go(nav, monkeypatch, 0.0, [(0.0, 5.35)])
    assert result.data["refuted_success"] is True
    assert result.data["outcome"] in kn.NAV_FAILURE_OUTCOMES


# ---------------------------------------------------------------- запись обратной связи


@pytest.mark.unit
def test_feedback_keeps_the_last_distance_and_when_it_came(nav, monkeypatch):
    clock = _Clock()
    monkeypatch.setattr(nav, "time", clock)
    distances, latest = [], []
    on_feedback = nav._distance_feedback(distances, latest)
    assert nav._last_feedback(latest, clock.now) == (None, None)
    for seconds, value in [(1.0, 0.0), (2.0, 41.4), (3.0, 41.2)]:
        clock.now = 1000.0 + seconds
        on_feedback(_feedback(value))
    clock.now = 1010.0
    on_feedback(types.SimpleNamespace())  # сообщение без обратной связи записи не трогает
    on_feedback(_feedback(None))
    assert distances == [41.4] and latest == [41.2, 1003.0]
    assert nav._last_feedback(latest, 1003.5) == (41.2, 0.5)
    assert nav._last_feedback(latest, 1002.0) == (41.2, 0.0)  # часы не идут назад - возраст не отрицательный
