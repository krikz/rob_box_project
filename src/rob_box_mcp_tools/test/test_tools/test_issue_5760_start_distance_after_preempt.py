"""#5760: поездка, начатая поверх другой, не меряет свой путь остатком пути прежней цели.

``distance_remaining`` в обратной связи ``navigate_to_pose`` Nav2 считает по пути, который лежит на доске дерева
поведения. Когда новая цель вытесняет прежнюю, дерево продолжает работать, а путь на доске остаётся от прежней цели,
пока планировщик (раз в секунду) не положит новый. Стенд HIL 14.12.2026, сценарий ``cB3``: до «вахты» по прямой
12.4 м, поездка заняла 115.8 с, а тул записал путь 41.272 м (остаток до «аудитории 212») и срок 427.7 с.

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


class _Clock:
    def __init__(self):
        self.now = 1000.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


def _feedback(distance):
    return types.SimpleNamespace(feedback=types.SimpleNamespace(distance_remaining=distance))


def _feed(nav, monkeypatch, script):
    """Обратная связь по сценарию ``(секунда от первой обратной связи, остаток пути)`` -> путь в начале поездки."""
    clock = _Clock()
    monkeypatch.setattr(nav, "time", clock)
    distances, latest = [], []
    on_feedback = nav._distance_feedback(distances, latest)
    for at, value in script:
        clock.now = 1000.0 + at
        on_feedback(_feedback(value))
    return ao.start_distance(distances), latest


# ---------------------------------------------------------------- запись обратной связи


@pytest.mark.unit
def test_goal_over_another_takes_its_own_path_not_the_rest_of_the_old_one(nav, monkeypatch):
    """Числа стенда 14.12, ``cB3``: первые обратные связи несут 41.3 м прежней цели, через секунду - свои 13.4 м."""
    script = [(0.0, 41.272), (0.4, 41.20), (0.9, 41.15), (1.0, 13.4), (1.5, 13.35), (60.0, 6.0), (115.0, 0.2)]
    path, latest = _feed(nav, monkeypatch, script)
    assert path == 13.4
    assert latest == [0.2, 1115.0]  # последняя обратная связь (#5741) пишется как раньше


@pytest.mark.unit
def test_path_that_nav2_rebuilt_longer_after_the_drop_still_grows(nav, monkeypatch):
    """После сброса - прежнее правило: путь в начале растёт, если Nav2 перестроил его длиннее (объезд)."""
    path, _ = _feed(nav, monkeypatch, [(0.0, 41.272), (1.0, 13.4), (2.0, 13.2), (40.0, 19.0), (41.0, 18.9)])
    assert path == 19.0


@pytest.mark.unit
def test_empty_path_between_the_old_and_the_new_one_is_not_the_answer(nav, monkeypatch):
    """Между прежним путём и своим обратная связь бывает нулём (путь ещё не посчитан): итог - свой путь."""
    path, _ = _feed(nav, monkeypatch, [(0.0, 41.272), (0.6, 0.0), (1.1, 13.4), (1.2, 13.38)])
    assert path == 13.4


@pytest.mark.unit
def test_path_cut_short_in_the_middle_of_a_trip_keeps_the_longest(nav, monkeypatch):
    """Объезд сняли на сотой секунде: срок считается от старта, и тот путь робот уже ехал - наибольшее остаётся."""
    path, _ = _feed(nav, monkeypatch, [(0.0, 0.0), (1.0, 20.0), (50.0, 15.0), (100.0, 4.0), (130.0, 0.2)])
    assert path == 20.0


@pytest.mark.unit
def test_drop_counts_only_while_the_trip_starts_and_only_when_it_is_a_jump(nav, monkeypatch):
    settle, jump = nav._START_SETTLE_SEC, nav._START_JUMP_M
    # Ровно на границах: скачок ровно в порог - ещё езда и шум пути; ровно на краю окна - ещё начало.
    assert _feed(nav, monkeypatch, [(0.0, 30.0), (1.0, 30.0 - jump)])[0] == 30.0
    assert _feed(nav, monkeypatch, [(0.0, 30.0), (1.0, 30.0 - jump - 0.01)])[0] == pytest.approx(30.0 - jump - 0.01)
    assert _feed(nav, monkeypatch, [(0.0, 30.0), (settle, 12.0)])[0] == 12.0
    assert _feed(nav, monkeypatch, [(0.0, 30.0), (settle + 0.01, 12.0)])[0] == 30.0
    # Окно идёт от первой обратной связи цели, а не от каждого сообщения.
    assert _feed(nav, monkeypatch, [(0.0, 30.0), (settle - 0.5, 29.9), (settle + 0.5, 12.0)])[0] == 30.0


@pytest.mark.unit
def test_window_and_jump_fit_the_planner_and_the_robot(nav):
    """Окно длиннее периода планировщика Nav2 (1 с) с запасом; за окно робот под Nav2 (до 0.2 м/с) проезжает меньше
    порога скачка - езда сбросом не станет."""
    assert 2.0 <= nav._START_SETTLE_SEC <= 5.0
    assert 0.2 * nav._START_SETTLE_SEC < nav._START_JUMP_M <= 2.0


# ---------------------------------------------------------------- слой поездки


class _Future:
    def __init__(self, result):
        self._result = result

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self._result


class _GoalHandle:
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


def _go(nav, monkeypatch, elapsed, script, **kwargs):
    clock = _Clock()
    monkeypatch.setattr(nav, "time", clock)
    client = _NavClient(_GoalHandle(clock, ao.GOAL_STATUS_SUCCEEDED, script, elapsed))
    return nav._send_nav_goal(client, MagicMock(), 1.0, 2.0, 0.0, halt=MagicMock(), **kwargs)


@pytest.mark.unit
def test_trip_over_another_reports_its_own_path_and_deadline(nav, monkeypatch):
    """Поездка Б из ``cB3``: в ответе тула путь 13.4 м и срок 149 с, а не 41.272 м и 427.7 с прежней цели."""
    script = [(0.05, 41.272), (0.5, 41.2), (1.0, 13.4), (60.0, 6.0), (115.7, 0.2)]
    result = _go(nav, monkeypatch, 115.771, script, ceiling=900.0)
    assert result.success is True and result.data[kn.NAV_ARRIVAL_FIELD] == kn.NAV_ARRIVED
    assert result.data["start_distance_m"] == 13.4
    assert result.data["deadline_s"] == pytest.approx(149.0)  # 13.4 / 0.10 + 15
    assert ao.trip_deadline_s(41.272, 900.0) == pytest.approx(427.72)  # так было


@pytest.mark.unit
def test_trip_over_another_to_the_spot_under_the_robot_is_already_there(nav, monkeypatch):
    """Новая цель - там, где робот стоит: после вытеснения «путь в начале» был бы 41 м и приезд назвался бы
    ``arrived``. Свой путь - 0.1 м: это «уже стою» (#4344)."""
    result = _go(nav, monkeypatch, 1.6, [(0.05, 41.272), (0.9, 41.2), (1.1, 0.1), (1.5, 0.1)], ceiling=900.0)
    assert result.success is True and result.data[kn.NAV_ARRIVAL_FIELD] == kn.NAV_ALREADY_THERE
    assert result.data["start_distance_m"] == 0.1
