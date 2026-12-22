"""#5632: срок поездки к точке — по длине пути, а цель, которую сняла следующая, — не отказ навигации.

Стенд 13.12.2026, этаж 58 м: тул ждал цель 120 с при любом пути и отменял её — робот вставал посреди коридора в 35 м
от точки. Вторая половина: приняв новую цель, Nav2 Humble завершает прежнюю статусом ABORTED; прежний вызов тула на
любой неуспех гасил контроллер (#4435: отмена всех целей ``follow_path``) — то есть уже новую поездку.

Тесты — поведение слоя на фейках action-клиента, часов и темы состояния, без ROS.
"""

import importlib.util
import sys
import threading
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


# ---------------------------------------------------------------- срок по длине пути: формула


@pytest.mark.unit
@pytest.mark.parametrize(
    "path_m, ceiling_s, expected_s",
    [
        (None, 900.0, 120.0),  # обратной связи ещё не было — прежний срок
        (4.7, 900.0, 120.0),  # «вахта» из холла: короткий путь не укорачивает срок
        (10.5, 900.0, 120.0),  # ровно граница: 10.5 / 0.10 + 15 = 120
        (55.0, 900.0, 565.0),  # «аудитория 212» от вахты: 55 / 0.10 + 15
        (88.5, 900.0, 900.0),  # ровно потолок
        (200.0, 900.0, 900.0),  # длиннее потолка не ждём
        (55.0, 120.0, 120.0),  # в пине ядра потолка нет — срок прежний при любом пути
        (55.0, 20.0, 20.0),  # потолок ниже прежнего срока (проба на стенде) — действует он
        (float("nan"), 900.0, 120.0),
        (-3.0, 900.0, 120.0),
        (0.0, 900.0, 120.0),
    ],
)
def test_trip_deadline_follows_the_path_up_to_the_ceiling(path_m, ceiling_s, expected_s):
    assert ao.trip_deadline_s(path_m, ceiling_s) == pytest.approx(expected_s)


@pytest.mark.unit
def test_trip_ceiling_comes_from_the_dialog_core(monkeypatch):
    assert ao.trip_ceiling_s({}) == kn.TRIP_TOOL_CEILING_S == 900.0
    monkeypatch.setattr(kn, "TRIP_TOOL_CEILING_S", 600)
    ceiling = ao.trip_ceiling_s({})
    assert ceiling == 600.0 and isinstance(ceiling, float)


@pytest.mark.unit
@pytest.mark.parametrize(
    "raw, expected_s",
    [("300", 300.0), ("45.5", 45.5), ("", 900.0), ("abc", 900.0), ("0", 900.0), ("-5", 900.0), ("nan", 900.0),
     ("inf", 900.0)],
)
def test_trip_ceiling_environment_wins_only_with_a_sane_number(raw, expected_s):
    assert ao.trip_ceiling_s({ao.TRIP_CEILING_ENV: raw}) == expected_s


@pytest.mark.unit
def test_trip_ceiling_reads_the_process_environment(monkeypatch):
    monkeypatch.setenv(ao.TRIP_CEILING_ENV, "600")
    assert ao.trip_ceiling_s() == 600.0


# ---------------------------------------------------------------- вытеснение: вид исхода


@pytest.mark.unit
def test_preempted_is_a_failure_kind_with_its_own_words():
    assert ao.NAV_PREEMPTED == kn.NAV_PREEMPTED == "preempted"
    outcome = ao.nav_outcome(ao.NAV_PREEMPTED)
    assert outcome.success is False and outcome.kind == "preempted"
    assert "снята" in outcome.message and "preempted" in outcome.error
    assert ao.nav_data(ao.NAV_PREEMPTED) == {"outcome": "preempted", "reason": "preempted"}


# ---------------------------------------------------------------- фейки


class _Future:
    def __init__(self, result, done=True):
        self._result, self._done = result, done

    def add_done_callback(self, callback):
        if self._done:
            callback(self)

    def result(self):
        return self._result


class _LiveFuture:
    """Будущее, которое завершают позже: обратные вызовы срабатывают в момент ``complete``."""

    def __init__(self):
        self._callbacks, self._result, self._done = [], None, False
        self._lock = threading.Lock()

    def add_done_callback(self, callback):
        with self._lock:
            if not self._done:
                self._callbacks.append(callback)
                return
        callback(self)

    def complete(self, result):
        with self._lock:
            self._result, self._done = result, True
            callbacks, self._callbacks = self._callbacks, []
        for callback in callbacks:
            callback(self)

    def result(self):
        return self._result


def _goal_id(number):
    return types.SimpleNamespace(uuid=[number] * 16)


class _GoalHandle:
    def __init__(self, result_future, accepted=True, number=1, on_result_request=None):
        self.accepted, self.goal_id = accepted, _goal_id(number)
        self._result_future, self._on_result_request = result_future, on_result_request
        self.cancel_calls = 0

    def get_result_async(self):
        if self._on_result_request is not None:
            self._on_result_request()
        return self._result_future

    def cancel_goal_async(self):
        self.cancel_calls += 1


class _NavClient:
    def __init__(self, handle=None, send_future=None, feedback=(), on_send=None):
        self.send_future = send_future if send_future is not None else _Future(handle)
        self.feedback, self.on_send, self.sent = list(feedback), on_send, 0

    def wait_for_server(self, timeout_sec=0.0):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        self.sent += 1
        for distance in self.feedback:
            feedback_callback(types.SimpleNamespace(feedback=types.SimpleNamespace(distance_remaining=distance)))
        if self.on_send is not None:
            self.on_send()
        return self.send_future


def _status(status):
    return types.SimpleNamespace(status=status)


def _done_handle(status, **kwargs):
    return _GoalHandle(_Future(_status(status)), **kwargs)


class _Halt:
    def __init__(self):
        self.calls = []

    def __call__(self, reason, rounds=2):
        self.calls.append(reason)
        return ao.CANCEL_CONFIRMED


class _Watch:
    """Фейк сторожа чужих целей: отвечает заданным словом и помнит, о чём спрашивали."""

    def __init__(self, other=False):
        self.other, self.asked = other, []

    def other_active(self, own, wait_sec=0.0):
        self.asked.append((own, wait_sec))
        return self.other

    def busy(self):
        # Смена дерева (#6302 C5, test_issue_6302_nav_tree_switch.py): здесь цели одного дерева — снимать нечего.
        return False


class _Clock:
    """Часы модуля: ``monotonic`` стоит, пока ожидание события их не подвинет."""

    def __init__(self):
        self.now = 5000.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


def _scripted_time(nav, monkeypatch, fire_at=None, on_tick=None):
    """Подставные часы и ``Event`` модуля: ожидание двигает время, событие срабатывает в ``fire_at`` секунд пути."""
    clock = _Clock()
    start = clock.now
    waits = []

    class _Event:
        def __init__(self):
            self._set = False

        def set(self):
            self._set = True

        def wait(self, timeout=None):
            waits.append(timeout)
            clock.now += timeout
            elapsed = clock.now - start
            if on_tick is not None:
                on_tick(elapsed)
            return self._set or (fire_at is not None and elapsed >= fire_at)

    monkeypatch.setattr(nav, "time", clock)
    monkeypatch.setattr(nav, "threading", types.SimpleNamespace(Event=_Event, Lock=threading.Lock))
    return clock, waits


# ---------------------------------------------------------------- ожидание поездки


@pytest.mark.unit
def test_wait_without_ceiling_keeps_the_fixed_timeout(nav, monkeypatch):
    """``move_direction`` и прочие вызовы без потолка ждут постоянный срок одним ожиданием, как до #5632."""
    clock, waits = _scripted_time(nav, monkeypatch)
    finished, deadline = nav._wait_trip(_Future(None, done=False), [55.0], clock.now, 60.0, None)
    assert (finished, deadline) == (False, 60.0)
    assert waits == [60.0]


@pytest.mark.unit
def test_hil_pace_stretches_the_deadline_on_the_stand(nav, monkeypatch):
    """Стенд HIL (``/hil/state`` rtf 0,8): срок 60 с → 75 с; путь 30 м (315 с) → 393,75 с. В бою множитель 1."""
    monkeypatch.setattr(nav.hil_pace, "PACE", types.SimpleNamespace(factor=lambda: 1.25))
    clock, waits = _scripted_time(nav, monkeypatch)
    finished, deadline = nav._wait_trip(_Future(None, done=False), [], clock.now, 60.0, None)
    assert (finished, deadline) == (False, 75.0) and waits == [75.0]
    clock, _ = _scripted_time(nav, monkeypatch)
    finished, deadline = nav._wait_trip(_Future(None, done=False), [30.0], clock.now, 120.0, 900.0)
    assert (finished, deadline) == (False, pytest.approx(393.75))


@pytest.mark.unit
def test_wait_without_feedback_ends_at_the_old_deadline(nav, monkeypatch):
    clock, waits = _scripted_time(nav, monkeypatch)
    started = clock.now
    finished, deadline = nav._wait_trip(_Future(None, done=False), [], started, 120.0, 900.0)
    assert (finished, deadline) == (False, 120.0)
    assert clock.now - started == pytest.approx(120.0)
    assert len(waits) == 120 and set(waits) == {nav._TRIP_WAIT_SLICE_SEC}


@pytest.mark.unit
def test_wait_lasts_as_long_as_the_path_needs(nav, monkeypatch):
    """55 м пути: срок 565 с; исход на 400-й секунде — дождались (до #5632 цель отменялась на 120-й)."""
    distances = []
    clock, _ = _scripted_time(
        nav, monkeypatch, fire_at=400.0, on_tick=lambda elapsed: distances.append(55.0) if elapsed == 2.0 else None
    )
    started = clock.now
    finished, deadline = nav._wait_trip(_Future(None, done=False), distances, started, 120.0, 900.0)
    assert (finished, deadline) == (True, 565.0)
    assert clock.now - started == pytest.approx(400.0)


@pytest.mark.unit
def test_wait_grows_when_nav2_replans_a_longer_path(nav, monkeypatch):
    """Путь 30 м (срок 315 с), на 200-й секунде Nav2 перестроил его на 80 м (срок 815 с): ждём до нового срока."""
    distances = []

    def on_tick(elapsed):
        if elapsed == 1.0:
            distances.append(30.0)
        if elapsed == 200.0:
            distances.append(80.0)

    clock, _ = _scripted_time(nav, monkeypatch, on_tick=on_tick)
    started = clock.now
    finished, deadline = nav._wait_trip(_Future(None, done=False), distances, started, 120.0, 900.0)
    assert (finished, deadline) == (False, 815.0)
    assert clock.now - started == pytest.approx(815.0)


@pytest.mark.unit
def test_wait_with_the_old_ceiling_ignores_the_path(nav, monkeypatch):
    clock, _ = _scripted_time(nav, monkeypatch)
    finished, deadline = nav._wait_trip(_Future(None, done=False), [55.0], clock.now, 120.0, 120.0)
    assert (finished, deadline) == (False, 120.0)


@pytest.mark.unit
def test_wait_returns_at_once_for_a_finished_goal(nav, monkeypatch):
    finished, deadline = nav._wait_trip(_Future(_status(ao.GOAL_STATUS_SUCCEEDED)), [4.0], nav.time.monotonic(), 120.0, 900.0)
    assert (finished, deadline) == (True, 120.0)


# ---------------------------------------------------------------- данные исхода: срок и путь


def _go(nav, client, halt=None, **kwargs):
    return nav._send_nav_goal(client, MagicMock(), 1.0, 2.0, 0.0, halt=halt, **kwargs)


@pytest.mark.unit
def test_timeout_reports_the_deadline_and_the_path_it_came_from(nav, monkeypatch):
    _scripted_time(nav, monkeypatch)
    handle = _GoalHandle(_Future(None, done=False))
    halt = _Halt()
    result = _go(nav, _NavClient(handle, feedback=[0.0, 55.0, 54.2]), halt, ceiling=900.0)
    assert result.success is False and result.data["outcome"] == ao.NAV_TIMEOUT
    assert result.data["deadline_s"] == 565.0 and result.data["start_distance_m"] == 55.0
    assert handle.cancel_calls == 1 and halt.calls == [ao.NAV_TIMEOUT]
    assert result.data["controller_halt"] == ao.CANCEL_CONFIRMED


@pytest.mark.unit
def test_success_reports_the_deadline_that_applied(nav, monkeypatch):
    # Последняя обратная связь - у цели: успех с остатком пути в 55 м - не прибытие (#5741). Приходит она в конце
    # поездки: упади остаток до 0.1 м в первые секунды, это был бы путь прежней цели, а не этой поездки (#5760).
    clock = _Clock()
    monkeypatch.setattr(nav, "time", clock)
    client = _NavClient(_done_handle(ao.GOAL_STATUS_SUCCEEDED))

    def trip(goal, feedback_callback=None):
        for seconds, distance in [(0.0, 55.0), (540.0, 0.1)]:
            clock.now += seconds
            feedback_callback(types.SimpleNamespace(feedback=types.SimpleNamespace(distance_remaining=distance)))
        return client.send_future

    client.send_goal_async = trip
    result = _go(nav, client, ceiling=900.0)
    assert result.success is True
    assert result.data["deadline_s"] == 565.0 and result.data["start_distance_m"] == 55.0


# ---------------------------------------------------------------- вытеснение следующей целью тула


@pytest.mark.unit
@pytest.mark.parametrize("status", [ao.GOAL_STATUS_ABORTED, ao.GOAL_STATUS_CANCELED, ao.GOAL_STATUS_UNKNOWN])
def test_goal_replaced_by_the_next_tool_goal_is_preempted_and_does_not_halt(nav, status):
    """После нашей цели тулы отправили следующую: наш неуспех — вытеснение, контроллер ведёт уже её."""
    handle = _done_handle(status, on_result_request=nav._GOAL_LEDGER.sent)
    halt, node = _Halt(), MagicMock()
    result = nav._send_nav_goal(_NavClient(handle), node, 1.0, 2.0, 0.0, halt=halt)
    assert result.success is False
    assert result.data == {"outcome": "preempted", "reason": "preempted", "preempted_by": nav.PREEMPTED_BY_TOOL}
    assert halt.calls == [] and "controller_halt" not in result.data
    assert result.message == "Прежняя цель снята: еду по новой команде"
    lines = [call.args[0] for call in node.get_logger.return_value.info.call_args_list]
    assert any(line.startswith("#5632 цель снята новой (tool_goal") for line in lines)


@pytest.mark.unit
def test_next_goal_that_nav2_refused_preempts_nobody(nav):
    """Следующую цель Nav2 не принял: наш ABORTED — настоящий отказ, контроллер гасим (#4435)."""

    def refused_goal():
        nav._GOAL_LEDGER.withdrawn(nav._GOAL_LEDGER.sent())

    handle = _done_handle(ao.GOAL_STATUS_ABORTED, on_result_request=refused_goal)
    halt = _Halt()
    result = _go(nav, _NavClient(handle), halt)
    assert result.data["outcome"] == ao.NAV_ABORTED and halt.calls == [ao.NAV_ABORTED]


@pytest.mark.unit
def test_own_refused_goal_leaves_no_mark_for_older_trips(nav):
    """Цель отвергнута или осталась без ответа — метка снята: поездку, что шла до неё, она не вытеснила."""
    older = nav._GOAL_LEDGER.sent()
    rejected = _go(nav, _NavClient(_GoalHandle(_Future(None), accepted=False)), _Halt())
    silent = _go(nav, _NavClient(send_future=_Future(None)), _Halt())
    assert rejected.data["outcome"] == ao.NAV_REJECTED and silent.data["outcome"] == ao.NAV_NO_RESPONSE
    assert nav._GOAL_LEDGER.superseded(older) is False


@pytest.mark.unit
def test_ledger_orders_goals_and_drops_refused_ones(nav):
    ledger = nav.GoalLedger()
    first, second = ledger.sent(), ledger.sent()
    assert ledger.superseded(first) is True and ledger.superseded(second) is False
    ledger.withdrawn(second)
    assert ledger.superseded(first) is False
    third = ledger.sent()
    assert ledger.superseded(first) is True and ledger.superseded(second) is True and ledger.superseded(third) is False
    for _ in range(200):  # сколько бы целей Nav2 ни отверг, идущую поездку они не вытеснили
        refused = ledger.sent()
        ledger.withdrawn(refused)
        ledger.closed(refused)
    assert ledger.superseded(third) is False


@pytest.mark.unit
def test_ledger_remembers_the_newer_goal_until_the_older_call_returns(nav):
    """Вторая цель доехала раньше, чем первый вызов прочёл свой ABORTED: первая всё равно вытеснена."""
    ledger = nav.GoalLedger()
    first, second = ledger.sent(), ledger.sent()
    ledger.closed(second)
    assert ledger.superseded(first) is True
    ledger.closed(first)
    assert ledger._standing == set() and ledger._open == set()  # все вернулись — учёт пуст
    assert ledger.superseded(ledger.sent()) is False


@pytest.mark.unit
def test_every_way_out_of_a_trip_closes_its_mark(nav, monkeypatch):
    """Доехал, отказ, нет ответа, срок, исключение — метка закрыта, учёт не растёт от вызова к вызову."""
    _scripted_time(nav, monkeypatch)
    _go(nav, _NavClient(_done_handle(ao.GOAL_STATUS_SUCCEEDED)), _Halt())
    _go(nav, _NavClient(_done_handle(ao.GOAL_STATUS_ABORTED)), _Halt())
    _go(nav, _NavClient(_GoalHandle(_Future(None), accepted=False)), _Halt())
    _go(nav, _NavClient(send_future=_Future(None)), _Halt())
    _go(nav, _NavClient(_GoalHandle(_Future(None, done=False))), _Halt(), timeout=5.0)

    class _Broken(_NavClient):
        def send_goal_async(self, goal, feedback_callback=None):
            raise RuntimeError("клиент сломан")

    with pytest.raises(RuntimeError):
        _go(nav, _Broken(), _Halt())
    assert nav._GOAL_LEDGER._open == set() and nav._GOAL_LEDGER._standing == set()


# ---------------------------------------------------------------- вытеснение чужой целью (мостик, /goal_pose)


@pytest.mark.unit
def test_goal_replaced_by_a_foreign_goal_is_preempted_and_does_not_halt(nav):
    """Цель с карты мостика поверх поездки тула: у Nav2 в работе чужая цель — её контроллер не трогаем."""
    watch, halt = _Watch(other=True), _Halt()
    result = _go(nav, _NavClient(_done_handle(ao.GOAL_STATUS_ABORTED, number=7)), halt, watch=watch)
    assert result.data == {"outcome": "preempted", "reason": "preempted", "preempted_by": nav.PREEMPTED_BY_FOREIGN}
    assert halt.calls == []
    assert watch.asked == [(bytes([7] * 16), nav._PREEMPT_STATUS_GRACE_SEC)]


@pytest.mark.unit
def test_aborted_goal_with_nav2_idle_is_a_real_failure(nav):
    watch, halt = _Watch(other=False), _Halt()
    result = _go(nav, _NavClient(_done_handle(ao.GOAL_STATUS_ABORTED)), halt, watch=watch)
    assert result.data["outcome"] == ao.NAV_ABORTED and halt.calls == [ao.NAV_ABORTED]
    assert len(watch.asked) == 1


@pytest.mark.unit
@pytest.mark.parametrize("status, kind", [(ao.GOAL_STATUS_CANCELED, ao.NAV_CANCELED), (ao.GOAL_STATUS_UNKNOWN, ao.NAV_UNKNOWN_STATUS)])
def test_foreign_goal_is_asked_about_only_after_aborted(nav, status, kind):
    """CANCELED — это отмена («стоп»), а не приём новой цели: сторожа не спрашиваем, контроллер гасим."""
    watch, halt = _Watch(other=True), _Halt()
    result = _go(nav, _NavClient(_done_handle(status)), halt, watch=watch)
    assert result.data["outcome"] == kind and halt.calls == [kind]
    assert watch.asked == []


@pytest.mark.unit
def test_tool_goal_proof_needs_no_question_to_the_watch(nav):
    watch = _Watch(other=False)
    handle = _done_handle(ao.GOAL_STATUS_ABORTED, on_result_request=nav._GOAL_LEDGER.sent)
    result = _go(nav, _NavClient(handle), _Halt(), watch=watch)
    assert result.data["preempted_by"] == nav.PREEMPTED_BY_TOOL and watch.asked == []


# ---------------------------------------------------------------- сторож чужих целей


def _entry(number, status):
    return types.SimpleNamespace(status=status, goal_info=types.SimpleNamespace(goal_id=_goal_id(number)))


def _array(*entries):
    return types.SimpleNamespace(status_list=list(entries))


@pytest.mark.unit
def test_watch_sees_a_goal_other_than_ours_only_while_it_is_active(nav):
    watch = nav.NavGoalWatch(MagicMock())
    own = bytes([1] * 16)
    assert watch.other_active(own) is False  # состояния ещё не было
    watch.on_status(_array(_entry(1, ao.GOAL_STATUS_EXECUTING)))
    assert watch.other_active(own) is False  # в работе только наша
    watch.on_status(_array(_entry(1, ao.GOAL_STATUS_ABORTED), _entry(2, ao.GOAL_STATUS_EXECUTING)))
    assert watch.other_active(own) is True
    watch.on_status(_array(_entry(1, ao.GOAL_STATUS_ABORTED), _entry(2, ao.GOAL_STATUS_ACCEPTED)))
    assert watch.other_active(own) is True
    for finished in (ao.GOAL_STATUS_SUCCEEDED, ao.GOAL_STATUS_CANCELED, ao.GOAL_STATUS_ABORTED, ao.GOAL_STATUS_CANCELING):
        watch.on_status(_array(_entry(1, ao.GOAL_STATUS_ABORTED), _entry(2, finished)))
        assert watch.other_active(own) is False, finished


@pytest.mark.unit
def test_watch_ignores_an_active_entry_it_cannot_identify(nav):
    watch = nav.NavGoalWatch(MagicMock())
    unreadable = types.SimpleNamespace(status=ao.GOAL_STATUS_EXECUTING, goal_info=types.SimpleNamespace())
    watch.on_status(_array(unreadable, _entry(1, ao.GOAL_STATUS_EXECUTING)))
    assert watch.other_active(bytes([1] * 16)) is False


@pytest.mark.unit
def test_feedback_keeps_one_number_for_the_whole_trip(nav):
    """Обратная связь идёт до 100 раз в секунду, поездка — до 15 минут: копим наибольший путь, а не все сообщения."""
    distances = []
    on_feedback = nav._distance_feedback(distances)
    for value in [0.0, 30.0, 29.5, 28.0, 80.0, 79.0, "мусор", None]:
        on_feedback(types.SimpleNamespace(feedback=types.SimpleNamespace(distance_remaining=value)))
    on_feedback(types.SimpleNamespace())
    assert distances == [80.0] and ao.start_distance(distances) == 80.0


@pytest.mark.unit
def test_watch_without_our_goal_id_claims_nothing(nav):
    """Идентификатор своей цели не прочитан — своя от чужой неотличима: «чужой нет», гашение остаётся."""
    watch = nav.NavGoalWatch(MagicMock())
    watch.on_status(_array(_entry(2, ao.GOAL_STATUS_EXECUTING)))
    assert watch.other_active(None, wait_sec=5.0) is False
    assert nav._uuid_bytes(types.SimpleNamespace()) is None
    assert nav._uuid_bytes(types.SimpleNamespace(goal_id=types.SimpleNamespace(uuid=[1, 2, 3]))) is None
    assert nav._uuid_bytes(MagicMock()) is None


@pytest.mark.unit
def test_watch_waits_for_a_late_status_within_the_grace(nav, monkeypatch):
    """Итог прежней цели пришёл раньше темы состояния: ждём её не дольше отпущенного."""
    watch = nav.NavGoalWatch(MagicMock())
    own = bytes([1] * 16)
    clock = _Clock()
    start = clock.now

    def sleep(seconds):
        clock.now += seconds
        if clock.now - start >= 0.1:
            watch.on_status(_array(_entry(2, ao.GOAL_STATUS_EXECUTING)))

    monkeypatch.setattr(nav, "time", types.SimpleNamespace(monotonic=clock.monotonic, sleep=sleep))
    assert watch.other_active(own, wait_sec=0.3) is True
    assert clock.now - start == pytest.approx(0.1)


@pytest.mark.unit
def test_watch_gives_up_when_the_grace_is_over(nav, monkeypatch):
    watch = nav.NavGoalWatch(MagicMock())
    clock = _Clock()
    start = clock.now
    monkeypatch.setattr(nav, "time", clock)
    assert watch.other_active(bytes([1] * 16), wait_sec=0.3) is False
    assert 0.3 <= clock.now - start <= 0.3 + nav._PREEMPT_STATUS_POLL_SEC


@pytest.mark.unit
def test_watch_subscribes_to_the_action_status_topic(nav, monkeypatch):
    qos_module = types.ModuleType("rclpy.qos")
    qos_module.QoSProfile = lambda **kwargs: ("qos", kwargs)
    qos_module.ReliabilityPolicy = types.SimpleNamespace(RELIABLE="reliable")
    qos_module.DurabilityPolicy = types.SimpleNamespace(TRANSIENT_LOCAL="transient_local")
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos_module)
    node = MagicMock()
    watch = nav.NavGoalWatch(node)
    (message_type, topic, callback, qos), _ = node.create_subscription.call_args
    assert topic == "/navigate_to_pose/_action/status" and callback == watch.on_status
    assert message_type is sys.modules["action_msgs.msg"].GoalStatusArray
    assert qos == ("qos", {"depth": 10, "reliability": "reliable", "durability": "transient_local"})
    node.get_logger.return_value.warning.assert_not_called()


@pytest.mark.unit
def test_watch_without_ros_stays_silent_and_blind(nav):
    """CI без ``rclpy.qos``: подписки нет, предупреждение в журнале, чужая цель не распознаётся — как до #5632."""
    node = MagicMock()
    watch = nav.NavGoalWatch(node)
    node.create_subscription.assert_not_called()
    node.get_logger.return_value.warning.assert_called_once()
    assert watch.other_active(bytes([1] * 16)) is False


@pytest.mark.unit
def test_one_watch_per_node(nav):
    first_node, second_node = MagicMock(), MagicMock()
    assert nav.nav_goal_watch(first_node) is nav.nav_goal_watch(first_node)
    assert nav.nav_goal_watch(first_node) is not nav.nav_goal_watch(second_node)


# ---------------------------------------------------------------- тулы: проводка


def _recorded_send(nav, monkeypatch):
    calls = []

    def send(*args, **kwargs):
        calls.append(kwargs)
        return nav.MCPToolResult(success=True, data=ao.nav_data(ao.NAV_SUCCEEDED, 5.0, 3.0))

    monkeypatch.setattr(nav, "_send_nav_goal", send)
    return calls


def _waypoint_tool(nav):
    store = MagicMock()
    store.get_waypoint.return_value = {"x": 1.0, "y": 2.0, "theta": 0.0, "frame_id": "map"}
    tool = nav.NavigateToWaypointTool(MagicMock(), store)
    tool.twist_locks = types.SimpleNamespace(block=lambda: None)
    return tool


@pytest.mark.unit
@pytest.mark.parametrize("core_ceiling, expected_s", [(900.0, 900.0), (600.0, 600.0)])
def test_trip_tools_take_the_ceiling_from_the_dialog_core(nav, monkeypatch, core_ceiling, expected_s):
    monkeypatch.setattr(kn, "TRIP_TOOL_CEILING_S", core_ceiling)
    calls = _recorded_send(nav, monkeypatch)
    waypoint = _waypoint_tool(nav)
    coordinates = nav.NavigateToCoordinatesTool(MagicMock())
    coordinates.twist_locks = types.SimpleNamespace(block=lambda: None)
    assert waypoint.execute("кухня").success and coordinates.execute(1.0, 2.0).success
    assert [call["ceiling"] for call in calls] == [expected_s, expected_s]
    assert all("timeout" not in call for call in calls)
    assert calls[0]["watch"] is waypoint.goal_watch and calls[1]["watch"] is coordinates.goal_watch
    assert isinstance(waypoint.goal_watch, nav.NavGoalWatch)


@pytest.mark.unit
def test_move_direction_keeps_its_fixed_deadline_but_can_be_preempted(nav, monkeypatch):
    calls = _recorded_send(nav, monkeypatch)
    tool = nav.MoveDirectionTool(MagicMock(), pose_source=lambda: nav.MapPose("ok", "map", x=0.0, y=0.0, theta=0.0))
    tool.twist_locks = types.SimpleNamespace(block=lambda: None)
    # #6137: шаг до 1,5 м идёт действием behavior_server; цель NavigateToPose у move_direction - длинный проезд.
    assert tool.execute("вперёд", 3.0).success
    assert calls[0]["timeout"] == 60.0 and "ceiling" not in calls[0]
    assert calls[0]["watch"] is tool.goal_watch


@pytest.mark.unit
def test_tool_built_around_the_constructor_still_drives(nav, monkeypatch):
    calls = _recorded_send(nav, monkeypatch)
    tool = nav.NavigateToCoordinatesTool.__new__(nav.NavigateToCoordinatesTool)
    tool.node, tool.nav_client, tool.controller_halt = MagicMock(), MagicMock(), _Halt()
    assert tool.execute(1.0, 2.0).success and calls[0]["watch"] is None


@pytest.mark.unit
def test_second_trip_over_the_first_leaves_the_controller_alone(nav):
    """Две команды подряд: поездка к точке идёт, приходит «поезжай по координатам».

    Nav2, приняв вторую цель, завершает первую ABORTED. Первый вызов отвечает ``preempted`` и контроллер не гасит;
    вторая поездка доезжает.
    """
    first_result = _LiveFuture()
    waypoint = _waypoint_tool(nav)
    waypoint.nav_client = _NavClient(_GoalHandle(first_result, number=1))
    waypoint.controller_halt = _Halt()
    coordinates = nav.NavigateToCoordinatesTool(MagicMock())
    coordinates.twist_locks = types.SimpleNamespace(block=lambda: None)
    coordinates.controller_halt = _Halt()
    first_done = threading.Event()
    answers = {}

    def first_trip():
        answers["first"] = waypoint.execute("кухня")
        first_done.set()

    def nav2_takes_the_second_goal():
        first_result.complete(_status(ao.GOAL_STATUS_ABORTED))
        assert first_done.wait(timeout=5.0), "первый вызов не вернулся после ABORTED"

    coordinates.nav_client = _NavClient(
        _done_handle(ao.GOAL_STATUS_SUCCEEDED, number=2), feedback=[6.0, 0.2], on_send=nav2_takes_the_second_goal
    )
    thread = threading.Thread(target=first_trip, daemon=True)
    thread.start()
    for _ in range(500):
        if waypoint.nav_client.sent:
            break
        threading.Event().wait(0.01)
    assert waypoint.nav_client.sent == 1
    answers["second"] = coordinates.execute(5.0, 6.0)
    thread.join(timeout=5.0)

    first, second = answers["first"], answers["second"]
    assert first.success is False and first.data["outcome"] == "preempted"
    assert first.data["preempted_by"] == nav.PREEMPTED_BY_TOOL and first.data["target"] == "кухня"
    assert waypoint.controller_halt.calls == [] and "controller_halt" not in first.data
    assert second.success is True and coordinates.controller_halt.calls == []


# ---------------------------------------------------------------- запас транспорта ядра


@pytest.mark.unit
def test_tool_answers_within_the_slack_the_dialog_core_gives(nav):
    """Ядро ждёт тул «потолок срока + запас»: всё, что тул тратит сверх срока поездки, обязано уложиться в запас."""
    # замки 2 + сервер 1 + смена дерева (#6302 C5: сервис 0.5, отмена 2, закрытие прежней 3) + приём цели 10
    # + гашение одним кругом 2.5 (второй круг снят: стенд 22.12, опись уборки §12.2)
    assert nav.trip_overhead_s() == pytest.approx(21.0)
    assert nav.trip_overhead_s() < kn.TRIP_WAIT_SLACK_S
