"""#6302 (C5): цель с другим деревом поведения идущую цель Nav2 не вытесняет — тул сначала снимает идущую.

Nav2 (``NavigateToPoseNavigator::onPreempt``, 1.5.4 и Humble 1.1.20) вытесняет идущую цель новой, только если дерево
у них одно. Иначе новая цель — ABORTED с кодом 0 и пустым текстом, а идущая едет дальше. Стенд C5 (20.12.2026, образ
сима Nav2 1.5.4, боевые ``nav2_params.yaml`` и ``start_nav2_direct.sh``) — в обе стороны: цель слежения
(``follow_person.xml``) при поездке и поездка при слежении. Тул видел ABORTED при чужой цели в работе и молчал
(``preempted``): «иди за мной» во время поездки и «езжай в холл» во время слежения робот пропускал.

Тесты — слой тулов на фейках action-клиента и сторожа целей, без ROS. Слежение — в ``test_issue_6036_follow_person``.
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
FOLLOW_TREE = "/config/nav2/behavior_trees/follow_person.xml"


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


# ---------------------------------------------------------------- фейки


class _Future:
    def __init__(self, result, done=True):
        self._result, self._done = result, done

    def add_done_callback(self, callback):
        if self._done:
            callback(self)

    def done(self):
        return self._done

    def result(self):
        return self._result


class _GoalHandle:
    def __init__(self, status, number=2):
        self.accepted = True
        self.goal_id = types.SimpleNamespace(uuid=[number] * 16)
        self._result = _Future(types.SimpleNamespace(status=status))

    def get_result_async(self):
        return self._result

    def cancel_goal_async(self):
        pass


class _NavClient:
    """Action-клиент: каждую цель записывает в общий журнал событий и сразу отдаёт исход ``status``."""

    def __init__(self, events, status=ao.GOAL_STATUS_SUCCEEDED):
        self.events, self.status, self.goals = events, status, []

    def wait_for_server(self, timeout_sec=0.0):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        self.goals.append(goal)
        self.events.append(("send", goal.behavior_tree))
        return _Future(_GoalHandle(self.status))


class _Halt:
    def __init__(self):
        self.calls = []

    def __call__(self, reason, rounds=2):
        self.calls.append(reason)
        return ao.CANCEL_CONFIRMED


def _goal_info(number):
    return types.SimpleNamespace(goal_id=types.SimpleNamespace(uuid=[number] * 16))


def _cancel_reply(*numbers):
    """Ответ сервиса отмены: принято, снимаются цели ``numbers`` (по умолчанию одна, №9)."""
    call = ao.Outcome(ao.SVC_OK, True)
    canceling = [_goal_info(number) for number in (numbers or (9,))]
    return call, types.SimpleNamespace(return_code=ao.CANCEL_ERROR_NONE, goals_canceling=canceling)


class _TreeWatch:
    """Сторож целей Nav2: занят ли сервер, отмена всех целей и ожидание, пока он освободится."""

    def __init__(self, events, busy=True, cancel=None, closes=True):
        self.events, self._busy, self.closes = events, busy, closes
        self.cancel = cancel if cancel is not None else _cancel_reply()
        self.cancels, self.waits = 0, []

    def other_active(self, own, wait_sec=0.0):
        return False

    def busy(self):
        return self._busy

    def cancel_all(self):
        self.cancels += 1
        self.events.append(("cancel",))
        return self.cancel

    def wait_idle(self, wait_sec, goals=()):
        self.waits.append((wait_sec, list(goals)))
        if self.closes:
            self._busy = False
        return not self._busy


def _drive(nav, client, watch, halt=None):
    return nav._drive_to_goal(client, MagicMock(), 1.0, 2.0, 0.0, halt=halt or _Halt(), watch=watch)


# ---------------------------------------------------------------- поездка при слежении


@pytest.mark.unit
def test_trip_over_a_follow_takes_the_follow_down_first(nav):
    """«Езжай в холл» во время слежения: слежение снято, Nav2 свободен — только потом цель поездки."""
    events = []
    following = nav._GOAL_LEDGER.sent(FOLLOW_TREE)
    watch = _TreeWatch(events)
    try:
        result = _drive(nav, _NavClient(events), watch)
        assert events == [("cancel",), ("send", nav.DEFAULT_TREE)]
        # Ждём и «у Nav2 нет незавершённых», и снятую отменой цель №9 завершённой.
        assert watch.waits == [(nav._TREE_SWITCH_WAIT_SEC, [bytes([9] * 16)])]
        assert result.success is True
        # Вызов слежения видит свою цель снятой новой — и молчит (``preempted``), а не говорит «остановился».
        assert nav._GOAL_LEDGER.superseded(following) is True
    finally:
        nav._GOAL_LEDGER.closed(following)


@pytest.mark.unit
def test_trip_over_a_trip_is_left_to_nav2(nav):
    """Дерево то же: Nav2 вытесняет сам, без остановки — тул ничего не снимает (#5632, как было)."""
    events = []
    driving = nav._GOAL_LEDGER.sent()
    watch = _TreeWatch(events)
    try:
        assert _drive(nav, _NavClient(events), watch).success is True
        assert events == [("send", nav.DEFAULT_TREE)] and watch.cancels == 0
    finally:
        nav._GOAL_LEDGER.closed(driving)


@pytest.mark.unit
def test_trip_with_nav2_idle_sends_at_once(nav):
    events = []
    watch = _TreeWatch(events, busy=False)
    assert _drive(nav, _NavClient(events), watch).success is True
    assert events == [("send", nav.DEFAULT_TREE)] and watch.waits == []


@pytest.mark.unit
def test_trip_over_a_foreign_goal_is_left_to_nav2(nav):
    """Цель мимо тулов (карта мостика, ``/goal_pose``) идёт по дереву по умолчанию: поездка её вытесняет сама."""
    events = []
    watch = _TreeWatch(events, busy=True)
    assert _drive(nav, _NavClient(events), watch).success is True
    assert watch.cancels == 0


# ---------------------------------------------------------------- слежение при поездке и при чужой цели


@pytest.mark.unit
def test_follow_over_a_trip_takes_the_trip_down_first(nav):
    events = []
    driving = nav._GOAL_LEDGER.sent()
    mark = nav._GOAL_LEDGER.sent(FOLLOW_TREE)
    watch = _TreeWatch(events)
    try:
        assert nav._switch_tree(watch, FOLLOW_TREE, mark, MagicMock()) is None
        assert events == [("cancel",)] and nav._GOAL_LEDGER.superseded(driving) is True
    finally:
        nav._GOAL_LEDGER.closed(mark)
        nav._GOAL_LEDGER.closed(driving)


@pytest.mark.unit
def test_follow_over_a_foreign_goal_takes_it_down_first(nav):
    events = []
    mark = nav._GOAL_LEDGER.sent(FOLLOW_TREE)
    watch = _TreeWatch(events, busy=True)
    try:
        assert nav._switch_tree(watch, FOLLOW_TREE, mark, MagicMock()) is None
        assert watch.cancels == 1
    finally:
        nav._GOAL_LEDGER.closed(mark)


@pytest.mark.unit
def test_follow_over_a_follow_is_left_to_nav2(nav):
    """``follow_object`` во время ``follow_person``: дерево одно, Nav2 вытесняет сам."""
    events = []
    following = nav._GOAL_LEDGER.sent(FOLLOW_TREE)
    mark = nav._GOAL_LEDGER.sent(FOLLOW_TREE)
    watch = _TreeWatch(events)
    try:
        assert nav._switch_tree(watch, FOLLOW_TREE, mark, MagicMock()) is None
        assert watch.cancels == 0
    finally:
        nav._GOAL_LEDGER.closed(mark)
        nav._GOAL_LEDGER.closed(following)


@pytest.mark.unit
def test_follow_that_survived_a_trip_is_still_taken_down_by_the_next_trip(nav):
    """Ревью Баюна (#6492): «поездка → иди за мной → езжай на кухню». Вызов первой поездки вернулся (``preempted``), его
    метка закрыта, а слежение идёт: следующая поездка обязана снять и его."""
    events = []
    ledger = nav._GOAL_LEDGER
    trip = ledger.sent(nav.DEFAULT_TREE)
    following = ledger.sent(FOLLOW_TREE)
    watch = _TreeWatch(events)
    try:
        assert nav._switch_tree(watch, FOLLOW_TREE, following, MagicMock()) is None
        assert watch.cancels == 1
        ledger.closed(trip)  # вызов первой поездки вернулся, слежение идёт
        assert ledger.running_tree(exclude=0) == FOLLOW_TREE
        watch._busy = True
        assert _drive(nav, _NavClient(events), watch).success is True
        assert watch.cancels == 2 and events[-2:] == [("cancel",), ("send", nav.DEFAULT_TREE)]
    finally:
        ledger.closed(following)


# ---------------------------------------------------------------- не снялась — честный отказ


@pytest.mark.unit
@pytest.mark.parametrize(
    "watch_kwargs, cause",
    [
        ({"cancel": (ao.Outcome(ao.SVC_UNAVAILABLE, False, "Nav2 cancel_goal: сервис недоступен"), None)},
         ao.SVC_UNAVAILABLE),
        ({"cancel": (ao.Outcome(ao.SVC_OK, True), types.SimpleNamespace(return_code=1, goals_canceling=[]))},
         ao.CANCEL_REFUSED),
        ({"closes": False}, "still_busy"),
    ],
)
def test_follow_left_running_is_a_refusal_not_a_silent_skip(nav, watch_kwargs, cause):
    """Слежение снять не удалось: поездка не уходит (Nav2 отверг бы её молча), тул говорит «навигация недоступна»."""
    events = []
    following = nav._GOAL_LEDGER.sent(FOLLOW_TREE)
    client, halt = _NavClient(events), _Halt()
    try:
        result = _drive(nav, client, _TreeWatch(events, **watch_kwargs), halt)
        assert client.goals == [] and halt.calls == []
        assert result.success is False and result.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_NO_RESPONSE
        assert result.data["tree_switch"] == cause and "другим деревом" in result.error
        # Цель не ушла — слежение она не вытеснила: метка снята.
        assert nav._GOAL_LEDGER.superseded(following) is False
    finally:
        nav._GOAL_LEDGER.closed(following)


@pytest.mark.unit
def test_tool_without_a_watch_drives_as_before(nav):
    """Тул собран в обход конструктора (сторожа нет): снимать нечем — цель уходит, как до C5."""
    events = []
    following = nav._GOAL_LEDGER.sent(FOLLOW_TREE)
    client = _NavClient(events)
    try:
        assert _drive(nav, client, None).success is True and len(client.goals) == 1
    finally:
        nav._GOAL_LEDGER.closed(following)


@pytest.mark.unit
def test_goal_is_stamped_after_the_switch(nav):
    """Ожидание смены дерева — секунды: штамп цели ставится после снятия прежней, перед самой отправкой."""
    events = []
    node = MagicMock()
    node.get_clock.return_value.now.return_value.to_msg.side_effect = lambda: events.append(("stamp",)) or "штамп"
    following = nav._GOAL_LEDGER.sent(FOLLOW_TREE)
    client = _NavClient(events)
    try:
        nav._drive_to_goal(client, node, 1.0, 2.0, 0.0, halt=_Halt(), watch=_TreeWatch(events))
    finally:
        nav._GOAL_LEDGER.closed(following)
    assert events == [("cancel",), ("stamp",), ("send", nav.DEFAULT_TREE)]
    assert client.goals[0].pose.header.stamp == "штамп"


# ---------------------------------------------------------------- учёт целей и сторож


@pytest.mark.unit
def test_ledger_keeps_the_tree_of_an_open_call_after_the_older_call_returns(nav):
    """``_standing`` чистится под вопрос «кто кого вытеснил», дерево - свойство открытого вызова."""
    ledger = nav.GoalLedger()
    trip = ledger.sent()
    follow = ledger.sent(FOLLOW_TREE)
    ledger.closed(trip)
    assert ledger.superseded(follow) is False and ledger.running_tree(exclude=0) == FOLLOW_TREE
    ledger.closed(follow)
    assert ledger.running_tree(exclude=0) is None and ledger._trees == {}


@pytest.mark.unit
def test_ledger_knows_the_tree_of_the_newest_live_goal(nav):
    ledger = nav.GoalLedger()
    assert ledger.running_tree(exclude=0) is None
    trip = ledger.sent()
    follow = ledger.sent(FOLLOW_TREE)
    own = ledger.sent()
    assert ledger.running_tree(exclude=own) == FOLLOW_TREE
    ledger.withdrawn(follow)  # Nav2 цель слежения не принял — вести её он не может
    assert ledger.running_tree(exclude=own) == nav.DEFAULT_TREE
    ledger.closed(trip)
    assert ledger.running_tree(exclude=own) is None
    for mark in (follow, own):
        ledger.closed(mark)
    assert ledger._trees == {}  # все вызовы вернулись — учёт пуст


def _entry(number, status):
    goal_id = types.SimpleNamespace(uuid=[number] * 16)
    return types.SimpleNamespace(status=status, goal_info=types.SimpleNamespace(goal_id=goal_id))


def _array(*entries):
    return types.SimpleNamespace(status_list=list(entries))


@pytest.mark.unit
def test_watch_counts_a_canceling_goal_as_busy(nav):
    """Снимаемая цель ещё занимает Nav2: новая цель с другим деревом в это время была бы отвергнута так же."""
    watch = nav.NavGoalWatch(MagicMock())
    assert watch.busy() is False
    watch.on_status(_array(_entry(1, ao.GOAL_STATUS_CANCELING)))
    assert watch.busy() is True and watch.other_active(bytes([2] * 16)) is False
    for finished in (ao.GOAL_STATUS_CANCELED, ao.GOAL_STATUS_SUCCEEDED, ao.GOAL_STATUS_ABORTED):
        watch.on_status(_array(_entry(1, finished)))
        assert watch.busy() is False, finished


@pytest.mark.unit
def test_watch_waits_until_nav2_is_free(nav, monkeypatch):
    watch = nav.NavGoalWatch(MagicMock())
    watch.on_status(_array(_entry(1, ao.GOAL_STATUS_EXECUTING)))
    now, sleeps = [100.0], []

    def sleep(seconds):
        now[0] += seconds
        sleeps.append(seconds)
        if len(sleeps) == 4:  # прежняя цель закрылась на четвёртом опросе
            watch.on_status(_array(_entry(1, ao.GOAL_STATUS_CANCELED)))

    monkeypatch.setattr(nav, "time", types.SimpleNamespace(monotonic=lambda: now[0], sleep=sleep))
    assert watch.wait_idle(3.0) is True and len(sleeps) == 4
    watch.on_status(_array(_entry(2, ao.GOAL_STATUS_EXECUTING)))
    monkeypatch.setattr(
        nav, "time", types.SimpleNamespace(monotonic=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + s))
    )
    started = now[0]
    assert watch.wait_idle(0.5) is False and 0.5 <= now[0] - started <= 0.5 + nav._PREEMPT_STATUS_POLL_SEC


@pytest.mark.unit
def test_watch_waits_for_the_canceled_goal_even_before_the_status_shows_it(nav, monkeypatch):
    """Ревью Баюна (#6492): отмену приняли раньше, чем тема состояния показала цель. «Незавершённых нет» тогда ложь:
    ждём, пока снятая цель не придёт завершённой."""
    watch = nav.NavGoalWatch(MagicMock())
    canceled = bytes([7] * 16)
    now, sleeps = [100.0], []

    def sleep(seconds):
        now[0] += seconds
        sleeps.append(seconds)
        if len(sleeps) == 2:
            watch.on_status(_array(_entry(7, ao.GOAL_STATUS_CANCELING)))
        if len(sleeps) == 5:
            watch.on_status(_array(_entry(7, ao.GOAL_STATUS_CANCELED)))

    monkeypatch.setattr(nav, "time", types.SimpleNamespace(monotonic=lambda: now[0], sleep=sleep))
    assert watch.busy() is False  # тема о цели ещё ничего не сказала
    assert watch.wait_idle(3.0, [canceled]) is True and len(sleeps) == 5


@pytest.mark.unit
def test_watch_remembers_a_bounded_number_of_finished_goals(nav):
    watch = nav.NavGoalWatch(MagicMock())
    for number in range(nav._DONE_GOALS_MEMORY + 20):
        watch.on_status(_array(_entry(number % 250, ao.GOAL_STATUS_SUCCEEDED)))
    assert len(watch._done) == nav._DONE_GOALS_MEMORY


@pytest.mark.unit
def test_watch_cancels_through_the_action_cancel_service(nav, monkeypatch):
    node = MagicMock()
    watch = nav.NavGoalWatch(node)
    (service_type, service), _ = node.create_client.call_args
    assert service == "/navigate_to_pose/_action/cancel_goal"
    assert service_type is sys.modules["action_msgs.srv"].CancelGoal
    calls = []
    monkeypatch.setattr(
        nav, "_cancel_all_goals", lambda client, label, timeout: calls.append((client, timeout)) or "ok"
    )
    assert watch.cancel_all() == "ok"
    assert calls == [(node.create_client.return_value, nav._TREE_SWITCH_CANCEL_TIMEOUT_SEC)]


@pytest.mark.unit
def test_tools_share_one_cancel_client_per_node(nav):
    node = MagicMock()
    nav.NavigateToWaypointTool(node, MagicMock())
    nav.NavigateToCoordinatesTool(node)
    cancel_clients = [call for call in node.create_client.call_args_list
                      if call.args[1] == "/navigate_to_pose/_action/cancel_goal"]
    assert len(cancel_clients) == 1, "клиент отмены у сторожа — один на узел, как и сам сторож"
