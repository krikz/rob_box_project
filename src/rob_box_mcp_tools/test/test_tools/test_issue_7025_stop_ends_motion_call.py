"""«Стой» и новая команда кончают вызов тула движения целиком, а не одну его цель - тулы на фейках Nav2 (#7025).

Разбор 23.12.2026: «стой» снимал то, что едет прямо сейчас. Поиск человека между своими целями смотрит - снимать нечего,
и через 2-3 с робот ехал к следующему месту. «Езжай в холл» в тот же миг старый поиск вытеснял своей целью - молча.

Учёт вызовов без ROS - ``test/unit/test_motion_calls.py``. Здесь сервер действия - один на имя, цель одна за раз: новая
кончает прежнюю ABORTED, как Nav2. «Стой» и новая команда приходят, пока тул ждёт (смотрит, цель летит, робот едет);
вложенный ``motion_calls.run`` - вызов, начатый позже.
"""

import importlib.util
import math
import sys
import threading
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools import map_pose as mp
from rob_box_mcp_tools import motion_calls as mc
from rob_box_mcp_tools.core import action_outcome as ao
from rob_box_mcp_tools.core import approach as ap

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"
_ROS_MODULES = (
    "rclpy", "rclpy.action", "rclpy.qos", "geometry_msgs", "geometry_msgs.msg", "nav2_msgs", "nav2_msgs.action",
    "nav_msgs", "nav_msgs.msg", "action_msgs", "action_msgs.srv", "action_msgs.msg", "std_msgs", "std_msgs.msg",
)
_NOW = 1_765_989_200.0  # 17.12.2025 19:33:20 МСК
NAV, SPIN, STEP = "navigate_to_pose", "spin", "drive_on_heading"


class _ActionGoal:
    """Цель ``behavior_server``: поля как у сообщений nav2_msgs."""

    def __init__(self):
        self.target = types.SimpleNamespace(x=None, y=None, z=None)
        self.time_allowance = types.SimpleNamespace(sec=None, nanosec=None)
        self.speed = None
        self.target_yaw = None


@pytest.fixture
def tools(monkeypatch):
    for name in _ROS_MODULES:
        monkeypatch.setitem(sys.modules, name, MagicMock())
    for action in ("Spin", "DriveOnHeading", "BackUp"):
        setattr(sys.modules["nav2_msgs.action"], action, types.SimpleNamespace(Goal=_ActionGoal, __name__=action))
    tools_pkg = types.ModuleType("rob_box_mcp_tools.tools")
    tools_pkg.__path__ = [str(_PKG / "tools")]
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.tools", tools_pkg)
    modules = {}
    for short in ("nav_behaviors", "navigation", "people", "approach", "find_person", "face_group", "follow"):
        full = f"rob_box_mcp_tools.tools.{short}"
        monkeypatch.delitem(sys.modules, full, raising=False)
        spec = importlib.util.spec_from_file_location(full, _PKG / "tools" / f"{short}.py")
        module = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(sys.modules, full, module)
        spec.loader.exec_module(module)
        modules[short] = module
    monkeypatch.delenv(ao.TRIP_CEILING_ENV, raising=False)
    monkeypatch.setattr(modules["find_person"].time, "time", lambda: _NOW)
    return types.SimpleNamespace(**modules)


# ---------------------------------------------------------------- фейки Nav2


class _Future:
    """Будущее rclpy; ``on_wait`` - что случится, пока его ждут (один раз, с первым ожиданием)."""

    def __init__(self, on_wait=None):
        self._lock, self._callbacks = threading.Lock(), []
        self._result, self._done, self._on_wait = None, False, on_wait

    def add_done_callback(self, callback):
        with self._lock:
            done, on_wait = self._done, None
            if not done:
                self._callbacks.append(callback)
                on_wait, self._on_wait = self._on_wait, None
        if done:
            callback(self)
        elif on_wait is not None:
            on_wait()

    def complete(self, result):
        with self._lock:
            if self._done:
                return
            self._result, self._done = result, True
            callbacks, self._callbacks = self._callbacks, []
        for callback in callbacks:
            callback(self)

    def done(self):
        return self._done

    def result(self):
        return self._result


class _Server:
    """Сервер действия вместе с клиентом: цели и отмены пишет в общий ``journal``.

    ``flying``, ``driving`` - что случится, пока очередная цель летит к серверу и пока робот едет к ней (по одному на
    цель, дальше - ничего); цель, которую никто не кончил, доезжает. ``canceled`` - чем сервер закрывает снятую цель.
    """

    def __init__(self, name, journal, flying=(), driving=(), canceled=ao.GOAL_STATUS_CANCELED):
        self.name, self.journal, self.canceled = name, journal, canceled
        self._flying, self._driving = list(flying), list(driving)
        self._active, self._sent = None, 0

    @property
    def goals(self):
        return self._sent

    @property
    def busy(self):
        return self._active is not None and not self._active.done()

    def wait_for_server(self, timeout_sec=0.0):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        self._sent += 1
        self.journal.append(("goal", self.name))
        flying = self._flying.pop(0) if self._flying else None
        driving = self._driving.pop(0) if self._driving else None

        def drive():
            if driving is not None:
                driving()
            result.complete(types.SimpleNamespace(status=ao.GOAL_STATUS_SUCCEEDED))

        def accept():
            if flying is not None:
                flying()
            self.finish(ao.GOAL_STATUS_ABORTED)
            self._active = result
            accepted.complete(handle)

        def cancel():
            self.journal.append(("cancel", self.name))
            result.complete(types.SimpleNamespace(status=self.canceled))

        result, accepted = _Future(on_wait=drive), _Future(on_wait=accept)
        handle = types.SimpleNamespace(
            accepted=True, goal_id=types.SimpleNamespace(uuid=[self._sent] * 16), get_result_async=lambda: result,
            cancel_goal_async=cancel,
        )
        return accepted

    def finish(self, status):
        """Закрыть идущую цель; нет такой - ничего."""
        if self._active is not None:
            self._active.complete(types.SimpleNamespace(status=status))
            self._active = None


class _CancelAll:
    """Сервис отмены всех целей ``navigate_to_pose``; ``on_call`` - что случится, пока ждут ответа."""

    def __init__(self, server, on_call=None):
        self.server, self.on_call = server, on_call

    def wait_for_service(self, timeout_sec=0.0):
        return True

    def call_async(self, request):
        canceling = [types.SimpleNamespace()] if self.server.busy else []
        if canceling:
            self.server.journal.append(("cancel_all", self.server.name))
        self.server.finish(ao.GOAL_STATUS_CANCELED)
        if self.on_call is not None:
            self.on_call()
        future = _Future()
        future.complete(types.SimpleNamespace(return_code=ao.CANCEL_ERROR_NONE, goals_canceling=canceling))
        return future


class _Halt:
    """Гашение контроллера: кто просил."""

    def __init__(self):
        self.calls = []

    def __call__(self, reason, rounds=2):
        self.calls.append(reason)
        return ao.CANCEL_NO_ACTIVE_GOAL


def _no_locks():
    return types.SimpleNamespace(block=lambda: None)


def _here():
    return mp.MapPose(mp.POSE_STATUS_OK, "map", x=0.0, y=0.0, theta=0.0)


# ---------------------------------------------------------------- вызовы тулов, как их исполняет mcp_server


def _trip(tools, server, halt=None):
    """Поездка к точке (``navigate_to_waypoint`` и другие едут этим же путём)."""
    send = tools.navigation._send_nav_goal
    return mc.run(
        "navigate_to_waypoint", lambda: send(server, MagicMock(), 5.0, 6.0, 0.0, halt=halt if halt else _Halt())
    )


def _mover(tools, nav, behavior, cancel_all=None):
    """``move_direction``: ``nav`` - сервер поездок, ``behavior`` - сервер поворота и шага."""
    tool = tools.navigation.MoveDirectionTool.__new__(tools.navigation.MoveDirectionTool)
    tool.node, tool.nav_client, tool.controller_halt = MagicMock(), nav, _Halt()
    tool.twist_locks, tool.goal_watch, tool.localization_watch = _no_locks(), None, None
    tool._pose_source = _here
    tool.behaviors = tools.nav_behaviors.BehaviorRunner(MagicMock(), make_client=lambda kind, name: behavior)
    tool.nav_cancel_client = cancel_all if cancel_all is not None else _CancelAll(nav)
    return tool


def _move(tool, direction="налево", **kwargs):
    return mc.run("move_direction", lambda: tool.execute(direction, **kwargs))


class _Looks:
    """Зрение поиска: людей нет; ``events[n]`` - что случится во время n-го взгляда (с единицы)."""

    def __init__(self, events):
        self.events, self.count = events, 0

    def observations(self, seconds):
        self.count += 1
        self.events.get(self.count, lambda: None)()
        return [], True


def _visit(x, y, view):
    """Встреча из журнала: человек в (``x``; ``y``), робот смотрел на него из ``view``."""
    return {
        "person_id": "aaaa1111ffff", "t_start": _NOW - 3630.0, "t_end": _NOW - 3600.0, "samples": 10,
        "robot_x": view[0], "robot_y": view[1], "robot_yaw": view[2],
        "person_x": x, "person_y": y, "person_source": "depth",
    }


def _finder(tools, nav, events):
    """``find_person``: журнал знает два места; место без человека - поездка и два поворота, всего шесть целей."""
    rows = [_visit(4.0, 0.0, (2.0, 0.0, 0.0)), _visit(0.0, -4.0, (0.0, -2.0, -math.pi / 2))]
    journal = types.SimpleNamespace(active_map_id=lambda: "map-1", visits=lambda map_id, ids: list(rows))
    people = {"people": [{"id": "aaaa1111", "name": "Максим"}], "total": 1}
    tool = tools.find_person.FindPersonTool.__new__(tools.find_person.FindPersonTool)
    tool.node, tool.nav_client, tool.controller_halt = MagicMock(), nav, _Halt()
    tool.twist_locks, tool.goal_watch, tool.localization_watch = _no_locks(), None, None
    tool._pose_source, tool._sensors, tool._path_check = _here, _Looks(events), None
    tool._people = lambda op, flt, person_id, name: (True, "", people)
    tool._waypoints = types.SimpleNamespace(list_waypoints=lambda: [])
    tool._journal_factory, tool._journal = (lambda: journal), None
    return tool


def _find(tool):
    return mc.run("find_person", lambda: tool.execute(name="Максим"))


def _outcome(result):
    return result.data[kn.NAV_OUTCOME_FIELD]


def _assert_preempted(result):
    """Вытеснен новой командой этого же процесса: ядро о таком исходе молчит."""
    assert result.success is False and _outcome(result) == ao.NAV_PREEMPTED
    assert result.data["preempted_by"] == mc.PREEMPTED_BY_TOOL and "blocked" not in result.data


# ---------------------------------------------------------------- «стой»


@pytest.mark.unit
def test_search_without_anybody_drives_to_every_place(tools):
    """Без «стой»: два места по три цели - столько поездок было бы и после «стой»."""
    nav = _Server(NAV, [])
    res = _find(_finder(tools, nav, {}))
    assert nav.goals == 6 and _outcome(res) == "person_not_found"


@pytest.mark.unit
@pytest.mark.parametrize("look, goals", [(1, 0), (2, 1), (3, 2), (4, 3), (7, 6)])
def test_stop_while_the_search_looks_ends_the_search(tools, look, goals):
    """Поиск смотрит, а не едет: снимать нечего, но следующей цели после «стой» нет."""
    nav = _Server(NAV, [])
    res = _find(_finder(tools, nav, {look: mc.CALLS.stop}))
    assert nav.goals == goals
    assert res.success is False and _outcome(res) == ao.NAV_CANCELED and res.data["target"] == "Максим"


@pytest.mark.unit
def test_goal_that_was_not_sent_is_named_in_the_log(tools):
    """Строка «цель» пишется до проверки: без второй строки журнал сказал бы, что робот поехал после «стой»."""
    tool = _finder(tools, _Server(NAV, []), {2: mc.CALLS.stop})
    _find(tool)
    said = [call.args[0] for call in tool.node.get_logger().info.call_args_list]
    assert "#7025 цель не ушла: вызов уже кончен (canceled)" in said


@pytest.mark.unit
def test_stop_while_the_search_drives_ends_it_too(tools):
    journal = []
    nav = _Server(NAV, journal, driving=[mc.CALLS.stop])
    res = _find(_finder(tools, nav, {}))
    assert journal == [("goal", NAV), ("cancel", NAV)] and _outcome(res) == ao.NAV_CANCELED


@pytest.mark.unit
def test_stop_while_the_goal_flies_to_nav2_cancels_it_on_acceptance(tools):
    """Отмена «всех целей» от «стой» обогнала цель: Nav2 её ещё не видел, и робот поехал бы."""
    journal = []
    res = _trip(tools, _Server(NAV, journal, flying=[mc.CALLS.stop]))
    assert journal == [("goal", NAV), ("cancel", NAV)] and _outcome(res) == ao.NAV_CANCELED


@pytest.mark.unit
@pytest.mark.parametrize("moment", ["flying", "driving"])
def test_stop_during_a_turn_is_canceled_not_too_tight(tools, moment):
    journal = []
    spin = _Server(SPIN, journal, canceled=ao.GOAL_STATUS_ABORTED, **{moment: [mc.CALLS.stop]})
    res = _move(_mover(tools, _Server(NAV, journal), spin))
    assert journal == [("goal", SPIN), ("cancel", SPIN)]
    assert _outcome(res) == ao.NAV_CANCELED and res.data[mc.STOPPED_FROM_FIELD] == ao.NAV_ABORTED
    assert "blocked" not in res.data and res.data["direction"] == "налево"


@pytest.mark.unit
def test_stop_while_the_old_trip_is_taken_down_leaves_the_turn_unsent(tools):
    """Перед поворотом тул снимает идущую поездку (сервис, до секунд): «стой» в это время - и поворота нет."""
    journal = []
    nav, spin = _Server(NAV, journal), _Server(SPIN, journal)
    res = _move(_mover(tools, nav, spin, cancel_all=_CancelAll(nav, on_call=mc.CALLS.stop)))
    assert journal == [] and _outcome(res) == ao.NAV_CANCELED


@pytest.mark.unit
def test_trip_nav2_closed_as_aborted_after_stop_is_canceled(tools):
    """``command_node`` снимает и контроллер: Nav2 может закрыть поездку ABORTED раньше, чем отменой."""
    nav = _Server(NAV, [], driving=[mc.CALLS.stop], canceled=ao.GOAL_STATUS_ABORTED)
    res = _trip(tools, nav)
    assert _outcome(res) == ao.NAV_CANCELED and res.data[mc.STOPPED_FROM_FIELD] == ao.NAV_ABORTED


@pytest.mark.unit
def test_stop_tool_ends_a_search_between_its_goals_and_says_so(tools):
    """Целей у Nav2 нет, но поиск шёл: «Останавливаюсь», а не «и так стою»; второе «стой» - уже «и так стою»."""
    nav, answers = _Server(NAV, []), []
    stopper = tools.navigation.StopNavigationTool.__new__(tools.navigation.StopNavigationTool)
    stopper.node, stopper.cancel_client, stopper.controller_halt = MagicMock(), _CancelAll(nav), _Halt()
    stopper.behavior_halt = lambda reason: ao.CANCEL_NO_ACTIVE_GOAL

    def say_stop_twice():
        answers.extend([stopper.execute(), stopper.execute()])

    res = _find(_finder(tools, nav, {2: say_stop_twice}))
    assert nav.goals == 1 and _outcome(res) == ao.NAV_CANCELED
    first, second = answers
    assert first.message == "Останавливаюсь" and first.data["stopped_calls"] == ["find_person"]
    assert first.data["outcome"] == ao.CANCEL_CONFIRMED
    assert second.data["outcome"] == ao.CANCEL_NO_ACTIVE_GOAL and "stopped_calls" not in second.data


@pytest.mark.unit
def test_stop_while_face_group_looks_for_people_leaves_the_robot_as_is(tools):
    spun = []
    tool = object.__new__(tools.face_group.FaceGroupTool)
    tool.node, tool.twist_locks, tool.nav_cancel_client = MagicMock(), _no_locks(), None
    tool._pose_source = _here
    tool.behaviors = types.SimpleNamespace(spin=spun.append)

    def look(robot, yaw, wanted):
        mc.CALLS.stop()
        return tools.face_group._Look(1.5, {"people": 2}, "вижу 2 из 2")

    tool._look = look
    res = mc.run("face_group", tool.execute)
    assert spun == [] and _outcome(res) == ao.NAV_CANCELED
    assert res.data["people"] == 2, "сколько людей увидел, известно и после «стой»"


@pytest.mark.unit
def test_command_after_stop_drives(tools):
    """«Стой… езжай в холл»: поиск кончен «стой», новая поездка едет и доезжает."""
    nav, after = _Server(NAV, []), []

    def stop_and_go():
        mc.CALLS.stop()
        after.append(_trip(tools, nav))

    res = _find(_finder(tools, nav, {2: stop_and_go}))
    assert after[0].success is True and nav.goals == 2
    assert _outcome(res) == ao.NAV_CANCELED, "поиск остановил человек, а не новая поездка"


# ---------------------------------------------------------------- новая команда


@pytest.mark.unit
def test_new_trip_is_not_overtaken_by_the_search_it_replaced(tools):
    """Новая поездка пришла, пока поиск смотрит, и ещё едет, когда поиск досмотрел: раньше он вытеснял её целью."""
    journal, answers = [], []
    driving, search_is_over = threading.Event(), threading.Event()

    def drive_until_the_search_is_over():
        driving.set()
        assert search_is_over.wait(timeout=5.0)

    nav = _Server(NAV, journal, driving=[lambda: None, drive_until_the_search_is_over])
    trip = threading.Thread(target=lambda: answers.append(_trip(tools, nav)), daemon=True)

    def new_command():
        trip.start()
        assert driving.wait(timeout=5.0)

    res = _find(_finder(tools, nav, {2: new_command}))
    _assert_preempted(res)
    assert nav.busy, "новая поездка едет, старый поиск её не снял"
    search_is_over.set()
    trip.join(timeout=5.0)
    assert answers[0].success is True and journal == [("goal", NAV), ("goal", NAV)]


@pytest.mark.unit
def test_turn_during_the_search_ends_the_search(tools):
    """Поворот целью Nav2 не виден: раньше поиск после него ехал дальше."""
    journal, turned = [], []
    nav = _Server(NAV, journal)
    mover = _mover(tools, nav, _Server(SPIN, journal))
    finder = _finder(tools, nav, {2: lambda: turned.append(_move(mover))})
    res = _find(finder)
    _assert_preempted(res)
    assert turned[0].success is True and journal == [("goal", NAV), ("goal", SPIN)]
    assert finder.controller_halt.calls == [], "гасить нечего: руль уже у новой команды"


@pytest.mark.unit
def test_turn_during_a_trip_makes_the_trip_preempted(tools):
    """Поездку снимает сам поворот (``_clear_navigation``): её CANCELED - не «движение отменили», а новая команда."""
    journal, turned, halt = [], [], _Halt()
    nav = _Server(NAV, journal, driving=[lambda: turned.append(_move(mover))])
    mover = _mover(tools, nav, _Server(SPIN, journal))
    _assert_preempted(_trip(tools, nav, halt))
    assert turned[0].success is True and halt.calls == [] and mover.controller_halt.calls == ["move_direction"]
    assert journal == [("goal", NAV), ("cancel_all", NAV), ("goal", SPIN)]


@pytest.mark.unit
@pytest.mark.parametrize("newer", [NAV, SPIN, STEP])
@pytest.mark.parametrize("canceled", [ao.GOAL_STATUS_CANCELED, ao.GOAL_STATUS_ABORTED])
def test_a_turn_is_taken_down_before_the_goal_of_the_new_command(tools, newer, canceled):
    """Nav2 меняет поездку на поездку, а поворот шёл бы рядом с новой целью: его снимаем первым. Исход - не «тесно»."""
    journal, answers = [], []
    nav, step = _Server(NAV, journal), _Server(STEP, journal)
    commands = {
        NAV: lambda: _trip(tools, nav),
        SPIN: lambda: _move(turner, "направо"),
        STEP: lambda: _move(_mover(tools, nav, step), "вперёд", distance=0.5),
    }
    turner = _mover(
        tools, nav, _Server(SPIN, journal, canceled=canceled, driving=[lambda: answers.append(commands[newer]())])
    )
    _assert_preempted(_move(turner, "налево"))
    assert answers[0].success is True
    assert journal == [("goal", SPIN), ("cancel", SPIN), ("goal", newer)]


@pytest.mark.unit
def test_trip_over_a_trip_is_left_to_nav2(tools):
    """Прежнюю поездку Nav2 меняет на новую без остановки: отмена дала бы рывок «встал - поехал»."""
    journal, answers = [], []
    nav = _Server(NAV, journal, driving=[lambda: answers.append(_trip(tools, nav))])
    _assert_preempted(_trip(tools, nav))
    assert answers[0].success is True and journal == [("goal", NAV), ("goal", NAV)]


@pytest.mark.unit
def test_new_command_while_the_turn_goal_flies_cancels_it_on_acceptance(tools):
    """Руль взяли, пока цель поворота летит: снимать ещё нечего - её снимает приём."""
    journal = []
    spin = _Server(SPIN, journal, flying=[lambda: mc.run("navigate_to_waypoint", mc.CALLS.claim)])
    _assert_preempted(_move(_mover(tools, _Server(NAV, journal), spin)))
    assert journal == [("goal", SPIN), ("cancel", SPIN)]


@pytest.mark.unit
def test_command_refused_by_the_locks_leaves_the_search_alone(tools):
    """Руль у пульта: новая команда до цели не дошла - поиск объезжает все места."""
    nav = _Server(NAV, [])
    mover = _mover(tools, nav, _Server(SPIN, []))
    mover.twist_locks = types.SimpleNamespace(block=lambda: "teleop")
    refusals = []
    res = _find(_finder(tools, nav, {2: lambda: refusals.append(_move(mover))}))
    assert refusals[0].success is False
    assert nav.goals == 6 and _outcome(res) == "person_not_found"


# ---------------------------------------------------------------- слежение


class _TreeWatch:
    """Сторож целей Nav2: идёт цель с другим деревом; ``on_cancel`` - что случится, пока её снимают."""

    def __init__(self, on_cancel=None):
        self.cancels, self._on_cancel = 0, on_cancel

    def other_active(self, own, wait_sec=0.0):
        return False

    def busy(self):
        return True

    def cancel_all(self):
        self.cancels += 1
        if self._on_cancel is not None:
            self._on_cancel()
        call = ao.Outcome(ao.SVC_OK, True)
        return call, types.SimpleNamespace(return_code=ao.CANCEL_ERROR_NONE, goals_canceling=[])

    def wait_idle(self, wait_sec, goals=()):
        return True


def _person(stamp):
    """Человек стоит в 2.5 м перед роботом."""
    return ap.Sighting(
        "person", "oak_d", stamp, "cam", (640.0, 360.0, 120.0, 400.0), (1280, 720), confidence=0.9, base=(2.5, 0.0, 0.5)
    )


class _Walk:
    """Кадры, пока робот едет следом: ``events[n]`` - что случится на n-м шаге слежения (с единицы)."""

    def __init__(self, events):
        self.events, self.steps = events, 0

    def drain(self):
        self.steps += 1
        self.events.get(self.steps, lambda: None)()
        return [_person(100.0 + self.steps)]

    def scan(self):
        return None

    def robot_pose(self):
        return _here()

    def pose_at(self, stamp):
        return _here()

    def close(self):
        """Подписок у фейка нет."""


def _follower(tools, nav, events=None, look=lambda: None, watch=None):
    """``follow_person``: ``look`` - что случится, пока он ищет человека (цели ещё нет). Часы свои: ждать нечего."""
    clock = types.SimpleNamespace(now=0.0)

    def observations(seconds):
        look()
        return [_person(100.0)], True

    def sleep(seconds):
        clock.now += seconds

    tool = tools.follow.FollowPersonTool.__new__(tools.follow.FollowPersonTool)
    tool.node, tool.nav_client, tool.controller_halt = MagicMock(), nav, _Halt()
    tool.twist_locks, tool.goal_watch, tool.localization_watch = _no_locks(), watch, None
    tool._pose_source, tool._sensors = _here, types.SimpleNamespace(observations=observations)
    tool._open_feed = lambda: _Walk(events or {})
    tool._clock, tool._sleep = (lambda: clock.now), sleep
    return tool


def _follow(tool):
    return mc.run("follow_person", tool.execute)


@pytest.mark.unit
def test_stopped_follow_does_not_take_the_wheel(tools):
    nav, watch = _Server(NAV, []), _TreeWatch()
    res = _follow(_follower(tools, nav, look=mc.CALLS.stop, watch=watch))
    assert _outcome(res) == ao.NAV_CANCELED and nav.goals == 0
    assert watch.cancels == 0, "кончившийся вызов чужих целей не снимает"


@pytest.mark.unit
def test_stop_while_the_tree_is_switched_leaves_the_follow_unsent(tools):
    nav = _Server(NAV, [])
    res = _follow(_follower(tools, nav, watch=_TreeWatch(on_cancel=mc.CALLS.stop)))
    assert _outcome(res) == ao.NAV_CANCELED and nav.goals == 0


@pytest.mark.unit
@pytest.mark.parametrize("server, events", [
    ({"flying": [mc.CALLS.stop]}, {}),
    ({}, {3: mc.CALLS.stop}),
], ids=["goal_flies", "robot_follows"])
def test_stop_takes_the_follow_down(tools, server, events):
    """Цель слежения сама не кончается: не снятая «стой» в полёте вела бы робота за человеком дальше."""
    journal = []
    tool = _follower(tools, _Server(NAV, journal, **server), events)
    res = _follow(tool)
    assert journal == [("goal", NAV), ("cancel", NAV)]
    assert res.success is True and _outcome(res) == kn.FOLLOW_STOPPED and tool.controller_halt.calls == []


@pytest.mark.unit
@pytest.mark.parametrize("behavior, order", [(SPIN, {"direction": "налево"}), (STEP, {"direction": "вперёд"})])
def test_turn_or_step_during_the_follow_is_not_a_stop(tools, behavior, order):
    """«За мной… повернись»: слежение снял поворот. Раньше вызов слежения говорил поверх него «Остановился»."""
    journal, moved = [], []
    nav = _Server(NAV, journal)
    mover = _mover(tools, nav, _Server(behavior, journal))
    tool = _follower(tools, nav, {3: lambda: moved.append(_move(mover, **order))})
    _assert_preempted(_follow(tool))
    assert moved[0].success is True and tool.controller_halt.calls == []
    assert journal == [("goal", NAV), ("cancel_all", NAV), ("goal", behavior)]


@pytest.mark.unit
def test_follow_during_the_search_ends_the_search(tools):
    nav, follows = _Server(NAV, []), []
    follower = _follower(tools, nav, {1: mc.CALLS.stop})
    res = _find(_finder(tools, nav, {2: lambda: follows.append(_follow(follower))}))
    _assert_preempted(res)
    assert _outcome(follows[0]) == kn.FOLLOW_STOPPED and nav.goals == 2


# ---------------------------------------------------------------- вызов без учёта


@pytest.mark.unit
def test_tool_run_outside_of_the_server_is_not_ended_by_stop(tools):
    """Прямой вызов тула (тест, скрипт) учёта не имеет: «стой» снимает только цели, как раньше."""
    nav = _Server(NAV, [])
    tool = _finder(tools, nav, {2: mc.CALLS.stop})
    res = tool.execute(name="Максим")
    assert nav.goals == 6 and _outcome(res) == "person_not_found"
