"""Тул ``find_person``: найти знакомого по имени - кадр, затем места из журнала встреч (#6146), подъезд.

Контракт:
  1. Имя → записи лиц службы ``/perception/people`` (как у ``approach_person``); неизвестное имя - отказ до взгляда.
  2. Человек в кадре сразу - подъезд, ``found_at=here``, мест не объезжает.
  3. Нет в кадре - места журнала по убыванию вероятности: цель Nav2 в точку обзора места, взгляд, повороты ±40° и
     ещё взгляд; увидел - подъезд, ``found_at=place``.
  4. Место не достать (``aborted``, ``timeout``) - следующее; стоп/руль/карта - конец поиска с исходом Nav2.
  5. Не нашёл - ``person_not_found`` с тем, когда и где видел последний раз; в журнале нет - ``person_never_seen``.
"""

import contextlib
import importlib.util
import math
import sys
import time
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools import map_pose as mp
from rob_box_mcp_tools.core import action_outcome as ao
from rob_box_mcp_tools.core import approach as ap
from rob_box_mcp_tools.core import find_person as fp
from rob_box_mcp_tools.core.sightings import Place

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"
_NOW = 1_765_989_200.0  # 17.12.2025 19:33:20 МСК


def _place(x, y, probability=0.5, view=None):
    return Place(x=x, y=y, weight=1.0, probability=probability, visits=1, last_seen=_NOW, view=view)


# ---------------------------------------------------------------- core.find_person


@pytest.mark.unit
@pytest.mark.parametrize("given, used", [(None, 3), ("x", 3), (0, 1), (9, 5), (2.4, 2), ("4", 4)])
def test_places_argument_is_clamped(given, used):
    assert fp.clamp_places(given) == used


@pytest.mark.unit
def test_line_view_stops_short_and_faces_the_place():
    x, y, yaw = fp.line_view((0.0, 0.0, 1.0), (4.0, 0.0), stop_m=1.5)
    assert (x, y) == pytest.approx((2.5, 0.0)) and yaw == pytest.approx(0.0)
    near = fp.line_view((0.0, 0.0, 0.0), (0.0, 1.0), stop_m=1.5)
    assert near == pytest.approx((0.0, 0.0, math.pi / 2))
    assert fp.line_view((1.0, 1.0, 0.3), (1.0, 1.0)) == (1.0, 1.0, 0.3)


@pytest.mark.unit
def test_search_goals_use_the_journal_view_then_the_line():
    places = [_place(5.0, 0.0, 0.6, view=(3.0, 1.0, -0.4)), _place(0.0, 4.0, 0.3), _place(9.0, 9.0, 0.1)]
    goals = fp.search_goals(places, (0.0, 0.0, 0.0), limit=2)
    assert [g.source for g in goals] == [fp.VIEW_SOURCE_JOURNAL, fp.VIEW_SOURCE_LINE]
    assert (goals[0].x, goals[0].y, goals[0].yaw) == (3.0, 1.0, -0.4)
    assert (goals[1].x, goals[1].y) == pytest.approx((0.0, 2.5)) and goals[1].yaw == pytest.approx(math.pi / 2)
    assert goals[0].as_dict()["place"]["probability"] == 0.6
@pytest.mark.unit
def test_far_view_is_replaced_by_a_stop_in_front_of_the_face():
    """Стенд 18.12.2026: из санузла (25; -2) к Петру Сергеевичу в (3; 1) робот ехал в утреннюю точку обзора (0; 0).
    Он стоит лицом к холлу: с коридора робот видел затылок (№83, №86). Теперь - за 2 м перед лицом, в сторону точки
    обзора, лицом к нему; сама точка обзора - запасная."""
    robot = (25.0, -2.0, math.pi)
    place = _place(3.0, 1.0, 1.0, view=(0.0, 0.0, 0.3))
    (goal,) = fp.search_goals([place], robot)
    assert goal.source == fp.VIEW_SOURCE_FRONT
    assert math.hypot(goal.x - 3.0, goal.y - 1.0) == pytest.approx(fp.FRONT_STOP_M)
    direction = math.atan2(0.0 - 1.0, 0.0 - 3.0)
    assert (goal.x, goal.y) == pytest.approx((3.0 + 2.0 * math.cos(direction), 1.0 + 2.0 * math.sin(direction)))
    assert goal.x < 3.0, "перед лицом - со стороны точки обзора, не со стороны робота"
    assert goal.yaw == pytest.approx(math.atan2(1.0 - goal.y, 3.0 - goal.x))
    fallback = fp.view_goal(goal)
    assert fallback.source == fp.VIEW_SOURCE_JOURNAL and (fallback.x, fallback.y, fallback.yaw) == (0.0, 0.0, 0.3)


@pytest.mark.unit
def test_near_view_is_kept():
    robot = (-5.0, 0.0, 0.0)
    place = _place(3.0, 1.0, 1.0, view=(1.5, 0.5, 0.3))
    (goal,) = fp.search_goals([place], robot)
    assert goal.source == fp.VIEW_SOURCE_JOURNAL and fp.view_goal(goal) is None
    assert (goal.x, goal.y) == (1.5, 0.5)


@pytest.mark.unit
def test_glances_wrap_around_pi():
    assert fp.glance_headings(3.0) == pytest.approx([3.7 - 2 * math.pi, 2.3])


@pytest.mark.unit
@pytest.mark.parametrize("age_s, words", [
    (30, "только что"),
    (60 * 1 + 130, "3 минуты назад"),
    (60 * 21, "21 минуту назад"),
    (60 * 11, "11 минут назад"),
    (60 * 5, "5 минут назад"),
])
def test_recent_times_in_words(age_s, words):
    assert fp.when_words(_NOW - age_s, _NOW) == words


@pytest.mark.unit
def test_days_in_words_are_moscow_time():
    # _NOW - 19:33 МСК 17.12.2025
    assert fp.when_words(_NOW - 3 * 3600, _NOW) == "сегодня в 16:33"
    assert fp.when_words(_NOW - 19 * 3600, _NOW) == "сегодня в 0:33"
    assert fp.when_words(_NOW - 20 * 3600, _NOW) == "вчера в 23:33"
    assert fp.when_words(_NOW - 3 * 86400, _NOW) == "14 декабря в 19:33"
    assert fp.when_words(_NOW - 400 * 86400, _NOW) == "12 ноября 2024 года в 19:33"


@pytest.mark.unit
def test_nearest_waypoint_within_the_radius():
    points = [{"name": "кухня", "x": 1.0, "y": 0.0}, {"name": "зал", "x": 2.5, "y": 0.0}, {"name": "битая"}]
    assert fp.nearest_waypoint((2.0, 0.0), points) == ("зал", pytest.approx(0.5))
    assert fp.nearest_waypoint((20.0, 0.0), points) == (None, None)
    assert fp.nearest_waypoint(None, points) == (None, None)


@pytest.mark.unit
def test_last_seen_is_the_latest_visit():
    rows = [
        {"t_start": _NOW - 7300, "t_end": _NOW - 7200, "person_x": 9.0, "person_y": 9.0},
        {"t_start": _NOW - 400, "t_end": _NOW - 300, "person_x": None, "person_y": None, "robot_x": 1.2,
         "robot_y": 0.1},
    ]
    seen = fp.last_seen(rows, _NOW, [{"name": "кухня", "x": 1.0, "y": 0.0}])
    assert seen["last_seen_words"] == "5 минут назад" and seen["last_seen_ago_s"] == 300.0
    assert seen["last_seen_point"] == [1.2, 0.1]
    assert seen["last_seen_place"] == "кухня" and seen["last_seen_place_m"] == pytest.approx(0.22, abs=0.01)
    assert fp.last_seen([], _NOW) == {}


# ---------------------------------------------------------------- тул


@pytest.fixture
def tools(monkeypatch):
    for name in (
        "rclpy", "rclpy.action", "geometry_msgs", "geometry_msgs.msg", "nav2_msgs", "nav2_msgs.action",
        "action_msgs", "action_msgs.srv", "action_msgs.msg", "std_msgs", "std_msgs.msg",
    ):
        monkeypatch.setitem(sys.modules, name, MagicMock())
    tools_pkg = types.ModuleType("rob_box_mcp_tools.tools")
    tools_pkg.__path__ = [str(_PKG / "tools")]
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.tools", tools_pkg)
    modules = {}
    for short in ("navigation", "people", "approach", "find_person"):
        full = f"rob_box_mcp_tools.tools.{short}"
        monkeypatch.delitem(sys.modules, full, raising=False)
        spec = importlib.util.spec_from_file_location(full, _PKG / "tools" / f"{short}.py")
        module = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(sys.modules, full, module)
        spec.loader.exec_module(module)
        modules[short] = module
    return types.SimpleNamespace(**modules)


class _Future:
    def __init__(self, result):
        self._result = result

    def add_done_callback(self, cb):
        cb(self)

    def result(self):
        return self._result


class _NavClient:
    """Фейк Nav2: цели запоминает (координаты - в момент отправки), отвечает статусами по очереди, потом успехом."""

    def __init__(self, statuses=(), accepted=True):
        self.goals = []
        self.statuses = list(statuses)
        self.accepted = accepted

    def wait_for_server(self, timeout_sec=0.0):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        pose = goal.pose.pose
        yaw = 2.0 * math.atan2(pose.orientation.z, pose.orientation.w)
        self.goals.append((goal.pose.header.frame_id, pose.position.x, pose.position.y, yaw))
        status = self.statuses.pop(0) if self.statuses else ao.GOAL_STATUS_SUCCEEDED
        handle = types.SimpleNamespace(
            accepted=self.accepted,
            get_result_async=lambda: _Future(types.SimpleNamespace(status=status)),
            cancel_goal_async=lambda: None,
        )
        return _Future(handle)


class _Sensors:
    """Фейк зрения: ответы на взгляды по очереди, дальше - пустой кадр (зрение живо)."""

    def __init__(self, looks=(), heard=True):
        self.looks = list(looks)
        self.heard = heard
        self.asked = []

    def observations(self, seconds):
        self.asked.append(seconds)
        sightings = self.looks.pop(0) if self.looks else []
        return list(sightings), self.heard

    def camera(self, seconds):
        return None

    def scan(self, seconds):
        return None

    def transforms(self, target, sources):
        return {}


class _Journal:
    """Фейк журнала встреч на активной карте."""

    def __init__(self, rows=(), map_id="map-1", fail=False):
        self.rows, self.map_id, self.fail = list(rows), map_id, fail
        self.asked = []

    def active_map_id(self):
        if self.fail:
            raise RuntimeError("database is locked")
        return self.map_id

    def visits(self, map_id, ids):
        self.asked.append((map_id, tuple(ids)))
        return [row for row in self.rows if any(str(row["person_id"]).startswith(i) for i in ids)]


class _Waypoints:
    def __init__(self, points=()):
        self.points = list(points)

    def list_waypoints(self):
        return list(self.points)


class _Locks:
    def __init__(self, answer=None):
        self.answer = answer

    def block(self):
        return self.answer


_PEOPLE = {"people": [
    {"id": "aaaa1111", "name": "Максим"},
    {"id": "bbbb2222", "name": "Софья"},
    {"id": "cccc3333", "name": None, "epithet": "Седой усач"},
], "total": 3}


def _people_call(ok=True):
    def call(op, flt, person_id, name):
        return ok, "" if ok else "owner_unavailable", _PEOPLE

    return call


def _maxim(**overrides):
    values = dict(
        class_name="face", source="oak_d", stamp=time.time(), frame_id="oak_rgb_camera_optical_frame",
        bbox=(640.0, 300.0, 60.0, 70.0), image=(1280, 720), confidence=0.9, candidate_id="aaaa1111ffff",
        base=(3.0, 0.0, 1.5),
    )
    values.update(overrides)
    return ap.Sighting(**values)


def _visit(x, y, view, t_end=_NOW - 3600.0, person_id="aaaa1111ffff"):
    return {
        "person_id": person_id, "t_start": t_end - 30.0, "t_end": t_end, "samples": 10,
        "robot_x": view[0], "robot_y": view[1], "robot_yaw": view[2],
        "person_x": x, "person_y": y, "person_source": "depth",
    }


def _tool(module, sensors, rows=(), nav=None, pose=None, journal=None, waypoints=(), locks=None, people=None):
    tool = module.FindPersonTool.__new__(module.FindPersonTool)
    tool.node = MagicMock()
    tool.nav_client = nav or _NavClient()
    tool.controller_halt = lambda reason, rounds=2: ao.CANCEL_NO_ACTIVE_GOAL
    tool.twist_locks = locks or _Locks()
    tool.goal_watch = None
    tool.localization_watch = None
    tool._pose_source = lambda: pose or mp.MapPose(mp.POSE_STATUS_OK, "map", x=0.0, y=0.0, theta=0.0)
    tool._people = people or _people_call()
    tool._sensors = sensors
    tool._path_check = None
    tool._waypoints = _Waypoints(waypoints)
    store = journal if journal is not None else _Journal(rows)
    tool._journal_factory = lambda: store
    tool._journal = None
    return tool


@pytest.fixture
def clock(monkeypatch, tools):
    monkeypatch.setattr(tools.find_person.time, "time", lambda: _NOW)
    return _NOW


@pytest.mark.unit
def test_person_in_view_is_approached_without_trips(tools, clock):
    sensors = _Sensors([[_maxim()]])
    tool = _tool(tools.find_person, sensors, rows=[_visit(9.0, 0.0, (7.0, 0.0, 0.0))])
    res = tool.execute(name="Максима")
    assert res.success is True, res.error
    assert res.data["found_at"] == "here" and res.data["places_checked"] == 0
    assert res.data[kn.APPROACH_NAME_FIELD] == "Максим" and res.data["person_id"] == "aaaa1111"
    assert len(tool.nav_client.goals) == 1, "только подъезд"
    _frame, x, y, _yaw = tool.nav_client.goals[0]
    assert (x, y) == pytest.approx((3.0 - ap.STOP_DISTANCE_M + ap.ARRIVE_SLACK_M, 0.0))


@pytest.mark.unit
def test_the_one_found_by_nickname_is_not_called_by_it(tools, clock):
    """#3781: нашёл и встал перед ним - имени в данных нет, кличка - под ``about_only``, только для рассказа другим."""
    tool = _tool(tools.find_person, _Sensors([[_maxim(candidate_id="cccc3333ffff")]]))
    res = tool.execute(name="Седого усача")
    assert res.success is True, res.error
    assert res.data["found_at"] == "here" and res.data["person_id"] == "cccc3333"
    assert res.data[kn.APPROACH_NAME_FIELD] is None and res.data["about_only"] == {"nickname": "Седой усач"}


@pytest.mark.unit
def test_nickname_names_the_one_who_was_not_found(tools, clock):
    """Не нашёл - он не слышит: доклад тому, кто просил, зовёт его кличкой."""
    rows = [_visit(6.0, 2.0, (4.5, 2.0, 0.0), person_id="cccc3333ffff")]
    res = _tool(tools.find_person, _Sensors(), rows=rows).execute(name="Седого усача")
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == tools.find_person.FIND_NOT_FOUND
    assert res.data[kn.APPROACH_NAME_FIELD] == "Седой усач" and res.data["about_only"] == {"nickname": "Седой усач"}


@pytest.mark.unit
def test_drives_to_the_most_probable_place_and_approaches(tools, clock):
    """Журнал: у окна (место 1) - три свежие встречи, у двери (место 2) - одна старая. Едет к окну, видит, подъезжает."""
    rows = [
        _visit(6.0, 2.0, (4.5, 2.0, 0.0), t_end=_NOW - 600),
        _visit(6.1, 2.1, (4.5, 2.0, 0.0), t_end=_NOW - 1200),
        _visit(5.9, 1.9, (4.5, 2.0, 0.0), t_end=_NOW - 1800),
        _visit(-3.0, 0.0, (-1.5, 0.0, math.pi), t_end=_NOW - 5 * 86400),
    ]
    sensors = _Sensors([[], [_maxim(base=(1.5, 0.0, 1.5))]])
    tool = _tool(tools.find_person, sensors, rows=rows)
    res = tool.execute(name="Максим")
    assert res.success is True, res.error
    assert res.data["found_at"] == "place" and res.data["places_checked"] == 1 and res.data["places_known"] == 2
    assert res.data["place"]["probability"] > 0.5
    assert sensors.asked == [tools.approach.LOOK_S, tools.find_person.LOOK_PLACE_S]
    trip, approach = tool.nav_client.goals
    assert trip[1:3] == pytest.approx((4.5, 2.0)) and trip[3] == pytest.approx(math.atan2(0.0, 1.5), abs=0.05)
    assert approach[0] == "map"


@pytest.mark.unit
def test_glances_left_and_right_before_leaving_a_place(tools, clock):
    rows = [_visit(4.0, 0.0, (2.0, 0.0, 0.0))]
    sensors = _Sensors([[], [], [], [_maxim()]])  # здесь, место прямо, +40°, -40° - увидел
    nav = _NavClient()
    tool = _tool(tools.find_person, sensors, rows=rows, nav=nav)
    res = tool.execute(name="Максим")
    assert res.success is True and res.data["found_at"] == "place"
    yaws = [goal[3] for goal in nav.goals]
    assert yaws[:3] == pytest.approx([0.0, 0.7, -0.7], abs=1e-6), "место, поворот влево, поворот вправо"
    assert len(nav.goals) == 4, "три цели поиска и подъезд"


@pytest.mark.unit
def test_not_found_tells_when_and_where_last_seen(tools, clock):
    rows = [
        _visit(6.0, 2.0, (4.5, 2.0, 0.0), t_end=_NOW - 3 * 3600),
        _visit(-3.0, 0.0, (-1.5, 0.0, math.pi), t_end=_NOW - 5 * 86400),
    ]
    tool = _tool(
        tools.find_person, _Sensors(), rows=rows, waypoints=[{"name": "окно", "x": 6.5, "y": 2.0, "theta": 0.0}]
    )
    res = tool.execute(name="Максим", places=2)
    assert res.success is False
    assert res.data[kn.NAV_OUTCOME_FIELD] == tools.find_person.FIND_NOT_FOUND == "person_not_found"
    assert res.data["places_checked"] == 2 and res.data["journal"] == "ok"
    assert res.data["last_seen_words"] == "сегодня в 16:33" and res.data["last_seen_place"] == "окно"
    assert res.message == "Не нашёл: Максим. Последний раз видел сегодня в 16:33 у точки «окно»"
    assert len(tool.nav_client.goals) == 6, "два места, на каждом - цель и два поворота"


@pytest.mark.unit
def test_unreachable_place_is_skipped(tools, clock):
    rows = [_visit(6.0, 2.0, (4.5, 2.0, 0.0), t_end=_NOW - 60), _visit(-3.0, 0.0, (-1.5, 0.0, math.pi))]
    nav = _NavClient(statuses=[ao.GOAL_STATUS_ABORTED])
    sensors = _Sensors([[], [_maxim()]])
    tool = _tool(tools.find_person, sensors, rows=rows, nav=nav)
    res = tool.execute(name="Максим")
    assert res.success is True and res.data["places_checked"] == 2
    assert nav.goals[1][1:3] == pytest.approx((-1.5, 0.0)), "второе место после недоступного первого"


@pytest.mark.unit
def test_stops_in_front_of_the_person_instead_of_driving_past(tools, clock):
    rows = [_visit(3.0, 1.0, (0.0, 0.0, 0.3), t_end=_NOW - 300)]
    sensors = _Sensors([[], [_maxim()]])
    pose = mp.MapPose(mp.POSE_STATUS_OK, "map", x=25.0, y=-2.0, theta=math.pi)
    tool = _tool(tools.find_person, sensors, rows=rows, pose=pose)
    res = tool.execute(name="Максим")
    assert res.success is True and res.data["found_at"] == "place" and res.data["places_checked"] == 1
    trip = tool.nav_client.goals[0]
    assert math.hypot(trip[1] - 3.0, trip[2] - 1.0) == pytest.approx(fp.FRONT_STOP_M, abs=0.05)
    assert trip[1:3] != pytest.approx((0.0, 0.0)), "встал перед лицом, а не в утренней точке обзора (0; 0)"
    assert trip[1] < 3.0, "со стороны лица"


@pytest.mark.unit
def test_front_of_the_place_unreachable_falls_back_to_the_view(tools, clock):
    rows = [_visit(3.0, 1.0, (0.0, 0.0, 0.3), t_end=_NOW - 300)]
    nav = _NavClient(statuses=[ao.GOAL_STATUS_ABORTED])
    sensors = _Sensors([[], [_maxim()]])
    pose = mp.MapPose(mp.POSE_STATUS_OK, "map", x=25.0, y=-2.0, theta=math.pi)
    tool = _tool(tools.find_person, sensors, rows=rows, nav=nav, pose=pose)
    res = tool.execute(name="Максим")
    assert res.success is True and res.data["places_checked"] == 1
    assert nav.goals[1][1:3] == pytest.approx((0.0, 0.0)), "перед местом не встать - точка обзора из журнала"


@pytest.mark.unit
def test_not_seen_in_front_of_the_place_looks_from_the_view(tools, clock):
    """Перед местом встал, но человека не видно (стена, шкаф) - посмотреть оттуда, откуда видели в прошлый раз."""
    rows = [_visit(3.0, 1.0, (0.0, 0.0, 0.3), t_end=_NOW - 300)]
    glances_in_front = 1 + len(fp.GLANCE_OFFSETS_RAD)
    sensors = _Sensors([[]] + [[]] * glances_in_front + [[_maxim()]])
    pose = mp.MapPose(mp.POSE_STATUS_OK, "map", x=25.0, y=-2.0, theta=math.pi)
    tool = _tool(tools.find_person, sensors, rows=rows, pose=pose)
    res = tool.execute(name="Максим")
    assert res.success is True and res.data["found_at"] == "place" and res.data["places_checked"] == 1
    goals = tool.nav_client.goals
    first_stop = math.hypot(goals[0][1] - 3.0, goals[0][2] - 1.0)
    assert first_stop == pytest.approx(fp.FRONT_STOP_M, abs=0.05), "сначала - перед лицом"
    assert goals[glances_in_front][1:3] == pytest.approx((0.0, 0.0)), "потом - точка обзора из журнала"



@pytest.mark.unit
def test_front_of_the_place_unreachable_looks_from_where_it_stopped(tools, clock):
    """Стенд 18.12.2026, №79: цель «перед местом» у украшения холла - Nav2 не строил путь, а робот стоял в 3,2 м от
    Петра Сергеевича лицом к нему. Сначала осмотреться оттуда; точка обзора за ним - только если не видно."""
    rows = [_visit(3.0, 1.0, (0.0, 0.0, 0.3), t_end=_NOW - 300)]
    nav = _NavClient(statuses=[ao.GOAL_STATUS_ABORTED])
    sensors = _Sensors([[], [_maxim()]])
    tool = _tool(tools.find_person, sensors, rows=rows, nav=nav)
    far = mp.MapPose(mp.POSE_STATUS_OK, "map", x=25.0, y=-2.0, theta=math.pi)
    near = mp.MapPose(mp.POSE_STATUS_OK, "map", x=6.4, y=0.0, theta=math.pi)
    tool._pose_source = lambda: far if not nav.goals else near
    res = tool.execute(name="Максим")
    assert res.success is True and res.data["found_at"] == "place" and res.data["places_checked"] == 1
    _frame, x, y, yaw = nav.goals[1]
    assert (x, y) == pytest.approx((6.4, 0.0)), "поворот там, где встал"
    assert yaw == pytest.approx(math.atan2(1.0, 3.0 - 6.4)), "лицом к месту"
    assert all(goal[1:3] != pytest.approx((0.0, 0.0)) for goal in nav.goals), "в точку обзора за ним не ездил"


@pytest.mark.unit
def test_not_seen_from_where_it_stopped_goes_to_the_view(tools, clock):
    rows = [_visit(3.0, 1.0, (0.0, 0.0, 0.3), t_end=_NOW - 300)]
    nav = _NavClient(statuses=[ao.GOAL_STATUS_ABORTED])
    glances_here = 1 + len(fp.GLANCE_OFFSETS_RAD)
    sensors = _Sensors([[]] + [[]] * glances_here + [[_maxim()]])
    tool = _tool(tools.find_person, sensors, rows=rows, nav=nav)
    far = mp.MapPose(mp.POSE_STATUS_OK, "map", x=25.0, y=-2.0, theta=math.pi)
    near = mp.MapPose(mp.POSE_STATUS_OK, "map", x=6.4, y=0.0, theta=math.pi)
    tool._pose_source = lambda: far if not nav.goals else near
    res = tool.execute(name="Максим")
    assert res.success is True and res.data["places_checked"] == 1
    view_trips = [goal for goal in nav.goals if goal[1:3] == pytest.approx((0.0, 0.0))]
    assert view_trips, "не видно с места остановки - точка обзора"


class _PathCheck:
    """Фейк планировщика Nav2 (``ComputePathToPose``): ответы по порядку вопросов, дальше - путь есть."""

    def __init__(self, tools, verdicts):
        self.verdict = tools.find_person.approach_tools.PathVerdict
        self.verdicts = [self.verdict(*v) for v in verdicts]
        self.asked = []

    @contextlib.contextmanager
    def session(self):
        def ask(goal, heading, frame_id):
            self.asked.append(tuple(goal))
            return self.verdicts.pop(0) if self.verdicts else self.verdict(True, 1.0)

        yield ask


def _from_the_toilet(tools, verdicts, sensors=None):
    rows = [_visit(3.0, 1.0, (0.0, 0.0, 0.3), t_end=_NOW - 300)]
    pose = mp.MapPose(mp.POSE_STATUS_OK, "map", x=25.0, y=-2.0, theta=math.pi)
    tool = _tool(tools.find_person, sensors or _Sensors([[], [_maxim()]]), rows=rows, pose=pose)
    tool._path_check = _PathCheck(tools, verdicts)
    return tool


@pytest.mark.unit
def test_front_options_start_on_the_line_and_face_the_place():
    place = _place(3.0, 1.0, 1.0, view=(0.0, 0.0, 0.3))
    goal = fp.SearchGoal(0.0, 0.0, 0.0, place, fp.VIEW_SOURCE_FRONT)
    options = fp.front_options(goal)
    assert len(options) == len(fp.FRONT_STOPS_M) * len(fp.FRONT_SWINGS_RAD)
    (first,) = fp.search_goals([place], (25.0, -2.0, math.pi))
    assert (options[0].x, options[0].y) == pytest.approx((first.x, first.y)), "первая - точка search_goals"
    swings = len(fp.FRONT_SWINGS_RAD)
    for option in options[:swings]:
        assert math.hypot(option.x - 3.0, option.y - 1.0) == pytest.approx(fp.FRONT_STOP_M), "сначала сбоку, не дальше"
    assert math.hypot(options[swings].x - 3.0, options[swings].y - 1.0) == pytest.approx(fp.FRONT_STOPS_M[1])
    for option in options:
        assert option.yaw == pytest.approx(math.atan2(1.0 - option.y, 3.0 - option.x))


@pytest.mark.unit
def test_taken_front_point_is_replaced_by_a_side_one_at_the_same_distance(tools, clock):
    """Стенд 18.12.2026: (4,87; 0,78) у украшения холла - планировщик не строит путь (№81); дальше по той же прямой
    украшение заслонило Петра Сергеевича (№83). Следующий кандидат - сбоку, на том же расстоянии от места."""
    tool = _from_the_toilet(tools, [(False,), (True, 21.5)])
    res = tool.execute(name="Максим")
    assert res.success is True and res.data["found_at"] == "place"
    trip = tool.nav_client.goals[0]
    assert math.hypot(trip[1] - 3.0, trip[2] - 1.0) == pytest.approx(fp.FRONT_STOP_M, abs=0.05)
    (on_line,) = fp.search_goals([_place(3.0, 1.0, 1.0, view=(0.0, 0.0, 0.3))], (25.0, -2.0, math.pi))
    assert math.hypot(trip[1] - on_line.x, trip[2] - on_line.y) > 0.5, "не на занятой прямой"
    assert trip[1] < 3.0, "перед лицом - со стороны точки обзора"


@pytest.mark.unit
def test_no_free_front_point_goes_straight_to_the_view(tools, clock):
    count = len(fp.FRONT_STOPS_M) * len(fp.FRONT_SWINGS_RAD)
    tool = _from_the_toilet(tools, [(False,)] * count)
    res = tool.execute(name="Максим")
    assert res.success is True and res.data["places_checked"] == 1
    assert tool.nav_client.goals[0][1:3] == pytest.approx((0.0, 0.0)), "без минуты попыток у занятой клетки"
    assert len(tool._path_check.asked) >= count


@pytest.mark.unit
def test_detour_front_option_is_skipped(tools, clock):
    """Кандидат за стеной: путь втрое длиннее прямой - не «перед местом», а объезд."""
    tool = _from_the_toilet(tools, [(True, 80.0), (True, 21.5)])
    tool.execute(name="Максим")
    trip = tool.nav_client.goals[0]
    second = fp.front_options(fp.search_goals(
        [_place(3.0, 1.0, 1.0, view=(0.0, 0.0, 0.3))], (25.0, -2.0, math.pi))[0])[1]
    assert trip[1:3] == pytest.approx((second.x, second.y), abs=0.05)


@pytest.mark.unit
def test_silent_planner_keeps_the_front_point(tools, clock):
    tool = _from_the_toilet(tools, [(None,)])
    tool.execute(name="Максим")
    trip = tool.nav_client.goals[0]
    assert math.hypot(trip[1] - 3.0, trip[2] - 1.0) == pytest.approx(fp.FRONT_STOP_M, abs=0.05)


@pytest.mark.unit
def test_here_goal_faces_the_place_and_keeps_its_reach():
    place = _place(3.0, 1.0, 1.0, view=(0.0, 0.0, 0.3))
    goal = fp.SearchGoal(4.9, 0.8, math.pi, place, fp.VIEW_SOURCE_FRONT)
    near = mp.MapPose(mp.POSE_STATUS_OK, "map", x=6.4, y=0.0, theta=0.0)
    here = fp.here_goal(near, goal)
    assert here.source == fp.VIEW_SOURCE_HERE and (here.x, here.y) == (6.4, 0.0)
    assert here.yaw == pytest.approx(math.atan2(1.0, -3.4))
    far = mp.MapPose(mp.POSE_STATUS_OK, "map", x=25.0, y=-2.0, theta=0.0)
    assert fp.here_goal(far, goal) is None
    assert fp.here_goal(mp.MapPose(mp.POSE_STATUS_NO_TRANSFORM, "map"), goal) is None

@pytest.mark.unit
def test_cancelled_trip_ends_the_search(tools, clock):
    rows = [_visit(6.0, 2.0, (4.5, 2.0, 0.0)), _visit(-3.0, 0.0, (-1.5, 0.0, math.pi))]
    nav = _NavClient(statuses=[ao.GOAL_STATUS_CANCELED])
    tool = _tool(tools.find_person, _Sensors(), rows=rows, nav=nav)
    res = tool.execute(name="Максим")
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_CANCELED
    assert res.data["places_checked"] == 1 and len(nav.goals) == 1
    assert res.data[kn.NAV_TARGET_FIELD] == "Максим"


@pytest.mark.unit
def test_nav2_that_takes_no_goals_ends_the_search(tools, clock):
    """Сервер Nav2 не активен: робот не сдвинется ни к одному месту. «Не нашёл» было бы неправдой - он не искал."""
    rows = [_visit(6.0, 2.0, (4.5, 2.0, 0.0)), _visit(-3.0, 0.0, (-1.5, 0.0, math.pi))]
    nav = _NavClient(accepted=False)
    tool = _tool(tools.find_person, _Sensors(), rows=rows, nav=nav)
    res = tool.execute(name="Максим")
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_REJECTED
    assert len(nav.goals) == 1, "к следующему месту не пробует"
    assert "Не нашёл" not in res.message


@pytest.mark.unit
def test_never_seen_on_this_map(tools, clock):
    tool = _tool(tools.find_person, _Sensors(), rows=[_visit(1.0, 1.0, (0.0, 0.0, 0.0), person_id="bbbb2222")])
    res = tool.execute(name="Максим")
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == "person_never_seen"
    assert res.data["journal"] == "empty" and res.message == "Не встречал на этой карте: Максим"
    assert tool.nav_client.goals == []


@pytest.mark.unit
@pytest.mark.parametrize("journal, state", [(_Journal(map_id=None), "no_map"), (_Journal(fail=True), "error")])
def test_journal_without_map_or_broken(tools, clock, journal, state):
    tool = _tool(tools.find_person, _Sensors(), journal=journal)
    res = tool.execute(name="Максим")
    assert res.success is False and res.data["journal"] == state
    assert res.data[kn.NAV_OUTCOME_FIELD] == "person_never_seen" and tool.nav_client.goals == []


@pytest.mark.unit
def test_unknown_name_and_silent_vision_are_refused(tools, clock):
    sensors = _Sensors()
    res = _tool(tools.find_person, sensors).execute(name="Вася")
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == kn.APPROACH_UNKNOWN_NAME
    assert sensors.asked == []
    silent = _tool(tools.find_person, _Sensors(heard=False), rows=[_visit(1.0, 1.0, (0.0, 0.0, 0.0))])
    res = silent.execute(name="Максим")
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == kn.APPROACH_VISION_SILENT
    assert silent.nav_client.goals == []
    empty = _tool(tools.find_person, _Sensors()).execute(name="  ")
    assert empty.success is False and empty.data[kn.NAV_OUTCOME_FIELD] == kn.APPROACH_UNKNOWN_NAME


@pytest.mark.unit
def test_held_wheel_refuses_before_looking(tools, clock):
    sensors = _Sensors([[_maxim()]])
    tool = _tool(tools.find_person, sensors, locks=_Locks(ao.NAV_LOCK_HELD))
    res = tool.execute(name="Максим")
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCK_HELD
    assert sensors.asked == [] and tool.nav_client.goals == []


@pytest.mark.unit
def test_search_stops_when_the_budget_runs_out(tools, clock, monkeypatch):
    rows = [_visit(6.0, 2.0, (4.5, 2.0, 0.0)), _visit(-3.0, 0.0, (-1.5, 0.0, math.pi))]
    monkeypatch.setattr(tools.find_person, "FIND_BUDGET_S", 10.0)
    tool = _tool(tools.find_person, _Sensors(), rows=rows)
    res = tool.execute(name="Максим")
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == "person_not_found"
    assert res.data["places_checked"] == 0 and tool.nav_client.goals == []


@pytest.mark.unit
def test_tool_contract(tools):
    tool = _tool(tools.find_person, _Sensors())
    assert tool.name == "find_person" == tools.find_person.FIND_TOOL and tool.slice == "personality"
    assert tool.llm_visible is True, "ядро 0.7.130 знает тул: класс, владелец, поздний итог, фразы"
    assert kn.TOOL_CLASSES["find_person"] == "action.motion" and "find_person" in kn.LATE_SPOKEN_TOOLS
    assert tool.event_source == "action:/navigate_to_pose"
    params = {p.name: p for p in tool.parameters}
    assert set(params) == {"name", "places", "distance"} and params["name"].required
    assert (params["places"].default, params["places"].minimum, params["places"].maximum) == (
        fp.DEFAULT_PLACES, fp.PLACES_RANGE[0], fp.PLACES_RANGE[1]
    )
    distance = params["distance"]
    assert (distance.default, distance.minimum, distance.maximum) == (
        ap.STOP_DISTANCE_M, ap.STOP_DISTANCE_MIN_M, ap.STOP_DISTANCE_MAX_M
    )


@pytest.mark.unit
def test_constructor_opens_the_journal_lazily(tools):
    opened = []
    node = MagicMock()
    tool = tools.find_person.FindPersonTool(node, journal_factory=lambda: opened.append(1) or _Journal())
    assert opened == [] and tool._waypoints is None
    assert tool.twist_locks is tools.navigation.twist_mux_locks(node)


@pytest.mark.unit
def test_outcome_kinds_and_fields_are_the_cores(tools):
    """Виды исхода и поля данных - контракт с ядром диалога: фразы строит ядро (``kn.FIND_TOOL_PHRASES``)."""
    module = tools.find_person
    assert (module.FIND_NOT_FOUND, module.FIND_NEVER_SEEN) == (kn.FIND_NOT_FOUND, kn.FIND_NEVER_SEEN)
    assert (module.FOUND_AT_FIELD, module.FOUND_HERE, module.FOUND_PLACE) == (
        kn.FIND_FOUND_AT_FIELD, kn.FIND_HERE, kn.FIND_AT_PLACE
    )
    assert module.JOURNAL_FIELD == kn.FIND_JOURNAL_FIELD
    assert {module.JOURNAL_EMPTY, module.JOURNAL_NO_MAP, module.JOURNAL_ERROR} == set(kn.FIND_JOURNAL_STATES)
    assert "last_seen_words" == kn.FIND_SEEN_WORDS_FIELD and "last_seen_place" == kn.FIND_SEEN_PLACE_FIELD


# ---------------------------------------------------------------- v2: подъехать к далёкому, догнать по свежей встрече


def _body(base, bbox=(640.0, 400.0, 120.0, 380.0), **overrides):
    values = dict(
        class_name="person", source="oak_d", stamp=time.time(), frame_id="oak_rgb_camera_optical_frame",
        bbox=bbox, image=(1280, 720), confidence=0.9, candidate_id="", base=base,
    )
    values.update(overrides)
    return ap.Sighting(**values)


@pytest.mark.unit
def test_far_unknown_person_is_approached_and_then_recognized(tools, clock):
    """Стенд 17.12: Максим в кадре в 5,8 м, лицо не узнать - подъехать до 2 м и взглянуть ещё раз."""
    sensors = _Sensors([[_body(base=(5.5, 0.0, 0.9))], [_maxim(base=(2.0, 0.0, 1.5))]])
    tool = _tool(tools.find_person, sensors, rows=[_visit(9.0, 9.0, (8.0, 8.0, 0.0))])
    res = tool.execute(name="Максим")
    assert res.success is True and res.data["found_at"] == "here" and res.data["closer"] == 1
    closer_goal = tool.nav_client.goals[0]
    assert closer_goal[1:3] == pytest.approx((5.5 - fp.CLOSER_STOP_M + ap.ARRIVE_SLACK_M, 0.0), abs=0.01)
    assert res.data["places_checked"] == 0, "журнал не понадобился"


@pytest.mark.unit
def test_timed_out_trip_is_skipped_not_the_end_of_the_search(tools, clock, monkeypatch):
    """Стенд 17.12 22:59Z: подъезд к далёкому незнакомцу вышел за срок - поиск дальше, итог «не нашёл», а не ошибка."""
    module = tools.find_person
    original = module._send_nav_goal
    goals = []

    def closer_trip_times_out(*args, **kwargs):
        goals.append((args[2], args[3]))
        if len(goals) == 1:
            data = {kn.NAV_OUTCOME_FIELD: ao.NAV_TIMEOUT}
            return module.MCPToolResult(success=False, error="Навигация превысила таймаут", data=data)
        return original(*args, **kwargs)

    monkeypatch.setattr(module, "_send_nav_goal", closer_trip_times_out)
    sensors = _Sensors([[_body(base=(5.5, 0.0, 0.9))]])
    tool = _tool(module, sensors, rows=[_visit(4.0, 0.0, (2.0, 0.0, 0.0))])
    res = tool.execute(name="Максим", places=1)
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == module.FIND_NOT_FOUND
    assert res.data["closer"] == 1 and res.data["places_checked"] == 1, "после таймаута - место из журнала"
    assert goals[1] == pytest.approx((2.0, 0.0)), "вторая цель - точка обзора места"
    assert res.message.startswith("Не нашёл: Максим")


def _approach_answers(tools, monkeypatch, outcome):
    """Подъезд (``approach._send_nav_goal``) отвечает исходом ``outcome``; сроки подъездов - в списке."""
    timeouts = []

    def answer(*args, **kwargs):
        timeouts.append(kwargs.get("timeout"))
        data = {kn.NAV_OUTCOME_FIELD: outcome}
        return tools.approach.MCPToolResult(success=False, error=f"подъезд: {outcome}", data=data)

    monkeypatch.setattr(tools.approach, "_send_nav_goal", answer)
    return timeouts


@pytest.mark.unit
def test_found_at_a_place_but_not_reached_is_still_found(tools, clock, monkeypatch):
    """Стенд 18.12 00:35Z: Максим найден на месте журнала, подъезд вышел за срок - итог «нашёл», а не «не доехал»."""
    timeouts = _approach_answers(tools, monkeypatch, ao.NAV_TIMEOUT)
    sensors = _Sensors([[], [_maxim(base=(3.0, 0.0, 1.5))]])
    tool = _tool(tools.find_person, sensors, rows=[_visit(6.0, 0.0, (4.0, 0.0, 0.0))])
    res = tool.execute(name="Максим")
    assert res.success is True and res.data["found_at"] == "place"
    assert res.data["approached"] is False and res.data["approach_outcome"] == ao.NAV_TIMEOUT
    assert res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_SUCCEEDED and res.data[kn.APPROACH_NAME_FIELD] == "Максим"
    assert res.message.startswith("Нашёл: Максим, но подъехать не вышло")
    assert timeouts == [tools.find_person.FOUND_APPROACH_TIMEOUT_S], "подъезд к найденному - 120 с, не 60"


@pytest.mark.unit
def test_found_and_reached_says_approached(tools, clock):
    sensors = _Sensors([[], [_maxim(base=(1.5, 0.0, 1.5))]])
    tool = _tool(tools.find_person, sensors, rows=[_visit(6.0, 2.0, (4.5, 2.0, 0.0))])
    res = tool.execute(name="Максим")
    assert res.success is True and res.data["approached"] is True and "approach_outcome" not in res.data


@pytest.mark.unit
@pytest.mark.parametrize("found_here, outcome", [(True, ao.NAV_TIMEOUT), (False, ao.NAV_CANCELED)])
def test_other_failed_approaches_stay_failures(tools, clock, monkeypatch, found_here, outcome):
    """В кадре сразу (фраза ядра - «Подъехал…») и «стой» во время подъезда - неуспех, как раньше."""
    _approach_answers(tools, monkeypatch, outcome)
    looks = [[_maxim()]] if found_here else [[], [_maxim(base=(3.0, 0.0, 1.5))]]
    tool = _tool(tools.find_person, _Sensors(looks), rows=[_visit(6.0, 0.0, (4.0, 0.0, 0.0))])
    res = tool.execute(name="Максим")
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == outcome
    assert "approached" not in res.data


@pytest.mark.unit
def test_near_unknown_person_is_not_chased(tools, clock):
    sensors = _Sensors([[_body(base=(2.5, 0.0, 0.9))]])
    tool = _tool(tools.find_person, sensors, rows=[_visit(4.0, 0.0, (2.0, 0.0, 0.0))])
    res = tool.execute(name="Максим", places=1)
    assert res.data["closer"] == 0
    assert tool.nav_client.goals[0][1:3] == pytest.approx((2.0, 0.0)), "сразу к месту журнала"


@pytest.mark.unit
def test_body_with_someone_elses_face_is_not_chased(tools, clock):
    sofia = _maxim(candidate_id="bbbb2222ffff", bbox=(640.0, 260.0, 40.0, 48.0), base=None)
    sensors = _Sensors([[_body(base=(5.5, 0.0, 0.9)), sofia]])
    tool = _tool(tools.find_person, sensors, rows=[_visit(4.0, 0.0, (2.0, 0.0, 0.0))])
    res = tool.execute(name="Максим", places=1)
    assert res.data["closer"] == 0


@pytest.mark.unit
def test_unknown_people_skips_bodies_with_known_faces_and_sorts_by_height():
    far = _body(base=None, bbox=(300.0, 400.0, 60.0, 200.0))
    near = _body(base=None, bbox=(900.0, 400.0, 150.0, 450.0))
    owned = _body(base=None, bbox=(600.0, 400.0, 150.0, 500.0))
    face = _maxim(candidate_id="bbbb2222ffff", bbox=(600.0, 250.0, 40.0, 48.0))
    assert fp.unknown_people([far, near, owned, face], ["aaaa1111"]) == [near, far]
    assert fp.unknown_people([owned, face], ["bbbb2222"]) == [owned], "лицо искомого - не помеха"


class _JournalSequence(_Journal):
    """Журнал, который меняется между чтениями: встреча появилась, пока робот искал."""

    def __init__(self, reads):
        super().__init__(reads[0])
        self.reads = list(reads)

    def visits(self, map_id, ids):
        rows = self.reads.pop(0) if len(self.reads) > 1 else self.reads[0]
        self.rows = rows
        return super().visits(map_id, ids)


@pytest.mark.unit
def test_fresh_sighting_during_the_search_is_caught_up(tools, clock):
    """Стенд 17.12: «не нашёл… последний раз видел только что» - студент ходит. Догнать по свежей встрече."""
    old = _visit(4.0, 0.0, (2.0, 0.0, 0.0), t_end=_NOW - 3600)
    fresh = _visit(10.0, 3.0, (9.0, 1.0, 0.0), t_end=_NOW + 5)
    journal = _JournalSequence([[old], [old, fresh]])
    sensors = _Sensors([[], [], [], [], [_maxim()]])  # здесь, место прямо/±40° - пусто, у свежей встречи - он
    tool = _tool(tools.find_person, sensors, journal=journal)
    res = tool.execute(name="Максим", places=1)
    assert res.success is True and res.data["caught_up"] is True and res.data["found_at"] == "place"
    trip = tool.nav_client.goals[3]
    x, y, yaw = fp.line_view((0.0, 0.0, 0.0), (10.0, 3.0))
    assert trip[1:3] == pytest.approx((x, y), abs=0.01) and trip[3] == pytest.approx(yaw, abs=0.01)


@pytest.mark.unit
def test_fresh_rows_and_goal():
    rows = [_visit(1.0, 1.0, (0.0, 0.0, 0.0), t_end=_NOW - 10), _visit(5.0, 0.0, (3.0, 0.0, 0.0), t_end=_NOW + 1)]
    assert fp.fresh_rows(rows, _NOW) == rows[1:]
    goal = fp.fresh_goal(rows[1], (0.0, 0.0, 0.0))
    assert goal.source == fp.VIEW_SOURCE_FRESH and (goal.x, goal.y) == pytest.approx((3.5, 0.0))
    assert fp.fresh_goal({"t_end": 1.0}, (0.0, 0.0, 0.0)) is None
