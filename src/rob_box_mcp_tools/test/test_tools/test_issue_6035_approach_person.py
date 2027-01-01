"""#6035: тул ``approach_person`` - подъехать к человеку в кадре и встать к нему лицом.

Контракт:
  1. Кого: ближайший человек передней камеры (``person``/``face``, источник ``oak_d``); по имени - запись лица из
     службы ``/perception/people`` (имя в падеже: «к Маше» - «Маша»), наблюдение с её ``candidate_id``.
  2. Где: точка детекции в ``map``, иначе в ``base_link`` + поза робота, иначе (без глубины) направление по боксу и
     ``camera_info``, дальность - ближайшая группа лучей лидара в секторе бокса.
  3. Куда: цель Nav2 в ``map`` на прямой к человеку за дистанцию остановки до него, курсом на него; ехать меньше
     0.2 м (или человек ближе дистанции) - только поворот на месте.
  4. Отказы до цели - кодом, с видом исхода в данных: руль занят, имя неизвестно, служба лиц молчит, человека не
     видно, зрение молчит, расстояние не определить, поза неизвестна. Цель при отказе не уходит.
"""

import contextlib
import importlib.util
import math
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools import map_pose as mp
from rob_box_mcp_tools.core import action_outcome as ao
from rob_box_mcp_tools.core import approach as ap
from rob_box_nav_common.tf_lookup import RigidTransform

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"

#: База ← оптический кадр камеры, смотрящей вперёд (REP-103: z вперёд, x вправо, y вниз).
_OPTICAL = (-0.5, 0.5, -0.5, 0.5)
_IDENTITY = (0.0, 0.0, 0.0, 1.0)
_CAMERA = ap.Intrinsics(fx=600.0, fy=600.0, cx=640.0, cy=360.0, width=1280, height=720)
#: Цель при дистанции 1.2 м - ближе к человеку на допуск Nav2: робот встаёт на входе в круг допуска.
_AIM = ap.STOP_DISTANCE_M - ap.ARRIVE_SLACK_M


def _sighting(**overrides):
    values = dict(
        class_name="person", source="oak_d", stamp=100.0, frame_id="oak_rgb_camera_optical_frame",
        bbox=(640.0, 360.0, 120.0, 400.0), image=(1280, 720), confidence=0.9,
    )
    values.update(overrides)
    return ap.Sighting(**values)


def _pixel_for(angle_deg, camera=_CAMERA):
    """Столбец пикселя, луч через который смотрит на ``angle_deg`` влево от оси камеры."""
    return camera.cx - camera.fx * math.tan(math.radians(angle_deg))


# ---------------------------------------------------------------- core.approach: кого


@pytest.mark.unit
def test_nearest_measured_person_is_the_target():
    far = _sighting(base=(4.0, 0.0, 0.5))
    near = _sighting(base=(2.0, 1.0, 0.5))
    chair = _sighting(class_name="chair", base=(1.0, 0.0, 0.3))
    assert ap.pick_target([far, chair, near]) is near


@pytest.mark.unit
def test_ceiling_camera_and_stale_frames_are_ignored():
    ceiling = _sighting(source="ceiling_camera", base=(1.0, 0.0, 0.0))
    stale = _sighting(stamp=97.0, base=(1.5, 0.0, 0.0))
    current = _sighting(stamp=100.0, base=(3.0, 0.0, 0.0))
    assert ap.pick_target([ceiling, stale, current]) is current
    assert ap.pick_target([ceiling]) is None


@pytest.mark.unit
def test_without_depth_the_tallest_box_is_the_nearest():
    small = _sighting(bbox=(300.0, 360.0, 50.0, 150.0))
    tall = _sighting(bbox=(900.0, 360.0, 120.0, 500.0))
    assert ap.pick_target([small, tall]) is tall


@pytest.mark.unit
def test_who_raised_a_hand_is_called_before_the_nearest():
    """#7602: «подъезжай к тому, кто поднимет руку» - не к тому, кто просто стоит ближе."""
    near = _sighting(bbox=(320.0, 360.0, 160.0, 500.0), base=(1.5, 0.6, 0.5))
    caller = _sighting(bbox=(960.0, 360.0, 90.0, 330.0), base=(3.5, -1.2, 0.5))
    face = _sighting(class_name="face", bbox=(970.0, 210.0, 30.0, 40.0), base=(3.6, -1.2, 1.6))
    assert ap.pick_target([near, caller, face], place=0.5) is caller
    assert ap.pick_target([near, caller, face], place=None) is near
    assert ap.pick_target([near], place=0.5) is near, "ушёл из кадра - ближайший, как раньше"


@pytest.mark.unit
def test_named_target_needs_recognized_face():
    stranger = _sighting(base=(1.5, 0.0, 0.5))
    masha = _sighting(class_name="face", candidate_id="abcd1234ffff", base=(3.0, 0.5, 1.5))
    other = _sighting(class_name="face", candidate_id="99999999aaaa", base=(2.0, 0.0, 1.5))
    assert ap.pick_target([stranger, masha, other], ids=["abcd1234"]) is masha
    assert ap.pick_target([stranger, other], ids=["abcd1234"]) is None


# ---------------------------------------------------------------- core.approach: где


@pytest.mark.unit
def test_bbox_bearing_from_camera_intrinsics():
    camera_in_base = RigidTransform(translation=(0.2, 0.0, 0.4), rotation=_OPTICAL)
    sighting = _sighting(bbox=(_pixel_for(-10.0), 360.0, 2 * 600.0 * math.tan(math.radians(4.0)), 400.0))
    bearing = ap.bbox_bearing(sighting, _CAMERA, camera_in_base)
    assert bearing.origin == pytest.approx((0.2, 0.0))
    assert math.degrees(bearing.angle) == pytest.approx(-10.0, abs=1e-6)
    tan10, tan4 = math.tan(math.radians(10.0)), math.tan(math.radians(4.0))
    edges = math.atan(tan10 + tan4) - math.atan(tan10 - tan4)
    assert bearing.half_width == pytest.approx(edges / 2.0, abs=1e-9)


@pytest.mark.unit
def test_bbox_bearing_scales_camera_to_the_frame_size():
    camera_in_base = RigidTransform(translation=(0.0, 0.0, 0.0), rotation=_OPTICAL)
    half = _sighting(bbox=(_pixel_for(15.0) / 2.0, 180.0, 40.0, 200.0), image=(640, 360))
    assert math.degrees(ap.bbox_bearing(half, _CAMERA, camera_in_base).angle) == pytest.approx(15.0, abs=1e-6)


def _scan(person_deg, person_m, wall_m=6.0, extra=()):
    """Скан на 360° по градусу: стена ``wall_m``, человек - три луча вокруг ``person_deg`` на ``person_m``."""
    ranges = [wall_m] * 360
    for offset in (-1, 0, 1):
        ranges[(180 + person_deg + offset) % 360] = person_m + 0.05 * abs(offset)
    for index, value in extra:
        ranges[index] = value
    return ap.Scan("laser", -math.pi, math.radians(1.0), 0.1, 12.0, ranges)


@pytest.mark.unit
def test_lidar_range_is_the_nearest_group_in_the_box_sector():
    laser = RigidTransform(translation=(0.0, 0.0, 0.0), rotation=_IDENTITY)
    bearing = ap.Bearing((0.0, 0.0), math.radians(-10.0), math.radians(4.0))
    assert ap.lidar_range(_scan(-10, 2.5), laser, bearing) == pytest.approx(2.5, abs=0.06)


@pytest.mark.unit
def test_single_close_beam_is_noise_not_the_person():
    laser = RigidTransform(translation=(0.0, 0.0, 0.0), rotation=_IDENTITY)
    bearing = ap.Bearing((0.0, 0.0), math.radians(-10.0), math.radians(4.0))
    noisy = _scan(-10, 2.5, extra=[(180 - 12, 0.4)])
    assert ap.lidar_range(noisy, laser, bearing) == pytest.approx(2.5, abs=0.06)


@pytest.mark.unit
def test_lidar_range_from_camera_origin_with_offset_laser():
    """Лидар в 0.3 м за камерой: дальность считается от центра камеры, не от лидара."""
    laser = RigidTransform(translation=(-0.1, 0.0, 0.2), rotation=_IDENTITY)
    bearing = ap.Bearing((0.2, 0.0), 0.0, math.radians(5.0))
    assert ap.lidar_range(_scan(0, 2.8), laser, bearing) == pytest.approx(2.5, abs=0.06)


@pytest.mark.unit
def test_no_beams_in_the_sector_is_unknown_range():
    laser = RigidTransform(translation=(0.0, 0.0, 0.0), rotation=_IDENTITY)
    bearing = ap.Bearing((0.0, 0.0), 0.0, math.radians(3.0))
    empty = ap.Scan("laser", -math.pi, math.radians(1.0), 0.1, 12.0, [float("inf")] * 360)
    assert ap.lidar_range(empty, laser, bearing) is None


@pytest.mark.unit
def test_face_takes_the_body_box_of_its_frame_for_lidar():
    face = _sighting(class_name="face", bbox=(400.0, 200.0, 50.0, 60.0), stamp=100.0)
    body = _sighting(class_name="person", bbox=(410.0, 380.0, 180.0, 480.0), stamp=100.1)
    other = _sighting(class_name="person", bbox=(900.0, 380.0, 180.0, 480.0), stamp=100.0)
    old = _sighting(class_name="person", bbox=(405.0, 380.0, 150.0, 480.0), stamp=99.0)
    assert ap.body_box(face, [face, other, old, body]) is body
    widened = ap.body_box(face, [face, other])
    assert widened.bbox == (400.0, 200.0, 50.0 * ap.FACE_TO_BODY_WIDTH, 60.0) and widened.class_name == "face"
    assert ap.body_box(body, [face, body]) is body


# ---------------------------------------------------------------- core.approach: куда


@pytest.mark.unit
def test_goal_stops_short_of_the_person_facing_them():
    plan = ap.plan_approach((1.0, 1.0), 0.0, (4.0, 5.0), stop_m=1.2, slack_m=0.0)
    assert plan.distance_m == pytest.approx(5.0)
    assert plan.travel_m == pytest.approx(3.8)
    assert plan.goal == pytest.approx((1.0 + 3.0 * 3.8 / 5.0, 1.0 + 4.0 * 3.8 / 5.0))
    assert plan.heading == pytest.approx(math.atan2(4.0, 3.0))
    assert not plan.turn_only


@pytest.mark.unit
def test_goal_is_closer_by_the_nav2_tolerance():
    """Стенд 16.12: Nav2 закрыл цель на входе в круг допуска - до человека 1.43 м вместо 1.2. Цель ближе на допуск."""
    assert ap.ARRIVE_SLACK_M == ao.NAV_XY_TOLERANCE_M
    plan = ap.plan_approach((0.0, 0.0), 0.0, (4.0, 0.0), stop_m=1.2)
    assert plan.goal == pytest.approx((4.0 - 1.2 + ap.ARRIVE_SLACK_M, 0.0)) and plan.travel_m == pytest.approx(2.8)


@pytest.mark.unit
def test_goal_never_closer_than_the_minimal_gap():
    plan = ap.plan_approach((0.0, 0.0), 0.0, (3.0, 0.0), stop_m=0.9)
    assert plan.goal == pytest.approx((3.0 - ap.MIN_GOAL_GAP_M, 0.0))
    assert ap.MIN_GOAL_GAP_M > 0.31, "передний край корпуса - 0.31 м от центра базы"


@pytest.mark.unit
@pytest.mark.parametrize("person", [(1.35, 0.0), (0.5, 0.5)])
def test_close_person_means_turn_only(person):
    plan = ap.plan_approach((0.0, 0.0), 1.0, person, stop_m=1.2)
    assert plan.turn_only and plan.goal == (0.0, 0.0) and plan.travel_m == 0.0
    assert plan.heading == pytest.approx(math.atan2(person[1], person[0]))


@pytest.mark.unit
@pytest.mark.parametrize("given, used", [(None, 1.2), ("x", 1.2), (0.1, 0.9), (2.0, 2.0), (9.0, 3.0)])
def test_stop_distance_is_clamped(given, used):
    assert ap.clamp_stop_distance(given) == used


# ---------------------------------------------------------------- тул


@pytest.fixture
def approach(monkeypatch):
    for name in (
        "rclpy", "rclpy.action", "geometry_msgs", "geometry_msgs.msg", "nav2_msgs", "nav2_msgs.action",
        "action_msgs", "action_msgs.srv", "action_msgs.msg", "std_msgs", "std_msgs.msg",
    ):
        monkeypatch.setitem(sys.modules, name, MagicMock())
    tools_pkg = types.ModuleType("rob_box_mcp_tools.tools")
    tools_pkg.__path__ = [str(_PKG / "tools")]
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.tools", tools_pkg)
    modules = {}
    for short in ("navigation", "people", "approach"):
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
    """Фейк Nav2: принимает цель, запоминает её и отвечает успехом."""

    def __init__(self):
        self.goals = []
        self._handle = types.SimpleNamespace(
            accepted=True,
            get_result_async=lambda: _Future(types.SimpleNamespace(status=ao.GOAL_STATUS_SUCCEEDED)),
            cancel_goal_async=lambda: None,
        )

    def wait_for_server(self, timeout_sec=0.0):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        self.goals.append(goal)
        return _Future(self._handle)


class _Sensors:
    """Фейк датчиков: что «видно» и что спрашивали."""

    def __init__(self, sightings=(), heard=True, camera=None, scan=None, frames=None):
        self.sightings, self.heard = list(sightings), heard
        self._camera, self._scan, self._frames = camera, scan, dict(frames or {})
        self.asked = []

    def observations(self, seconds):
        self.asked.append("observations")
        return list(self.sightings), self.heard

    def camera(self, seconds):
        self.asked.append("camera")
        return self._camera

    def scan(self, seconds):
        self.asked.append("scan")
        return self._scan

    def transforms(self, target, sources):
        self.asked.append(("tf", target, tuple(sources)))
        return {s: self._frames[s] for s in sources if s in self._frames}


class _Locks:
    def __init__(self, answer=None):
        self.answer = answer

    def block(self):
        return self.answer


_PEOPLE = {"people": [
    {"id": "abcd1234", "name": "Маша"},
    {"id": "abcd9999", "name": "Маша"},
    {"id": "77777777", "name": "Шифу"},
    {"id": "98518eae", "name": None, "epithet": "Седой усач"},
    {"id": "00000000", "name": None},
], "total": 5}


def _people_call(ok=True, data=None, reason=""):
    calls = []

    def call(op, flt, person_id, name):
        calls.append((op, flt))
        return ok, reason, (_PEOPLE if data is None else data)

    call.calls = calls
    return call


def _tool(module, sensors, pose=None, people=None, locks=None):
    tool = module.ApproachPersonTool.__new__(module.ApproachPersonTool)
    tool.node = MagicMock()
    tool.nav_client = _NavClient()
    tool.controller_halt = lambda reason, rounds=2: ao.CANCEL_NO_ACTIVE_GOAL
    tool.twist_locks = locks or _Locks()
    tool.goal_watch = None
    tool.localization_watch = None
    tool._pose_source = lambda: pose or mp.MapPose(mp.POSE_STATUS_OK, "map", x=1.0, y=2.0, theta=0.0)
    tool._people = people or _people_call()
    tool._sensors = sensors
    return tool


def _goal(tool):
    assert len(tool.nav_client.goals) == 1
    goal = tool.nav_client.goals[0]
    pose = goal.pose.pose
    yaw = 2.0 * math.atan2(pose.orientation.z, pose.orientation.w)
    return goal.pose.header.frame_id, pose.position.x, pose.position.y, yaw


@pytest.mark.unit
def test_drives_to_the_nearest_person_and_faces_them(approach):
    sensors = _Sensors([_sighting(base=(3.2, 0.0, 0.5)), _sighting(base=(5.0, 1.0, 0.5))])
    tool = _tool(approach.approach, sensors)
    res = tool.execute()
    assert res.success is True
    frame, x, y, yaw = _goal(tool)
    assert frame == "map" and (x, y) == pytest.approx((1.0 + 3.2 - _AIM, 2.0)) and yaw == pytest.approx(0.0)
    assert res.data[kn.NAV_TARGET_FIELD] == "человек"
    assert res.data["position_source"] == ap.SOURCE_BASE
    assert res.data["distance_before_m"] == pytest.approx(3.2) and res.data["travel_m"] == pytest.approx(2.0)
    assert res.data[kn.NAV_ARRIVAL_FIELD] in (kn.NAV_ARRIVED, kn.NAV_ALREADY_THERE)
    assert res.message == "Подъехал к человеку"


@pytest.mark.unit
def test_base_point_turns_with_robot_heading(approach):
    pose = mp.MapPose(mp.POSE_STATUS_OK, "map", x=0.0, y=0.0, theta=math.pi / 2)
    tool = _tool(approach.approach, _Sensors([_sighting(base=(2.2, 0.0, 0.5))]), pose=pose)
    assert tool.execute().success is True
    _frame, x, y, yaw = _goal(tool)
    assert (x, y) == pytest.approx((0.0, 2.2 - _AIM)) and yaw == pytest.approx(math.pi / 2)


@pytest.mark.unit
def test_map_point_is_preferred(approach):
    sighting = _sighting(base=(9.0, 9.0, 0.0), map=(1.0, 6.0, 0.5))
    tool = _tool(approach.approach, _Sensors([sighting]))
    res = tool.execute(distance=2.0)
    _frame, x, y, yaw = _goal(tool)
    assert (x, y) == pytest.approx((1.0, 6.0 - 2.0 + ap.ARRIVE_SLACK_M)) and yaw == pytest.approx(math.pi / 2)
    assert res.data["position_source"] == ap.SOURCE_MAP and res.data["stop_distance_m"] == 2.0


@pytest.mark.unit
def test_named_person_in_another_case(approach):
    stranger = _sighting(base=(1.6, 0.0, 0.5))
    masha = _sighting(class_name="face", candidate_id="abcd9999eeee", base=(0.0, 3.2, 1.5))
    people = _people_call()
    tool = _tool(approach.approach, _Sensors([stranger, masha]), people=people)
    res = tool.execute(name="Маше")
    assert res.success is True
    _frame, x, y, yaw = _goal(tool)
    assert (x, y) == pytest.approx((1.0, 2.0 + 3.2 - _AIM)) and yaw == pytest.approx(math.pi / 2)
    assert res.data["name"] == "Маша" and res.data["person_id"] == "abcd9999"
    assert res.message == "Подъехал: Маша передо мной"
    assert people.calls == [(0, "all")]


@pytest.mark.unit
@pytest.mark.parametrize("said, names, who", [
    ("Степаныч", ["Маша", "Степан Степанович"], "Степан Степанович"), ("Степанычу", ["Степан Степанович"], "Степан Степанович"),
    ("Саня", ["Александр", "Маша"], "Александр"), ("Пётр Сергеевич", ["Петя", "Сергей"], "Петя"), ("Мария", ["Маша"], "Маша"),
    ("Сергей Петрович", ["Сергей Иванович"], None),
    ("Саша", ["Александр", "Александра"], None), ("Саша", ["Саша", "Александр"], "Саша"), ("Вася", ["Маша"], None),
    ("Марио", ["Мария"], None), ("дядя Марио", ["Мария", "Марио"], "Марио"), ("Седой усач", ["Седой усач", "Мария"], "Седой усач"),
])
def test_a_person_is_called_as_people_do(approach, said, names, who):
    """«Подъедь к Степанычу»: имя искали как точку карты, и «Степана Степановича» робот не знал. Подошли двое - не выбирает."""
    rows = [{"id": f"{number:08x}", "name": name} for number, name in enumerate(names, 1)]
    face = _sighting(class_name="face", candidate_id=f"{names.index(who) + 1 if who else 99:08x}0000", base=(2.2, 0.0, 1.6))
    tool = _tool(approach.approach, _Sensors([face]), people=lambda *_: (True, "", {"people": rows, "total": len(rows)}))
    res = tool.execute(name=said)
    if who:
        assert res.success is True and res.data["name"] == who
    else:
        assert res.data["reason"] == approach.approach.APPROACH_UNKNOWN_NAME and tool.nav_client.goals == []


@pytest.mark.unit
def test_unnamed_face_by_its_epithet_in_another_case(approach):
    """Стенд 16.12: у лиц галереи имён нет, только клички - «подъедь к Седому усачу». #3781: подъехал - он перед
    роботом и всё слышит: имени в данных нет, кличка - под ``about_only``, для рассказа о нём другим."""
    boss = _sighting(class_name="face", candidate_id="98518eaeffff", base=(2.2, 0.0, 1.6))
    tool = _tool(approach.approach, _Sensors([_sighting(base=(1.5, 0.5, 0.5)), boss]))
    res = tool.execute(name="Седому усачу")
    assert res.success is True and res.data["person_id"] == "98518eae"
    assert res.data["name"] is None and res.data["about_only"] == {"nickname": "Седой усач"}
    assert res.message == "Подъехал к человеку"
    _frame, x, y, _yaw = _goal(tool)
    assert (x, y) == pytest.approx((1.0 + 2.2 - _AIM, 2.0))


@pytest.mark.unit
def test_nickname_names_the_one_who_is_not_here(approach):
    """#3781: «Седой усач сейчас не в кадре» - рассказ об отсутствующем: здесь кличка и есть имя."""
    tool = _tool(approach.approach, _Sensors([_sighting(base=(2.0, 0.0, 0.5))]))
    res = tool.execute(name="Седому усачу")
    assert res.success is False and res.data["reason"] == approach.approach.APPROACH_NOT_IN_VIEW
    assert res.data["name"] == "Седой усач" and res.data["about_only"] == {"nickname": "Седой усач"}
    assert tool.nav_client.goals == []


@pytest.mark.unit
def test_name_is_found_beyond_the_first_page_of_people(approach):
    """Список лиц - страницами по 30 (``all@30``…): давно не встречавшийся знакомый - не в первой странице."""
    strangers = [{"id": f"{index:08x}", "name": None} for index in range(30)]
    old_friend = {"id": "feedbeef", "name": "Шифу"}
    pages = {"all": strangers, "all@30": [old_friend]}
    asked = []

    def call(op, flt, person_id, name):
        asked.append(flt)
        return True, "", {"people": pages.get(flt, []), "total": 31}

    shifu = _sighting(class_name="face", candidate_id="feedbeef0000", base=(2.2, 0.0, 1.6))
    tool = _tool(approach.approach, _Sensors([shifu]), people=call)
    res = tool.execute(name="Шифу")
    assert res.success is True and res.data["name"] == "Шифу" and asked == ["all", "all@30"]


@pytest.mark.unit
def test_people_pages_stop_at_total_and_survive_a_later_failure(approach):
    calls = []

    def call(op, flt, person_id, name):
        calls.append(flt)
        if flt == "all":
            return True, "", {"people": [{"id": "abcd1234", "name": "Маша"}], "total": 1}
        return False, "owner_unavailable", None

    ok, reason, rows = approach.approach.all_people(call)
    assert ok and rows == [{"id": "abcd1234", "name": "Маша"}] and calls == ["all"], "одна страница - один запрос"

    def flaky(op, flt, person_id, name):
        if flt == "all":
            return True, "", {"people": [{"id": f"{i:08x}"} for i in range(30)], "total": 90}
        return False, "owner_unavailable", None

    ok, reason, rows = approach.approach.all_people(flaky)
    assert ok and len(rows) == 30, "вторая страница не пришла - ищем в первой"
    ok, reason, rows = approach.approach.all_people(lambda *args: (False, "owner_unavailable", None))
    assert not ok and reason == "owner_unavailable" and rows == []


@pytest.mark.unit
def test_unknown_name_is_refused_before_looking(approach):
    sensors = _Sensors([_sighting(base=(2.0, 0.0, 0.5))])
    tool = _tool(approach.approach, sensors)
    res = tool.execute(name="Вася")
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == approach.approach.APPROACH_UNKNOWN_NAME
    assert res.data[kn.NAV_TARGET_FIELD] == "Вася" and res.message == "Не знаю человека по имени Вася"
    assert tool.nav_client.goals == [] and sensors.asked == []


@pytest.mark.unit
def test_silent_people_service_is_refused(approach):
    tool = _tool(approach.approach, _Sensors(), people=_people_call(ok=False, reason="owner_unavailable"))
    res = tool.execute(name="Маша")
    assert res.success is False and res.data["reason"] == approach.approach.APPROACH_PEOPLE_UNAVAILABLE
    assert res.data["owner_reason"] == "owner_unavailable" and tool.nav_client.goals == []


@pytest.mark.unit
def test_named_person_not_in_view(approach):
    tool = _tool(approach.approach, _Sensors([_sighting(base=(2.0, 0.0, 0.5))]))
    res = tool.execute(name="Шифу")
    assert res.success is False and res.data["reason"] == approach.approach.APPROACH_NOT_IN_VIEW
    assert res.data["seen"] == ["person"] and tool.nav_client.goals == []


class _Journal:
    """Фейк журнала встреч (#6146) на активной карте."""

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


def _with_journal(tool, journal, waypoints=()):
    tool._journal_factory = lambda: journal
    tool._journal = None
    tool._waypoints = _Waypoints(waypoints)
    return tool


@pytest.mark.unit
def test_named_person_not_in_view_tells_when_and_where_last_seen(approach, monkeypatch):
    """Стенд 17.12 23:13Z: «доложи Петру Сергеевичу» из санузла - «не в кадре», и только. Теперь - и где видел."""
    now = 1_765_989_200.0
    monkeypatch.setattr(approach.approach.time, "time", lambda: now)
    visit = {
        "person_id": "77777777ffff", "t_start": now - 330, "t_end": now - 300, "samples": 8,
        "robot_x": 0.4, "robot_y": 0.0, "robot_yaw": 0.0, "person_x": 3.4, "person_y": 1.3, "person_source": "depth",
    }
    journal = _Journal([visit])
    tool = _with_journal(
        _tool(approach.approach, _Sensors([_sighting(base=(2.0, 0.0, 0.5))])),
        journal,
        [{"name": "холл", "x": 3.0, "y": 1.0, "theta": 0.0}],
    )
    res = tool.execute(name="Шифу")
    assert res.success is False and res.data["reason"] == approach.approach.APPROACH_NOT_IN_VIEW
    assert res.data[kn.FIND_SEEN_WORDS_FIELD] == "5 минут назад" and res.data[kn.FIND_SEEN_PLACE_FIELD] == "холл"
    assert res.data["last_seen_ago_s"] == 300.0 and res.data["last_seen_point"] == [3.4, 1.3]
    assert res.message == "Не вижу перед собой: Шифу. Последний раз видел 5 минут назад у точки «холл»"
    assert journal.asked == [("map-1", ("77777777",))] and tool.nav_client.goals == []


@pytest.mark.unit
def test_broken_or_empty_journal_keeps_the_plain_refusal(approach):
    for journal in (_Journal(fail=True), _Journal(), _Journal(map_id=None)):
        tool = _with_journal(_tool(approach.approach, _Sensors([_sighting(base=(2.0, 0.0, 0.5))])), journal)
        res = tool.execute(name="Шифу")
        assert res.data["reason"] == approach.approach.APPROACH_NOT_IN_VIEW
        assert kn.FIND_SEEN_WORDS_FIELD not in res.data and res.message == "Не вижу перед собой: Шифу"


@pytest.mark.unit
def test_nobody_in_view_does_not_read_the_journal(approach):
    opened = []
    tool = _tool(approach.approach, _Sensors([_sighting(class_name="chair")]))
    tool._journal_factory = lambda: opened.append(1) or _Journal()
    tool._journal = None
    res = tool.execute()
    assert res.data[kn.NAV_OUTCOME_FIELD] == "no_person_in_view" and opened == []


@pytest.mark.unit
@pytest.mark.parametrize("heard, kind", [(True, "no_person_in_view"), (False, "vision_silent")])
def test_nobody_in_view(approach, heard, kind):
    tool = _tool(approach.approach, _Sensors([_sighting(class_name="chair")] if heard else [], heard=heard))
    res = tool.execute()
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == kind
    assert tool.nav_client.goals == []


class _Behind(_Sensors):
    """Человек виден, только когда робот повернулся."""

    def __init__(self, person, turned):
        super().__init__()
        self._person, self._turned = person, turned

    def observations(self, seconds):
        self.sightings = [self._person] if self._turned else []
        return super().observations(seconds)


def _voice(approach, turned, success=True):
    def turn():
        turned.append(True)
        data = {"turned_to_voice_deg": 160, kn.NAV_OUTCOME_FIELD: "succeeded" if success else "canceled"}
        return approach.approach.MCPToolResult(success=success, error=None if success else "сняли", data=data)

    return turn


@pytest.mark.unit
def test_called_from_behind_the_robot_turns_to_the_voice_and_comes(approach):
    """#7608: «подойди ко мне» сзади - поворот на голос, и смотрит снова."""
    turned = []
    tool = _tool(approach.approach, _Behind(_sighting(base=(2.2, 0.0, 0.5)), turned))
    tool._to_voice = _voice(approach, turned)
    res = tool.execute()
    assert res.success is True and turned == [True] and len(tool.nav_client.goals) == 1


@pytest.mark.unit
def test_turned_to_the_voice_and_still_nobody(approach):
    turned = []
    tool = _tool(approach.approach, _Sensors([_sighting(class_name="chair")]))
    tool._to_voice = _voice(approach, turned)
    res = tool.execute()
    assert turned == [True] and res.data[kn.NAV_OUTCOME_FIELD] == "no_person_in_view" and tool.nav_client.goals == []


@pytest.mark.unit
def test_stopped_while_turning_to_the_voice_does_not_go(approach):
    """«Стой» посреди поворота - дальше робот не едет, хоть человек уже и виден."""
    turned = []
    tool = _tool(approach.approach, _Behind(_sighting(base=(2.2, 0.0, 0.5)), turned))
    tool._to_voice = _voice(approach, turned, success=False)
    res = tool.execute()
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == "canceled" and tool.nav_client.goals == []
    assert res.data[kn.NAV_TARGET_FIELD] == "человек"


@pytest.mark.unit
def test_who_is_seen_or_named_needs_no_voice(approach):
    turned = []
    for name, sightings in (("", [_sighting(base=(2.0, 0.0, 0.5))]), ("Шифу", [_sighting(base=(2.0, 0.0, 0.5))])):
        tool = _tool(approach.approach, _Sensors(sightings))
        tool._to_voice = _voice(approach, turned)
        tool.execute(name=name)
    assert turned == []


@pytest.mark.unit
def test_held_wheel_refuses_before_looking(approach):
    sensors = _Sensors([_sighting(base=(2.0, 0.0, 0.5))])
    tool = _tool(approach.approach, sensors, locks=_Locks(ao.NAV_LOCK_HELD))
    res = tool.execute()
    assert res.success is False and res.data[kn.NAV_OUTCOME_FIELD] == ao.NAV_LOCK_HELD
    assert res.data[kn.NAV_TARGET_FIELD] == "человек"
    assert sensors.asked == [] and tool.nav_client.goals == []


@pytest.mark.unit
def test_unknown_pose_is_refused(approach):
    pose = mp.MapPose(mp.POSE_STATUS_NO_TRANSFORM, "map")
    tool = _tool(approach.approach, _Sensors([_sighting(base=(2.0, 0.0, 0.5))]), pose=pose)
    res = tool.execute()
    assert res.success is False and res.data["pose_status"] == mp.POSE_STATUS_NO_TRANSFORM
    assert tool.nav_client.goals == []


def _lidar_sensors(sightings, scan):
    return _Sensors(
        sightings,
        camera=_CAMERA,
        scan=scan,
        frames={
            "oak_rgb_camera_optical_frame": RigidTransform(translation=(0.0, 0.0, 0.4), rotation=_OPTICAL),
            "laser": RigidTransform(translation=(0.0, 0.0, 0.2), rotation=_IDENTITY),
        },
    )


@pytest.mark.unit
def test_without_depth_direction_from_box_and_range_from_lidar(approach):
    """HIL без глубины: человек на 20° влево в 3.2 м - цель в 2 м по тому же направлению."""
    box = _sighting(bbox=(_pixel_for(20.0), 360.0, 80.0, 400.0))
    tool = _tool(approach.approach, _lidar_sensors([box], _scan(20, 3.2)))
    res = tool.execute()
    assert res.success is True and res.data["position_source"] == ap.SOURCE_LIDAR
    _frame, x, y, yaw = _goal(tool)
    angle = math.radians(20.0)
    assert res.data["distance_before_m"] == pytest.approx(3.2, abs=0.06)
    # Бокс в 400 px от строки 160 - верх на 1.07 м над камерой: остановка дальше 1.2 м, чтобы он остался в кадре (#6151).
    assert res.data["stop_distance_m"] == pytest.approx(res.data["stop_for_view_m"]) and res.data["stop_distance_m"] > 1.2
    reach = res.data["distance_before_m"] - (res.data["stop_distance_m"] - ap.ARRIVE_SLACK_M)
    assert (x, y) == pytest.approx((1.0 + reach * math.cos(angle), 2.0 + reach * math.sin(angle)), abs=0.02)
    assert yaw == pytest.approx(angle, abs=0.02)


@pytest.mark.unit
def test_named_face_without_depth_measures_its_body(approach):
    """Стенд 16.12: «к Седому усачу» без глубины - по боксу лица лучей лидара не нашлось; дальность - по боксу тела."""
    u = _pixel_for(20.0)
    face = _sighting(class_name="face", candidate_id="98518eae0000", bbox=(u, 200.0, 30.0, 36.0))
    body = _sighting(class_name="person", bbox=(u, 380.0, 90.0, 400.0))
    tool = _tool(approach.approach, _lidar_sensors([face, body], _scan(20, 3.2)))
    res = tool.execute(name="Седой усач")
    assert res.success is True and res.data["position_source"] == ap.SOURCE_LIDAR
    assert res.data["distance_before_m"] == pytest.approx(3.2, abs=0.06) and res.data["class_name"] == "face"


@pytest.mark.unit
def test_without_depth_and_lidar_the_range_is_unknown(approach):
    sensors = _lidar_sensors([_sighting()], scan=None)
    tool = _tool(approach.approach, sensors)
    res = tool.execute()
    assert res.success is False and res.data["reason"] == approach.approach.APPROACH_NO_RANGE
    assert res.data["detail"] == "нет /scan" and tool.nav_client.goals == []


@pytest.mark.unit
def test_close_person_turn_only(approach):
    tool = _tool(approach.approach, _Sensors([_sighting(base=(0.9, 0.9, 0.5))]))
    res = tool.execute()
    _frame, x, y, yaw = _goal(tool)
    assert (x, y) == pytest.approx((1.0, 2.0)) and yaw == pytest.approx(math.pi / 4)
    assert res.data["turn_only"] is True and res.message == "Повернулся к человеку"


@pytest.mark.unit
def test_observation_message_is_parsed(approach):
    point = types.SimpleNamespace
    message = types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=12, nanosec=500_000_000), frame_id="cam"),
        class_name="face", source="oak_d", confidence=0.8, candidate_id="abc",
        bbox_cx_px=10.0, bbox_cy_px=20.0, bbox_w_px=30.0, bbox_h_px=40.0, image_width=1280, image_height=720,
        position_base_link=point(x=1.0, y=2.0, z=3.0), base_link_status="ok",
        position_map=point(x=float("nan"), y=float("nan"), z=float("nan")), map_status="no_transform",
    )
    sighting = approach.approach.sighting_from_message(message)
    assert sighting.stamp == pytest.approx(12.5) and sighting.base == (1.0, 2.0, 3.0) and sighting.map is None
    assert sighting.bbox == (10.0, 20.0, 30.0, 40.0) and sighting.image == (1280, 720)


@pytest.mark.unit
def test_camera_info_is_parsed_and_zero_matrix_refused(approach):
    info = types.SimpleNamespace(k=[600.0, 0, 640.0, 0, 610.0, 360.0, 0, 0, 1], width=1280, height=720)
    assert approach.approach.intrinsics_from_camera_info(info) == ap.Intrinsics(600.0, 610.0, 640.0, 360.0, 1280, 720)
    assert approach.approach.intrinsics_from_camera_info(types.SimpleNamespace(k=[0.0] * 9, width=1, height=1)) is None


@pytest.mark.unit
def test_twist_locks_are_one_per_node(approach):
    """#6035: пара подписок на замки 20 Гц - одна на узел, а не на каждый тул поездки."""
    node, other = MagicMock(), MagicMock()
    locks = approach.navigation.twist_mux_locks(node)
    assert approach.navigation.twist_mux_locks(node) is locks
    assert approach.navigation.twist_mux_locks(other) is not locks
    assert node.create_subscription.call_count == 2


@pytest.mark.unit
def test_constructor_wires_the_same_guards_as_coordinates(approach):
    """Проводка в ``__init__``: замки руля - общие для узла (``twist_mux_locks``), сторож целей, гашение, датчики."""
    node = MagicMock()
    tool = approach.approach.ApproachPersonTool(node)
    assert tool.twist_locks is approach.navigation.twist_mux_locks(node)
    assert tool.goal_watch is approach.navigation.nav_goal_watch(node)
    assert isinstance(tool.controller_halt, approach.navigation.ControllerHalt)
    assert tool.localization_watch is not None
    assert isinstance(tool._sensors, approach.approach.RosSensors)


@pytest.mark.unit
def test_tool_contract(approach):
    tool = _tool(approach.approach, _Sensors())
    assert tool.name == "approach_person" and tool.slice == "personality"
    assert tool.llm_visible is True, "ядро 0.7.102 знает тул: класс, срез по глаголу, фразы исхода"
    assert tool.event_source == "action:/navigate_to_pose"
    params = {p.name: p for p in tool.parameters}
    assert set(params) == {"name", "distance"} and not any(p.required for p in params.values())
    distance = params["distance"]
    assert (distance.default, distance.minimum, distance.maximum) == (
        ap.STOP_DISTANCE_M, ap.STOP_DISTANCE_MIN_M, ap.STOP_DISTANCE_MAX_M
    )


@pytest.mark.unit
def test_outcome_kinds_and_fields_are_the_cores(approach):
    """Виды отказа и поля данных - контракт с ядром диалога: фразы исхода строит ядро (``kn.APPROACH_TOOL_PHRASES``)."""
    tool_module = approach.approach
    assert set(tool_module.APPROACH_FAILURES) == set(kn.APPROACH_FAILURE_OUTCOMES)
    assert kn.TOOL_CLASSES["approach_person"] == "action.motion" and "approach_person" in kn.MOTION_TOOLS
    res = _tool(tool_module, _Sensors(sightings=[_sighting(base=(3.0, 0.0, 0.5))])).execute()
    assert res.success, res.error
    assert res.data[kn.APPROACH_NAME_FIELD] is None and res.data[kn.APPROACH_TURN_ONLY_FIELD] is False


# ---------------------------------------------------------------- #6053: цель подъезда должна быть достижима
#
# Стенд 16.12.2026, аудитория 101: люди сидят за столами, цель на прямой за 1.2 м до человека легла в препятствие
# костмапа. Nav2 50 с крутил восстановления и оставил робота спиной к людям. Теперь тул спрашивает планировщик и берёт
# запасную цель (вокруг человека, дальше от него), а не достал ни одну - только поворачивается к человеку.


def _bearing_to(plan, person):
    return math.atan2(person[1] - plan.goal[1], person[0] - plan.goal[0])


@pytest.mark.unit
def test_options_start_with_the_direct_line_and_end_with_a_turn():
    robot, person = (0.0, 0.0), (3.0, 0.0)
    options = ap.approach_options(robot, 0.0, person)
    assert options[0] == ap.plan_approach(robot, 0.0, person) and options[0].option == ap.OPTION_DIRECT
    assert options[-1].turn_only and options[-1].goal == robot and options[-1].option == ap.OPTION_TURN
    around = [p for p in options if p.option == ap.OPTION_AROUND]
    farther = [p for p in options if p.option == ap.OPTION_FARTHER]
    assert len(around) == len(ap.AROUND_DEG) and len(farther) == len(ap.AROUND_DEG) + 1
    assert options.index(around[-1]) < options.index(farther[0]), "сначала вокруг человека, потом дальше от него"
    for plan in around:
        assert math.dist(plan.goal, person) == pytest.approx(_AIM)
    for plan in farther:
        assert math.dist(plan.goal, person) == pytest.approx(ap.STOP_DISTANCE_M + ap.FARTHER_M[0] - ap.ARRIVE_SLACK_M)
    offsets = sorted(round(math.degrees(ap.wrap(math.atan2(p.goal[1], p.goal[0] - 3.0) - math.pi))) for p in around)
    assert offsets == sorted(round(d) for d in ap.AROUND_DEG)
    for plan in options[:-1]:
        assert plan.heading == pytest.approx(_bearing_to(plan, person)), "каждая цель - курсом на человека"
        assert not plan.turn_only and plan.travel_m >= ap.TURN_ONLY_M


@pytest.mark.unit
def test_options_never_back_away_from_the_person():
    """Человек в 1.6 м: остановка в 1.8 м - это ехать от него, таких целей нет."""
    options = ap.approach_options((0.0, 0.0), 0.0, (1.6, 0.0))
    assert [p.option for p in options if p.option == ap.OPTION_FARTHER] == []
    assert options[0].option == ap.OPTION_DIRECT and options[-1].option == ap.OPTION_TURN


@pytest.mark.unit
def test_close_person_is_only_a_turn():
    assert [p.option for p in ap.approach_options((0.0, 0.0), 0.0, (1.3, 0.0))] == [ap.OPTION_TURN]


@pytest.mark.unit
def test_detour_and_path_length():
    assert ap.path_length([(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)]) == pytest.approx(7.0)
    assert ap.path_length([(1.0, 1.0)]) == 0.0
    assert ap.detour_ok((0.0, 0.0), (2.0, 0.0), 2.0 * ap.DETOUR_FACTOR + ap.DETOUR_SLACK_M)
    assert not ap.detour_ok((0.0, 0.0), (2.0, 0.0), 2.0 * ap.DETOUR_FACTOR + ap.DETOUR_SLACK_M + 0.01)


class _PathCheck:
    """Фейк планировщика: ответы по порядку вопросов; вопросы и сеансы запоминает."""

    def __init__(self, verdicts):
        self.verdicts = list(verdicts)
        self.asked = []
        self.sessions = 0

    @contextlib.contextmanager
    def session(self):
        self.sessions += 1

        def ask(goal, heading, frame_id):
            self.asked.append((goal, heading, frame_id))
            return self.verdicts.pop(0)

        yield ask


def _person_ahead(approach, verdicts):
    """Робот в (1, 2) курсом 0, человек в 3.2 м впереди - в (4.2, 2) карты."""
    tool = _tool(approach.approach, _Sensors([_sighting(base=(3.2, 0.0, 0.5))]))
    tool._path_check = _PathCheck([approach.approach.PathVerdict(*v) for v in verdicts])
    return tool, ap.approach_options((1.0, 2.0), 0.0, (4.2, 2.0))


@pytest.mark.unit
def test_blocked_direct_goal_takes_the_first_reachable_option(approach):
    tool, options = _person_ahead(approach, [(False,), (True, 2.6)])
    res = tool.execute()
    assert res.success is True
    _frame, x, y, yaw = _goal(tool)
    assert (x, y) == pytest.approx(options[1].goal) and yaw == pytest.approx(options[1].heading)
    assert res.data["goal_option"] == ap.OPTION_AROUND and res.data["goal_checks"] == 2 and res.data["path_m"] == 2.6
    assert [goal for goal, _heading, _frame in tool._path_check.asked] == [options[0].goal, options[1].goal]
    assert tool._path_check.sessions == 1 and tool._path_check.asked[0][2] == "map"
    assert res.message == "Подъехал к человеку"


@pytest.mark.unit
def test_no_reachable_goal_turns_to_the_person_in_place(approach):
    tool, options = _person_ahead(approach, [(False,)] * 20)
    res = tool.execute()
    assert res.success is True
    _frame, x, y, yaw = _goal(tool)
    assert (x, y) == pytest.approx((1.0, 2.0)) and yaw == pytest.approx(0.0)
    assert res.data["goal_option"] == approach.approach.GOAL_BLOCKED
    assert res.data["goal_checks"] == len(options) - 1, "поворот на месте планировщика не спрашивает"
    assert res.data[kn.APPROACH_TURN_ONLY_FIELD] is True and res.data["travel_m"] == 0.0
    assert res.message == "Ближе не проехать (путь занят). Повернулся к человеку"


@pytest.mark.unit
def test_detour_is_not_an_approach(approach):
    """Путь до прямой цели - 20 м вокруг комнаты: это объезд, берётся следующая цель."""
    tool, options = _person_ahead(approach, [(True, 20.0), (True, 2.4)])
    res = tool.execute()
    _frame, x, y, _yaw = _goal(tool)
    assert (x, y) == pytest.approx(options[1].goal) and res.data["goal_checks"] == 2


@pytest.mark.unit
def test_silent_planner_keeps_the_direct_goal(approach):
    """Спросить не у кого (сервер планировщика молчит) - прямая, как до #6053: пусть решает Nav2."""
    tool, options = _person_ahead(approach, [(None,)])
    res = tool.execute()
    _frame, x, y, _yaw = _goal(tool)
    assert (x, y) == pytest.approx(options[0].goal)
    assert res.data["goal_option"] == ap.OPTION_DIRECT and res.data["goal_check"] == "unavailable"
    assert len(tool._path_check.asked) == 1


@pytest.mark.unit
def test_planner_silent_midway_turns_to_the_person(approach):
    tool, _options = _person_ahead(approach, [(False,), (None,)])
    res = tool.execute()
    _frame, x, y, _yaw = _goal(tool)
    assert (x, y) == pytest.approx((1.0, 2.0)) and res.data["goal_option"] == approach.approach.GOAL_BLOCKED


@pytest.mark.unit
def test_close_person_turn_does_not_ask_the_planner(approach):
    tool = _tool(approach.approach, _Sensors([_sighting(base=(1.3, 0.0, 0.5))]))
    tool._path_check = _PathCheck([])
    res = tool.execute()
    assert res.success is True and res.data["goal_option"] == ap.OPTION_TURN and tool._path_check.sessions == 0


@pytest.mark.unit
def test_path_check_keeps_one_planner_client_for_all_sessions(approach, monkeypatch):
    """Стенд HIL 19.12.2026: временный клиент планировщика снимался из потока тула под ногами у исполнителя mcp_server
    («сущность снята на ходу», затем сервер оглох и упал). Клиент один на всю жизнь проверки и не снимается."""
    made = []

    class _Client:
        def __init__(self, node, kind, name):
            self.name, self.destroyed = name, False
            made.append(self)

        def destroy(self):
            self.destroyed = True

        def wait_for_server(self, timeout_sec=0.0):
            return False

    monkeypatch.setattr(approach.approach, "ActionClient", _Client)
    check = approach.approach.RosPathCheck(MagicMock())
    assert made == []  # до первого перебора клиента нет - тул без поиска ничего не слушает
    for _ in range(3):
        with check.session() as ask:
            assert ask((1.0, 2.0), 0.0, "map") == approach.approach.PathVerdict(None)
    assert len(made) == 1 and made[0].name == approach.approach.COMPUTE_PATH_ACTION
    assert not made[0].destroyed


@pytest.mark.unit
def test_path_check_gives_the_road_itself(approach, monkeypatch):
    """По самой дороге видно, где Nav2 остановит робота: до цели он немного не доезжает (#4369)."""
    road = ((0.0, 0.0), (3.0, 0.0), (3.0, 4.0))
    point = types.SimpleNamespace
    path = point(poses=[point(pose=point(position=point(x=x, y=y))) for x, y in road])
    answer = point(status=ao.GOAL_STATUS_SUCCEEDED, result=point(path=path))
    handle = point(accepted=True, get_result_async=lambda: _Future(answer))
    client = point(wait_for_server=lambda timeout_sec: True, send_goal_async=lambda goal: _Future(handle))
    monkeypatch.setattr(approach.approach, "ActionClient", lambda *_args: client)
    with approach.approach.RosPathCheck(MagicMock()).session() as ask:
        assert ask(road[-1], 0.0, "map") == approach.approach.PathVerdict(True, 7.0, road)


@pytest.mark.unit
def test_constructor_wires_the_path_check(approach):
    node = MagicMock()
    tool = approach.approach.ApproachPersonTool(node)
    assert isinstance(tool._path_check, approach.approach.RosPathCheck)



# ---------------------------------------------------------------- #6151: лицо в кадре по приезде

#: Камера робота (``rob_box.xacro``): на базе в (-0.108, 0, 0.457) м, поднята на 15°; кадр 1280×720, фокус 1006 px.
_ROBOT_CAMERA = ap.Intrinsics(fx=1006.0, fy=1006.0, cx=640.0, cy=360.0, width=1280, height=720)
_TILT = math.radians(15.0)


def _quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def _tilted_camera(x=-0.108, z=0.457, tilt=_TILT):
    """База ← оптический кадр камеры, поднятой на ``tilt`` (pitch в URDF - минус ``tilt``)."""
    pitch = (0.0, math.sin(-tilt / 2.0), 0.0, math.cos(-tilt / 2.0))
    return RigidTransform(translation=(x, 0.0, z), rotation=_quat_mul(pitch, _OPTICAL))


def _row_for(rise_m, reach_m, camera=_ROBOT_CAMERA, tilt=_TILT):
    """Строка кадра, в которой виден верх, поднятый на ``rise_m`` над камерой в ``reach_m`` по полу (столбец - центр)."""
    return camera.cy - camera.fy * math.tan(math.atan2(rise_m, reach_m) - tilt)


@pytest.mark.unit
def test_standing_face_keeps_the_robot_farther_than_1_2_m():
    """Запись шлема 18.12: Пётр Сергеевич стоит в 3.11 м, верх лица на 1.71 м от пола (1.14 м над камерой).

    Верх кадра по центру - 15° + 19.7° = 34.7° над горизонтом, с запасом 3° - 31.7°: верх лица остаётся в кадре, пока
    камера не ближе 1.14 / tan 31.7° = 1.85 м; центр базы - на 0.108 м ближе камеры.
    """
    camera_in_base = _tilted_camera()
    reach = 3.11 + 0.108
    face = _sighting(class_name="face", bbox=(640.0, _row_for(1.14, reach) + 25.0, 40.0, 50.0))
    need = ap.stop_for_view(face, _ROBOT_CAMERA, camera_in_base, (3.11, 0.0))
    top = _TILT + math.atan2(360.0, 1006.0) - ap.FRAME_TOP_MARGIN_RAD
    assert need == pytest.approx(1.14 / math.tan(top) - 0.108, abs=0.005)
    assert need == pytest.approx(1.74, abs=0.01)


@pytest.mark.unit
def test_seated_face_allows_the_usual_1_2_m():
    """Сидящий: верх лица на 1.25 м от пола (0.68 м над камерой) - в кадре и с 1 м, остановка 1.2 м не мешает."""
    reach = 2.5 + 0.108
    face = _sighting(class_name="face", bbox=(640.0, _row_for(0.68, reach) + 25.0, 40.0, 50.0))
    need = ap.stop_for_view(face, _ROBOT_CAMERA, _tilted_camera(), (2.5, 0.0))
    assert need == pytest.approx(0.99, abs=0.01) and need < ap.STOP_DISTANCE_M


@pytest.mark.unit
def test_box_top_below_the_camera_sets_no_limit():
    """Верх бокса ниже камеры (ребёнок, лежащий) - ближе он вверх из кадра не уйдёт."""
    reach = 2.0 + 0.108
    low = _sighting(class_name="person", bbox=(640.0, _row_for(-0.1, reach) + 100.0, 80.0, 200.0))
    assert ap.stop_for_view(low, _ROBOT_CAMERA, _tilted_camera(), (2.0, 0.0)) is None


@pytest.mark.unit
def test_map_to_base_inverts_base_to_map():
    robot, yaw = (1.0, 2.0), math.radians(30.0)
    point = ap.base_to_map((2.5, -0.4), robot, yaw)
    assert ap.map_to_base(point, robot, yaw) == pytest.approx((2.5, -0.4))


def _tilted_sensors(sightings, scan):
    return _Sensors(
        sightings,
        camera=_ROBOT_CAMERA,
        scan=scan,
        frames={
            "oak_rgb_camera_optical_frame": _tilted_camera(x=0.0),
            "laser": RigidTransform(translation=(0.0, 0.0, 0.2), rotation=_IDENTITY),
        },
    )


@pytest.mark.unit
def test_named_standing_person_is_approached_only_until_the_face_would_leave_the_frame(approach):
    """Лицо стоящего на 1.14 м над камерой в 3.2 м: цель - не 1.2 м, а там, где лицо ещё в кадре."""
    face = _sighting(class_name="face", candidate_id="98518eae0000", bbox=(640.0, _row_for(1.14, 3.2) + 25.0, 40.0, 50.0))
    tool = _tool(approach.approach, _tilted_sensors([face], _scan(0, 3.2)))
    res = tool.execute(name="Седой усач")
    assert res.success is True and res.data["position_source"] == ap.SOURCE_LIDAR
    stop = res.data["stop_distance_m"]
    # Лидар меряет кучку лучей (3.2-3.25 м); верх лица - на 1.14 м над камерой в 3.2 м, то есть под тем же углом дальше.
    rise = 1.14 * res.data["distance_before_m"] / 3.2
    top = _TILT + math.atan2(360.0, 1006.0) - ap.FRAME_TOP_MARGIN_RAD
    assert stop == pytest.approx(rise / math.tan(top), abs=0.01) and stop > 1.8
    assert res.data["stop_requested_m"] == ap.STOP_DISTANCE_M
    _frame, x, y, _yaw = _goal(tool)
    assert (x, y) == pytest.approx((1.0 + res.data["distance_before_m"] - (stop - ap.ARRIVE_SLACK_M), 2.0), abs=0.02)
    assert res.message.startswith("Подъехал")


@pytest.mark.unit
def test_person_already_at_the_view_limit_gets_only_a_turn(approach):
    """Стоящий уже в 1.6 м: ближе лицо уйдёт из кадра - только поворот, назад робот не сдаёт."""
    face = _sighting(class_name="face", candidate_id="98518eae0000", bbox=(640.0, _row_for(1.14, 1.6) + 25.0, 40.0, 50.0))
    tool = _tool(approach.approach, _tilted_sensors([face], _scan(0, 1.6)))
    res = tool.execute(name="Седой усач")
    assert res.success is True and res.data["turn_only"] is True
    assert res.data["stop_for_view_m"] > 1.6


@pytest.mark.unit
def test_without_camera_info_the_requested_stop_stays(approach):
    """Глубина есть, а ``camera_info``/TF камеры нет - остановка как просили, проверка помечена."""
    tool = _tool(approach.approach, _Sensors([_sighting(base=(3.2, 0.0, 0.5))]))
    res = tool.execute()
    assert res.success is True and res.data["stop_distance_m"] == ap.STOP_DISTANCE_M
    assert res.data["view_check"] == "unavailable" and "stop_requested_m" not in res.data
