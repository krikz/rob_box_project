"""#7023: где человек на скане лидара, когда глубины нет, - и всё по моменту кадра, а не прихода.

Стенд 23.12.2026: робот едет за человеком через дверь в комнату, где за столами сидят люди. Точки слежения:

* брались по последнему скану и последней позе, а кадр снят на 0.15-0.38 с раньше: на повороте - мимо человека;
* были ближайшим предметом в боксе: косяком, кромкой стола, дальней стеной. Из 697 боксов мимо людей - 373.

Контракт:
  1. ``core.box_range.person_point`` - точка его предмета: целиком в боксе и не выше людей; слился со стеной, у которой
     стоит, - по росту. Иначе точки нет.
  2. ``FollowFeed.scan_at`` и ``pose_at`` - скан и поза на момент кадра; на него ничего нет - последние.
"""

import collections
import math
import threading
import types

import pytest

from rob_box_mcp_tools import map_pose as mp
from rob_box_mcp_tools.core import approach as ap
from rob_box_mcp_tools.core import box_range
from rob_box_nav_common.tf_lookup import RigidTransform, TransformStale

from .test_issue_6036_follow_person import _tool, follow  # noqa: F401 - фикстура с модулями тулов

#: Камера робота: 0.25 м впереди центра базы, 0.54 м от пола, смотрит вперёд и на 15° вверх (OAK-D).
_TILT = math.radians(15.0)
_CAMERA_AT = (0.25, 0.0, 0.54)
_CAMERA = ap.Intrinsics(fx=790.0, fy=790.0, cx=640.0, cy=360.0, width=1280, height=720)
_LASER = RigidTransform((0.0, 0.0, 0.56), (0.0, 0.0, 0.0, 1.0))


def _product(a, b):
    """Произведение кватернионов (x, y, z, w)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


#: База ← оптический кадр камеры: REP-103 (z вперёд, x вправо, y вниз), и камера задрана вверх.
_CAMERA_TF = RigidTransform(
    _CAMERA_AT, _product((0.0, math.sin(-_TILT / 2.0), 0.0, math.cos(_TILT / 2.0)), (-0.5, 0.5, -0.5, 0.5))
)


def _pixel(x, y, z):
    """Пиксель точки базы."""
    dx, dy, dz = x - _CAMERA_AT[0], y - _CAMERA_AT[1], z - _CAMERA_AT[2]
    depth = dx * math.cos(_TILT) + dz * math.sin(_TILT)
    down = dx * math.sin(_TILT) - dz * math.cos(_TILT)
    return _CAMERA.cx - _CAMERA.fx * dy / depth, _CAMERA.cy + _CAMERA.fy * down / depth


def _box(x, y, height=1.75, width=0.5, stamp=100.0):
    """Кадр человека ростом ``height`` в точке базы ``(x, y)``: бокс детектора, обрезанный краями кадра."""
    u, top = _pixel(x, y, height)
    half = _CAMERA.fx * width / 2.0 / math.hypot(x - _CAMERA_AT[0], y)
    top, bottom = max(0.0, top), min(720.0, _pixel(x, y, 0.0)[1])
    return ap.Sighting(
        class_name="person", source="oak_d", stamp=stamp, frame_id="cam",
        bbox=(u, (top + bottom) / 2.0, 2.0 * half, bottom - top), image=(1280, 720), confidence=0.9,
    )


def _scan(*walls, lost=(), first_deg=0, stamp=100.0):
    """Скан на высоте лидара: 360 лучей через градус от ``first_deg``. ``walls`` - отрезки ``(x1, y1, x2, y2)``, до
    ближайшего и дальность; ``lost`` - углы лучей (град.), которые лидар потерял."""
    ranges = []
    for degree in range(first_deg, first_deg + 360):
        dx, dy = math.cos(math.radians(degree)), math.sin(math.radians(degree))
        hits = [math.inf]
        for x1, y1, x2, y2 in walls:
            ex, ey = x2 - x1, y2 - y1
            det = ex * dy - ey * dx
            if abs(det) < 1e-9:
                continue
            distance, along = (ex * y1 - ey * x1) / det, (dx * y1 - dy * x1) / det
            if distance > 0.0 and 0.0 <= along <= 1.0:
                hits.append(distance)
        ranges.append(math.inf if degree in lost else min(hits))
    return ap.Scan("laser", math.radians(first_deg), math.radians(1.0), 0.05, 12.0, ranges, stamp)


def _legs(x, y, apart=0.0):
    """Ноги человека поперёк луча; ``apart`` - одна впереди другой на шаг."""
    return (x, y - 0.17, x, y - 0.03), (x + apart, y + 0.03, x + apart, y + 0.17)


def _person(sighting, scan):
    return box_range.person_point(sighting, _CAMERA, _CAMERA_TF, scan, _LASER)


def _nearest(sighting, scan):
    """Как было: ближайшая группа лучей в боксе (подъезду - она и нужна)."""
    return ap.lidar_range(scan, _LASER, ap.bbox_bearing(sighting, _CAMERA, _CAMERA_TF))


# ---------------------------------------------------------------- core.box_range


@pytest.mark.unit
def test_he_is_behind_the_door_post_that_hides_a_part_of_his_box():
    post = (1.6, 0.12, 1.6, 0.9)
    scan = _scan(post, *_legs(4.0, 0.3), (7.0, -4.0, 7.0, 4.0))
    him = _box(4.0, 0.3)
    assert _nearest(him, scan) < 1.5, "косяк ближе и в секторе бокса"
    assert _person(him, scan) == pytest.approx((4.0, 0.3), abs=0.1)


@pytest.mark.unit
def test_neither_the_table_nor_the_wall_is_the_man_who_sits_between_them():
    """Он за столом: лидар видит кромку стола и стену за ним, а его самого - нет."""
    table, wall = (3.2, -0.9, 3.2, 0.9), (4.6, -4.0, 4.6, 4.0)
    him = _box(4.0, 0.0, height=1.25)
    for scan in (_scan(table, wall), _scan(wall)):
        assert _nearest(him, scan) is not None
        assert _person(him, scan) is None


@pytest.mark.unit
def test_what_stands_far_behind_him_is_taller_than_people_are():
    """Лучей на нём нет (чёрная одежда), а за ним - колонна уже бокса и стена."""
    him = _box(3.0, 0.0)
    for behind in ((6.0, -0.15, 6.0, 0.15), (6.0, -4.0, 6.0, 4.0)):
        assert _nearest(him, _scan(behind)) == pytest.approx(5.75, abs=0.05)
        assert _person(him, _scan(behind)) is None


@pytest.mark.unit
def test_he_stands_close_to_the_wall():
    """Скачка дальности между ним и стеной нет - предмет шире бокса, и решает рост."""
    wall = (3.2, -3.0, 3.2, 3.0)
    scan = _scan(*_legs(3.0, 0.0), wall)
    assert _person(_box(3.0, 0.0), scan) == pytest.approx((3.0, 0.0), abs=0.15)
    assert _person(_box(3.0, 0.0, height=1.2), scan) is None, "сидит: на его дальности - стол или стена"


@pytest.mark.unit
def test_he_is_taller_than_his_box_when_his_head_is_out_of_the_frame():
    wall = (1.35, -3.0, 1.35, 3.0)
    him = _box(1.2, 0.0)
    assert him.bbox[1] - him.bbox[3] / 2.0 == 0.0, "верх бокса - край кадра"
    assert _person(him, _scan(*_legs(1.2, 0.0), wall)) == pytest.approx((1.2, 0.0), abs=0.15)


@pytest.mark.unit
def test_one_beam_on_him_is_enough_and_two_that_disagree_are_not():
    far = _box(7.0, 0.0)
    assert _person(far, _scan((7.0, -0.05, 7.0, 0.05))) == pytest.approx((7.0, 0.0), abs=0.05)
    assert _person(far, _scan((6.2, 0.05, 6.2, 0.15), (7.0, -0.05, 7.0, 0.05))) is None


@pytest.mark.unit
def test_a_wall_with_lost_beams_is_still_a_wall():
    """Лидар теряет лучи на чёрном и блестящем: кусок стола между двумя дырами - уже бокса, но не человек."""
    him, table = _box(4.0, 0.0), (2.4, -1.5, 2.4, 1.5)
    ragged = _scan(table, lost=(-4 % 360, -3 % 360, 3, 4, 5))
    assert _nearest(him, ragged) == pytest.approx(2.15, abs=0.05)
    assert _person(him, ragged) is None


@pytest.mark.unit
@pytest.mark.parametrize("first_deg", [0, -180, -1])
def test_the_scan_is_a_circle(first_deg):
    """Первый и последний лучи - соседи: стол поперёк шва скана не рвётся на куски, а человек - не теряет ногу."""
    him, table = _box(4.0, 0.0), (2.4, -1.5, 2.4, 0.03)
    assert _person(him, _scan(table, first_deg=first_deg)) is None
    assert _person(him, _scan(*_legs(4.0, 0.0), first_deg=first_deg)) == pytest.approx((4.0, 0.0), abs=0.1)


# ---------------------------------------------------------------- момент кадра


class _Tf:
    """Робот поворачивается на месте ``rate`` рад/с; TF известен от ``since`` до ``until``."""

    def __init__(self, rate, since, until):
        self.rate, self.since, self.until = rate, since, until

    def at(self, target, source, stamp):
        if not self.since <= stamp <= self.until:
            raise TransformStale("нет данных")
        yaw = self.rate * (stamp - self.since)
        return RigidTransform((0.0, 0.0, 0.0), (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)))

    def latest(self, target, source, timeout_sec):
        return self.at(target, source, self.until)


def _feed(module, tf=None, scans=(), came=0.0):
    feed = module.follow.FollowFeed.__new__(module.follow.FollowFeed)
    feed._lock, feed._tf, feed._scan_came = threading.Lock(), tf, came
    feed._scans = collections.deque(scans, maxlen=module.follow.SCAN_DEPTH)
    feed._static = {"cam": _CAMERA_TF, "laser": _LASER}
    feed.static = feed._static.get
    return feed


@pytest.mark.unit
def test_the_scan_of_the_frame_is_the_nearest_by_its_stamp(follow, monkeypatch):  # noqa: F811
    monkeypatch.setattr(follow.follow, "time", types.SimpleNamespace(monotonic=lambda: 50.2))
    scans = [_scan(stamp=100.0 + 0.1 * i) for i in range(8)]
    feed = _feed(follow, scans=scans, came=50.0)
    assert feed.scan() is scans[-1]
    assert feed.scan_at(100.33) is scans[3] and feed.scan_at(100.9) is scans[-1]
    assert feed.scan_at(100.0 - follow.follow.SCAN_MATCH_S - 0.1) is scans[-1], "часы разошлись - последний"
    feed._scan_came = 50.2 - follow.follow.SCAN_MAX_AGE_S - 0.1
    assert feed.scan() is None and feed.scan_at(90.0) is None, "лидар замолчал"
    assert _feed(follow).scan_at(100.0) is None


@pytest.mark.unit
def test_the_pose_of_the_frame_is_the_pose_then(follow):  # noqa: F811
    feed = _feed(follow, tf=_Tf(rate=0.8, since=100.0, until=101.0))
    assert feed.robot_pose().theta == pytest.approx(0.8)
    assert feed.pose_at(100.5).ok and feed.pose_at(100.5).theta == pytest.approx(0.4)
    for unknown in (99.0, 101.2):
        assert not feed.pose_at(unknown).ok
        assert follow.follow._pose_then(feed, unknown, feed.robot_pose()).theta == pytest.approx(0.8)


@pytest.mark.unit
def test_a_late_frame_does_not_move_him_while_the_robot_turns(follow, monkeypatch):  # noqa: F811
    """Он стоит, робот поворачивается 0.8 рад/с, кадр пришёл через 0.3 с: последняя поза сдвинула бы его на 1 м."""
    rate, seen_at, came_at = 0.8, 100.2, 100.5
    him = (4.0, 0.6)

    def in_base(stamp):
        return ap.map_to_base(him, (0.0, 0.0), rate * (stamp - 100.0))

    monkeypatch.setattr(follow.follow, "time", types.SimpleNamespace(monotonic=lambda: 50.0))
    stamps = [100.0 + 0.1 * i for i in range(5)]
    scans = [_scan(*_legs(*in_base(stamp)), stamp=stamp) for stamp in stamps]
    feed = _feed(follow, _Tf(rate, 100.0, came_at), scans, came=50.0)
    tool, _publisher, _clock = _tool(follow, feed, monkeypatch=monkeypatch)
    tool._camera = _CAMERA
    late = _box(*in_base(seen_at), stamp=seen_at)
    (candidate,) = tool._candidates(feed, [late], feed.robot_pose())
    assert candidate.point == pytest.approx(him, abs=0.12)
    seen = follow.follow._obstacles(feed, feed.robot_pose())
    assert max(math.dist(point, him) for point in seen) < 0.25, "и лидар - по позе на момент последнего скана"


# ---------------------------------------------------------------- чем это питается


@pytest.mark.unit
def test_tf_is_asked_for_the_moment_and_not_waited_for():
    asked = []
    tf = mp.OnDemandTf.__new__(mp.OnDemandTf)
    tf._lookup = lambda *args: asked.append(args) or "трансформ"
    assert tf.at("map", "base_footprint", 100.5) == "трансформ"
    assert asked == [("map", "base_footprint", 100.5, 0.0)]


@pytest.mark.unit
def test_the_scan_keeps_its_stamp(follow):  # noqa: F811
    message = types.SimpleNamespace(
        header=types.SimpleNamespace(frame_id="laser", stamp=types.SimpleNamespace(sec=100, nanosec=250_000_000)),
        angle_min=0.0, angle_increment=0.1, range_min=0.05, range_max=12.0, ranges=[1.0, 2.0],
    )
    assert follow.approach.scan_from_message(message).stamp == pytest.approx(100.25)
