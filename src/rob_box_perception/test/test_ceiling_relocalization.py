"""Перелокализация по меткам потолка (#5896, вариант 2): поза по метке над головой и решение «поправить / согласен».

Контракт:
  1. Поза по одной детекции: курс - ось x метки в карте (курс верха из раскладки + 90°) минус ось x метки в корпусе;
     положение - центр метки минус метка в корпусе. Наклон метки не берётся.
  2. ``correct`` - расхождение с оценкой rtabmap на штамп кадра больше порога в N кадрах подряд, и расхождения серии
     между собой согласны; поза - по последнему кадру. Потом пауза. Внутри порога - ``agree``, серия сбрасывается.
  3. Раскладка - только в кадре ``map``; битая строка не выключает остальные.
"""

from __future__ import annotations

import json
import math
import types

import pytest

from rob_box_perception import ceiling_relocalization as cr
from rob_box_perception import ceiling_relocalization_node as node_module
from rob_box_perception.tag_relocalization import Transform

TAG = cr.CeilingTag(6.0, 0.0, 3.11, 0.0)


def _yaw_q(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def _tag_in_base(robot, tag=TAG, z_up=True):
    """Что видит камера робота в позе ``robot`` (x, y, курс): метка в корпусе (``base_footprint``).

    Метка смотрит вниз, ось x рисунка в карте - курс верха + 90°. ``z_up=False`` - та же метка с осью z к камере (другое
    соглашение кадра метки): x та же, y и z перевёрнуты.
    """
    tag_in_map = Transform(tag.x, tag.y, tag.z, _yaw_q(tag.yaw + cr.LAYOUT_X_FROM_TOP))
    if not z_up:
        tag_in_map = tag_in_map.compose(Transform(0.0, 0.0, 0.0, (1.0, 0.0, 0.0, 0.0)))
    base_in_map = Transform(robot[0], robot[1], 0.0, _yaw_q(robot[2]))
    return base_in_map.inverse().compose(tag_in_map)


def _same_yaw(a, b):
    return abs(cr.wrap(a - b)) < 1e-9


# ---------------------------------------------------------------- поза по одной метке


@pytest.mark.parametrize("robot", [(6.0, 0.0, 0.0), (5.7, 0.3, 0.4), (6.4, -0.2, -2.6), (5.9, 0.1, math.pi)])
@pytest.mark.parametrize("tag_yaw", [0.0, 0.7])
@pytest.mark.parametrize("z_up", [True, False])
def test_pose_from_tag_inverts_the_observation(robot, tag_yaw, z_up):
    tag = cr.CeilingTag(6.0, 0.0, 3.11, tag_yaw)
    x, y, yaw = cr.robot_pose_from_tag(tag, _tag_in_base(robot, tag, z_up))
    assert (x, y) == pytest.approx(robot[:2], abs=1e-9)
    assert _same_yaw(yaw, robot[2])


@pytest.mark.parametrize("axis", [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0)])
def test_tag_tilt_does_not_move_the_pose(axis):
    """Наклон метки шумит до 8° на одной метке (стенд 15.12) - на курс и положение он не влияет."""
    robot = (5.8, 0.2, 0.3)
    tilt = math.radians(4.0)
    s = math.sin(tilt / 2.0)
    tilt_q = (axis[0] * s, axis[1] * s, 0.0, math.cos(tilt / 2.0))
    tilted = _tag_in_base(robot).compose(Transform(0.0, 0.0, 0.0, tilt_q))
    x, y, yaw = cr.robot_pose_from_tag(TAG, tilted)
    assert (x, y) == pytest.approx(robot[:2], abs=1e-9)
    assert abs(math.degrees(cr.wrap(yaw - robot[2]))) < 0.01


def test_layout_in_map_frame():
    message = json.dumps({
        "version": 1, "frame": "map", "source": "sim", "family": "36h11", "size": 0.119,
        "tags": {"100": {"x": 6, "y": 0, "z": 3.11, "yaw": 0.0}, "108": {"x": 0, "y": 0, "z": 3.11, "yaw": 1.5},
                 "109": {"y": 1.0}, "bad": {"x": 1, "y": 2}},
    })
    tags, frame = cr.parse_layout(message)
    assert frame == "map"
    assert tags == {100: cr.CeilingTag(6.0, 0.0, 3.11, 0.0), 108: cr.CeilingTag(0.0, 0.0, 3.11, 1.5)}


def test_layout_in_another_frame_has_no_tags():
    message = json.dumps({"frame": "world", "tags": {"100": {"x": 6, "y": 0, "z": 3.11, "yaw": 0.0}}})
    assert cr.parse_layout(message) == ({}, "world")


def test_tag_id_from_frame():
    assert cr.tag_id_from_frame("tag36h11:107") == 107
    assert cr.tag_id_from_frame("ceiling_camera_optical_frame") is None
    assert cr.tag_id_from_frame("tag36h11:x") is None


def test_odometry_delta_roundtrip():
    start, end = (1.0, 2.0, 0.5), (1.3, 2.4, 0.9)
    assert cr.compose2d(start, cr.relative2d(start, end)) == pytest.approx(end)


# ---------------------------------------------------------------- решение


def _reloc(**overrides):
    return cr.CeilingRelocalizer(cr.CeilingRelocConfig(**overrides), tags={100: TAG})


def _feed(reloc, robots, offset, t0=0.0, dt=0.2, tag_id=100):
    """Кадры метки: робот в позах ``robots``, оценка rtabmap - истина плюс ``offset`` (x, y, курс)."""
    out = []
    for i, robot in enumerate(robots):
        estimate = (robot[0] + offset[0], robot[1] + offset[1], robot[2] + offset[2])
        out.append(reloc.observe(t0 + i * dt, tag_id, _tag_in_base(robot), estimate))
    return out


STAND = [(5.9, 0.1, 0.2)] * 6


def test_agreeing_estimate_is_agree_and_never_corrected():
    decisions = _feed(_reloc(), STAND, (0.05, -0.03, math.radians(1.0)))
    assert [d.kind for d in decisions] == ["agree"] * 6
    assert decisions[0].error_m == pytest.approx(math.hypot(0.05, 0.03))


def test_shifted_estimate_is_corrected_on_the_third_frame():
    decisions = _feed(_reloc(), STAND[:4], (0.3, 0.0, 0.0))
    assert decisions[:2] == [None, None]
    assert decisions[2].kind == "correct" and decisions[2].tag_id == 100 and decisions[2].t == pytest.approx(0.4)
    assert decisions[2].pose == pytest.approx(STAND[0], abs=1e-9)
    assert decisions[2].error_m == pytest.approx(0.3)
    assert decisions[3] is None, "после поправки - пауза"


def test_turned_estimate_is_corrected():
    """Стенд 15.12, замер 2: курс +20° после ``initialpose`` - метка видит его с первого кадра."""
    decisions = _feed(_reloc(), STAND[:3], (0.0, 0.0, math.radians(20.0)))
    assert decisions[-1].kind == "correct" and decisions[-1].error_deg == pytest.approx(20.0)


def test_moving_robot_with_constant_offset_is_corrected():
    """На ходу позы кадров разные, а сдвиг оценки - один и тот же: серия согласна."""
    moving = [(5.6 + 0.04 * i, 0.1, 0.0) for i in range(3)]
    decisions = _feed(_reloc(), moving, (0.0, 0.25, 0.0))
    assert decisions[-1].kind == "correct" and decisions[-1].pose == pytest.approx(moving[-1], abs=1e-9)


def test_scattered_discrepancies_are_noise_not_a_shift():
    reloc = _reloc()
    for i, dy in enumerate((0.2, 0.32, 0.2, 0.32)):
        robot = STAND[0]
        estimate = (robot[0], robot[1] + dy, robot[2])
        assert reloc.observe(0.2 * i, 100, _tag_in_base(robot), estimate) is None


def test_agree_breaks_the_series():
    reloc = _reloc()
    robot = STAND[0]
    off = (robot[0] + 0.3, robot[1], robot[2])
    assert reloc.observe(0.0, 100, _tag_in_base(robot), off) is None
    assert reloc.observe(0.2, 100, _tag_in_base(robot), off) is None
    assert reloc.observe(0.4, 100, _tag_in_base(robot), robot).kind == "agree"
    assert reloc.observe(0.6, 100, _tag_in_base(robot), off) is None
    assert reloc.observe(0.8, 100, _tag_in_base(robot), off) is None
    assert reloc.observe(1.0, 100, _tag_in_base(robot), off).kind == "correct"


def test_old_frames_leave_the_series():
    reloc = _reloc(window_s=0.5)
    robot = STAND[0]
    off = (robot[0] + 0.3, robot[1], robot[2])
    assert reloc.observe(0.0, 100, _tag_in_base(robot), off) is None
    assert reloc.observe(0.2, 100, _tag_in_base(robot), off) is None
    assert reloc.observe(5.0, 100, _tag_in_base(robot), off) is None, "два кадра 5 с назад - уже не серия"


def test_cooldown_then_correct_again():
    reloc = _reloc(cooldown_s=5.0)
    assert _feed(reloc, STAND[:3], (0.3, 0.0, 0.0))[-1].kind == "correct"
    assert _feed(reloc, STAND[:3], (0.3, 0.0, 0.0), t0=1.0) == [None, None, None]
    assert _feed(reloc, STAND[:3], (0.3, 0.0, 0.0), t0=6.0)[-1].kind == "correct"


def test_unknown_tag_or_missing_estimate_is_ignored():
    reloc = _reloc()
    robot = STAND[0]
    assert reloc.observe(0.0, 999, _tag_in_base(robot), robot) is None
    assert reloc.observe(0.0, 100, _tag_in_base(robot), None) is None


# ---------------------------------------------------------------- нода: разбор сообщений без ROS


def test_node_helpers_parse_ros_messages():
    msg = types.SimpleNamespace(
        translation=types.SimpleNamespace(x=1.0, y=2.0, z=3.0),
        rotation=types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(0.25), w=math.cos(0.25)),
    )
    transform = node_module.transform_from_msg(msg)
    assert node_module.pose2(transform) == pytest.approx((1.0, 2.0, 0.5))
    assert node_module.stamp_seconds(types.SimpleNamespace(sec=12, nanosec=500_000_000)) == pytest.approx(12.5)



# ---------------------------------------------------------------- нода: всё, кроме ROS (RelocRunner)


def _stamp(seconds):
    return types.SimpleNamespace(sec=int(seconds), nanosec=int(round((seconds - int(seconds)) * 1e9)))


CAMERA = Transform(-0.170663, 0.065, 0.5758, (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)))
LAYOUT = json.dumps({"frame": "map", "tags": {"100": {"x": 6.0, "y": 0.0, "z": 3.11, "yaw": 0.0}}})


class _World:
    """Фейк TF и выходов ноды: истинная поза робота, сдвиг оценки rtabmap, одометрия «сейчас»."""

    def __init__(self, robot, offset=(0.0, 0.0, 0.0), odom_at=(1.0, 0.0, 0.0), odom_now=(1.0, 0.0, 0.0)):
        self.robot, self.offset, self.odom_at, self.odom_now = robot, offset, odom_at, odom_now
        self.published, self.lines = [], []

    def lookup(self, parent, child, stamp):
        if (parent, child) == ("base_footprint", "ceiling_camera_optical_frame"):
            return CAMERA, None
        if (parent, child) == ("map", "base_footprint"):
            r = self.robot
            return Transform(r[0] + self.offset[0], r[1] + self.offset[1], 0.0, _yaw_q(r[2] + self.offset[2])), stamp
        if (parent, child) == ("odom", "base_footprint"):
            pose = self.odom_at if stamp is not None else self.odom_now
            return Transform(pose[0], pose[1], 0.0, _yaw_q(pose[2])), _stamp(99.0) if stamp is None else stamp
        return None

    def runner(self, **config):
        runner = node_module.RelocRunner(
            cr.CeilingRelocalizer(cr.CeilingRelocConfig(**config)),
            {"map": "map", "odom": "odom", "base": "base_footprint"},
            self.lookup,
            lambda pose, stamp: self.published.append((pose, stamp)),
            lambda level, line: self.lines.append((level, line)),
            agree_log_s=1.0,
        )
        runner.on_layout(LAYOUT)
        return runner

    def frames(self, runner, count, t0=10.0, dt=0.2):
        tag_in_camera = CAMERA.inverse().compose(_tag_in_base(self.robot))
        for i in range(count):
            runner.on_tags([("tag36h11:100", "ceiling_camera_optical_frame", _stamp(t0 + i * dt), tag_in_camera)])


def test_runner_corrects_and_moves_the_pose_by_odometry():
    world = _World((5.9, 0.1, 0.2), offset=(0.3, 0.0, 0.0), odom_at=(1.0, 0.0, 0.0), odom_now=(1.1, 0.0, 0.0))
    runner = world.runner()
    world.frames(runner, 3)
    [(pose, stamp)] = world.published
    expected = cr.compose2d((5.9, 0.1, 0.2), (0.1, 0.0, 0.0))
    assert pose == pytest.approx(expected, abs=1e-6), "поза по метке + 10 см одометрии с кадра до «сейчас»"
    assert (stamp.sec, stamp.nanosec) == (99, 0), "штамп - последней позы одометрии"
    assert world.lines[-1][0] == "warning" and "RELOC метка 100" in world.lines[-1][1]


def test_runner_without_odometry_publishes_the_frame_pose():
    world = _World((5.9, 0.1, 0.2), offset=(0.0, 0.0, math.radians(20.0)))
    full = world.lookup
    world.lookup = lambda parent, child, stamp: None if parent == "odom" else full(parent, child, stamp)
    runner = world.runner()
    world.frames(runner, 3, t0=10.0)
    [(pose, stamp)] = world.published
    assert pose == pytest.approx((5.9, 0.1, 0.2), abs=1e-6) and stamp_value(stamp) == pytest.approx(10.4)


def stamp_value(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def test_runner_agree_summary_and_nothing_published():
    world = _World((5.9, 0.1, 0.2), offset=(0.02, 0.0, 0.0))
    runner = world.runner()
    world.frames(runner, 8)
    assert world.published == []
    summaries = [line for level, line in world.lines if "согласны" in line]
    assert summaries and "2.0 см" in summaries[0]


def test_runner_skips_unknown_tags_and_missing_camera():
    world = _World((5.9, 0.1, 0.2), offset=(0.3, 0.0, 0.0))
    runner = world.runner()
    tag_in_camera = CAMERA.inverse().compose(_tag_in_base(world.robot))
    for i in range(3):
        runner.on_tags([("tag36h11:555", "ceiling_camera_optical_frame", _stamp(10 + i * 0.2), tag_in_camera)])
        runner.on_tags([("tag36h11:100", "unknown_camera", _stamp(10 + i * 0.2), tag_in_camera)])
    assert world.published == []


def test_runner_layout_in_wrong_frame_warns():
    world = _World((5.9, 0.1, 0.2))
    runner = world.runner()
    runner.on_layout(json.dumps({"frame": "world", "tags": {}}))
    assert runner.reloc.tags == {} and world.lines[-1][0] == "warning"


def test_initialpose_message_fields():
    message = types.SimpleNamespace(
        header=types.SimpleNamespace(frame_id="", stamp=None),
        pose=types.SimpleNamespace(
            pose=types.SimpleNamespace(
                position=types.SimpleNamespace(x=0.0, y=0.0), orientation=types.SimpleNamespace(z=0.0, w=1.0)
            ),
            covariance=[0.0] * 36,
        ),
    )
    out = node_module.initialpose_message(message, "map", (1.0, 2.0, math.pi / 2), _stamp(5.0))
    assert out.header.frame_id == "map" and (out.pose.pose.position.x, out.pose.pose.position.y) == (1.0, 2.0)
    assert out.pose.pose.orientation.z == pytest.approx(math.sin(math.pi / 4))
    assert out.pose.covariance[0] == pytest.approx(node_module.POSE_STDDEV_M ** 2)
    assert out.pose.covariance[35] == pytest.approx(math.radians(node_module.POSE_STDDEV_DEG) ** 2)
