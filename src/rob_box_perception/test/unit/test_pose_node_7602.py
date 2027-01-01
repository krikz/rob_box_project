"""Узел позы (#7602): считает, только пока слушают; кадр — один раз; не считается — узел жив и сказал об этом раз.

Требует rclpy — без ROS пропускается, в CI идёт заданием «Unit Tests (ROS2 Lyrical)».
"""

from __future__ import annotations

import math
import types
from dataclasses import replace

import numpy as np
import pytest

pytest.importorskip("rclpy")

from rob_box_nav_common import people_pose  # noqa: E402
from rob_box_perception import pose_node  # noqa: E402
from rob_box_perception.gaze import Frame  # noqa: E402
from rob_box_perception.observation_frames import RigidTransform  # noqa: E402

BODY = tuple((float(place), 1.0, 0.9) for place in range(17))
PERSON = people_pose.Person(0.9, (0.0, 0.0, 10.0, 20.0), BODY)
LENS = people_pose.Camera(919.0, 919.0, 640.0, 360.0, up=(0.0, -1.0, 0.0))


def frame(stamp):
    return Frame(
        rgb=np.zeros((720, 1280, 3), np.uint8),
        scale=1.0,
        pad_left=0,
        pad_top=0,
        original_w=1280,
        original_h=720,
        frame_id="camera_color_optical_frame",
        stamp=stamp,
        source_name="oak_d",
        intrinsics=(919.0, 919.0, 640.0, 360.0),
    )


class Topic:
    def __init__(self):
        self.listeners, self.sent = 0, []

    def get_subscription_count(self):
        return self.listeners

    def publish(self, message):
        self.sent.append(people_pose.parse(message.data))


class Look:
    """Вместо подписок на камеру — кадры по списку."""

    opened = []

    def __init__(self, node):
        self.frames, self.closed = [], False
        Look.opened.append(self)

    def frame(self):
        return self.frames.pop(0) if self.frames else None

    def camera(self, seen):
        return LENS

    def close(self):
        self.closed = True


class Loader:
    def __init__(self):
        self.trouble = None

    def people(self, seen):
        if self.trouble is not None:
            raise self.trouble
        return (PERSON,)


@pytest.fixture
def node(monkeypatch):
    """Узел без ROS: ``__new__`` мимо конструктора, журнал — списком."""
    Look.opened = []
    monkeypatch.setattr(pose_node, "Look", Look)
    bare = pose_node.PoseNode.__new__(pose_node.PoseNode)
    bare._poses, bare._loader, bare._look, bare._broken = Topic(), Loader(), None, False
    bare.journal = []
    logger = types.SimpleNamespace(info=bare.journal.append, error=bare.journal.append)
    monkeypatch.setattr(bare, "get_logger", lambda: logger, raising=False)
    return bare


def test_nobody_listens_nothing_is_read_or_counted(node):
    node._tick()
    assert Look.opened == [] and node._poses.sent == []


def test_a_listener_gets_every_frame_once(node):
    node._poses.listeners = 1
    node._tick()
    (look,) = Look.opened
    look.frames = [frame(1.0), frame(1.2)]
    for _ in range(4):
        node._tick()
    assert [sent.stamp for sent in node._poses.sent] == [1.0, 1.2]
    assert node._poses.sent[0] == people_pose.PoseFrame(1.0, 1280, 720, LENS, (PERSON,))
    assert Look.opened == [look], "подписка одна на всё время"


def test_depth_of_the_frame_becomes_distance_to_the_joints(node, monkeypatch):
    """Глубина у кадра есть - есть и метры до суставов; не пришла - поза идёт без них."""
    asked = []

    def joint_depths(depth_mm, person, focal):
        asked.append((depth_mm.shape, person, focal))
        return (3.0,) * 17

    monkeypatch.setattr(pose_node, "joint_depths", joint_depths)
    node._poses.listeners = 1
    node._tick()
    Look.opened[0].frames = [replace(frame(1.0), depth_mm=np.full((720, 1280), 3000, np.uint16)), frame(1.2)]
    node._tick()
    node._tick()
    assert [sent.people[0].deep for sent in node._poses.sent] == [(3.0,) * 17, ()]
    assert asked == [((720, 1280), PERSON, 919.0)]


def test_the_last_listener_left_and_the_camera_is_let_go(node):
    node._poses.listeners = 1
    node._tick()
    node._poses.listeners = 0
    node._tick()
    assert Look.opened[0].closed and node._look is None
    node._poses.listeners = 1
    node._tick()
    assert len(Look.opened) == 2, "вернулся слушатель — вернулась и камера"


def test_trouble_is_said_once_and_recovery_too(node):
    node._poses.listeners = 1
    node._tick()
    node._loader.trouble = FileNotFoundError("Нет модели /opt/rob_box/models/yolov8s_pose.hef")
    Look.opened[0].frames = [frame(1.0 + place / 5) for place in range(5)]
    for _ in range(3):
        node._tick()
    assert node._poses.sent == [], "нет позы — нет сообщений"
    assert len(node.journal) == 1 and "Нет модели" in node.journal[0]
    node._loader.trouble = None
    node._tick()
    node._tick()
    assert len(node._poses.sent) == 2 and len(node.journal) == 2


def test_a_frame_is_looked_at_once(monkeypatch):
    """``poll_latest`` отдаёт прежний кадр, пока нет нового: по штампу видно, что его уже считали."""
    camera = types.SimpleNamespace(poll_latest=lambda: frame(3.0), stop=lambda: None)
    monkeypatch.setattr(pose_node, "OakDSource", lambda *_, **__: camera)
    monkeypatch.setattr(pose_node, "PullTfBuffer", lambda _: types.SimpleNamespace(close=lambda: None))
    look = pose_node.Look(None)
    assert look.frame().stamp == 3.0
    assert look.frame() is None


def test_the_mount_is_asked_until_known_and_then_forgotten(monkeypatch):
    asked, closed = [], []

    class Lookup:
        def __init__(self, frames):
            pass

        def latest(self, target, source, wait):
            asked.append((target, source))
            if len(asked) == 1:
                raise pose_node.NoTransform("TF ещё не пришёл")
            return tilted_up(15.0)

    monkeypatch.setattr(pose_node, "OakDSource", lambda *_, **__: types.SimpleNamespace(stop=lambda: None))
    monkeypatch.setattr(pose_node, "PullTfBuffer", lambda _: types.SimpleNamespace(close=lambda: closed.append(1)))
    monkeypatch.setattr(pose_node, "Tf2Lookup", Lookup)
    look = pose_node.Look(None)
    assert look.camera(frame(1.0)) is None
    seen = look.camera(frame(1.2))
    assert (seen.fx, seen.cx) == (919.0, 640.0)
    assert seen.mount == (*tilted_up(15.0).translation, *tilted_up(15.0).rotation)
    look.camera(frame(1.4))
    look.close()
    assert asked == [("base_link", "camera_color_optical_frame")] * 2 and closed == [1]


def tilted_up(degrees):
    """Камера на роботе: смотрит вперёд и на столько градусов вверх. Оси снимка: x вправо, y вниз, z вперёд."""
    half = math.radians(-degrees) / 2
    level = (-0.5, 0.5, -0.5, 0.5)
    tilt = (math.sin(half) * -1, 0.0, 0.0, math.cos(half))
    x1, y1, z1, w1 = level
    x2, y2, z2, w2 = tilt
    return RigidTransform(
        translation=(0.2, 0.0, 0.54),
        rotation=(
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ),
    )


def test_up_leans_towards_the_scene_when_the_camera_looks_up():
    assert pose_node.up_in_camera(tilted_up(0.0)) == pytest.approx((0.0, -1.0, 0.0), abs=1e-9)
    slope = math.radians(15.0)
    assert pose_node.up_in_camera(tilted_up(15.0)) == pytest.approx((0.0, -math.cos(slope), math.sin(slope)), abs=1e-9)
