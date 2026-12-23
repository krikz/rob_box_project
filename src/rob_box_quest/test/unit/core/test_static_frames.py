"""``/tf_static`` → курс датчика на корпусе (``core/static_frames.py``).

На роботе лидар повёрнут к корпусу на −7,7° (``rob_box.xacro``, #6715), на стенде HIL — на 0. Без этого курса скан на
полу мостика в пяти метрах уходил от стен карты на 0,67 м.
"""

from __future__ import annotations

import math
import sys
from types import ModuleType
from types import SimpleNamespace as NS

import pytest

from rob_box_quest.core.static_frames import StaticFrames, subscribe_static_frames

ROBOT_LIDAR_YAW = math.radians(-7.7)


def _link(parent: str, child: str, *, yaw: float = 0.0, pitch: float = 0.0) -> NS:
    """Звено TF с поворотом URDF ``rpy="0 pitch yaw"``: кватернион Z(yaw)·Y(pitch)."""
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    rotation = NS(x=-sy * sp, y=cy * sp, z=sy * cp, w=cy * cp)
    return NS(header=NS(frame_id=parent), child_frame_id=child, transform=NS(rotation=rotation))


def _frames(*links: NS) -> StaticFrames:
    frames = StaticFrames()
    frames.on_message(NS(transforms=list(links)))
    return frames


@pytest.mark.parametrize("yaw", [ROBOT_LIDAR_YAW, 0.0, math.radians(120.0)])
def test_yaw_of_a_sensor_bolted_to_the_body(yaw: float) -> None:
    frames = _frames(_link("base_link", "lslidar_n10", yaw=yaw))
    assert frames.yaw_of("lslidar_n10") == pytest.approx(yaw, abs=1e-9)


def test_yaw_goes_through_the_whole_chain() -> None:
    """Датчик на мачте, мачта на корпусе — курсы складываются; наклон датчика вниз курс не меняет."""
    frames = _frames(
        _link("base_link", "mast", yaw=math.radians(30.0)),
        _link("mast", "sensor", yaw=math.radians(-10.0), pitch=math.radians(15.0)),
    )
    assert math.degrees(frames.yaw_of("sensor")) == pytest.approx(20.0, abs=1e-6)


def test_links_come_from_several_publishers_and_the_new_one_wins() -> None:
    """У каждого издателя темы свои звенья; URDF собрали заново — берём новый курс."""
    frames = _frames(_link("base_link", "lslidar_n10", yaw=ROBOT_LIDAR_YAW))
    frames.on_message(NS(transforms=[_link("base_link", "oak_d_camera")]))
    assert frames.yaw_of("lslidar_n10") == pytest.approx(ROBOT_LIDAR_YAW, abs=1e-9)

    frames.on_message(NS(transforms=[_link("base_link", "lslidar_n10", yaw=math.radians(-7.3))]))
    assert math.degrees(frames.yaw_of("lslidar_n10")) == pytest.approx(-7.3, abs=1e-6)


def test_leading_slash_in_a_frame_name_is_the_same_frame() -> None:
    frames = _frames(_link("/base_link", "/lslidar_n10", yaw=ROBOT_LIDAR_YAW))
    assert frames.yaw_of("lslidar_n10") == frames.yaw_of("/lslidar_n10") == pytest.approx(ROBOT_LIDAR_YAW, abs=1e-9)


def test_unknown_course_is_none_not_zero() -> None:
    """Нет звена, цепочка мимо корпуса или петля: «не знаю», а не «курс 0» — и без зависания."""
    assert StaticFrames().yaw_of("lslidar_n10") is None
    assert _frames(_link("world", "lslidar_n10")).yaw_of("lslidar_n10") is None
    assert _frames(_link("b", "a"), _link("a", "b")).yaw_of("a") is None


class _Node:
    def __init__(self) -> None:
        self.subscriptions: list[tuple] = []
        self.warnings: list[str] = []

    def create_subscription(self, msg_type, topic, callback, qos):  # noqa: ANN001, ANN201
        self.subscriptions.append((msg_type, topic, callback, qos))
        return self.subscriptions[-1]

    def get_logger(self) -> NS:
        return NS(warning=self.warnings.append)


def _module(name: str, **attributes: object) -> ModuleType:
    module = ModuleType(name)
    for attribute, value in attributes.items():
        setattr(module, attribute, value)
    return module


def _ros(monkeypatch: pytest.MonkeyPatch) -> type:
    """Подменить ``rclpy.qos`` и ``tf2_msgs.msg``: тест одинаков с ROS и без него."""

    class TFMessage:
        pass

    qos = _module(
        "rclpy.qos",
        DurabilityPolicy=NS(TRANSIENT_LOCAL="transient_local"),
        HistoryPolicy=NS(KEEP_LAST="keep_last"),
        ReliabilityPolicy=NS(RELIABLE="reliable"),
        QoSProfile=lambda **settings: settings,
    )
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos)
    monkeypatch.setitem(sys.modules, "tf2_msgs.msg", _module("tf2_msgs.msg", TFMessage=TFMessage))
    return TFMessage


def test_subscription_gets_the_latched_history(monkeypatch: pytest.MonkeyPatch) -> None:
    """Консоль встаёт позже робота: без TRANSIENT_LOCAL она не получила бы ни одного звена."""
    message_type = _ros(monkeypatch)
    node, frames = _Node(), StaticFrames()

    subscription = subscribe_static_frames(node, frames)

    assert subscription is not None and node.warnings == []
    ((msg_type, topic, callback, qos),) = node.subscriptions
    assert (msg_type, topic) == (message_type, "/tf_static")
    assert (qos["durability"], qos["reliability"], qos["history"]) == ("transient_local", "reliable", "keep_last")
    assert qos["depth"] >= 10, "у темы несколько издателей, у каждого своя последняя посылка"
    callback(NS(transforms=[_link("base_link", "lslidar_n10", yaw=ROBOT_LIDAR_YAW)]))
    assert frames.yaw_of("lslidar_n10") == pytest.approx(ROBOT_LIDAR_YAW, abs=1e-9)


def test_without_tf2_msgs_the_node_works_and_says_why(monkeypatch: pytest.MonkeyPatch) -> None:
    _ros(monkeypatch)
    monkeypatch.setitem(sys.modules, "tf2_msgs.msg", None)  # None в sys.modules — ImportError
    node = _Node()

    assert subscribe_static_frames(node, StaticFrames()) is None
    assert node.subscriptions == []
    assert len(node.warnings) == 1 and "/tf_static" in node.warnings[0]
