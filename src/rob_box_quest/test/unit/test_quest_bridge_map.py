"""Карта в мосте консоли: полный кадр с PNG, между ними — лёгкие кадры «только поза» (#2618, #5657).

Полный кадр кодирует рабочий поток, лёгкие шлёт таймер узла, поэтому геометрия и PNG хранятся одной парой: кадр с
рисунком новой карты и размерами прежней положил бы стены мимо.

Файл идёт и без ROS: модули подменяет фикстура ``quest_node_mod`` (``test/unit/conftest.py``).
"""

import logging
from types import SimpleNamespace

import pytest

msgpack = pytest.importorskip("msgpack")

POSE = (1.0, 2.0, 0.5)


class _Publisher:
    def publish(self, _message) -> None:
        pass


class _Node:
    def get_logger(self):
        return logging.getLogger("test_quest_bridge_map")


class _Clock:
    """Часы моста: ``time.monotonic`` двигает тест."""

    def __init__(self) -> None:
        self.now = 1000.0

    def monotonic(self) -> float:
        return self.now

    @staticmethod
    def time() -> float:
        return 1_700_000_000.0


def _grid(width: int, origin_x: float) -> SimpleNamespace:
    return SimpleNamespace(
        data=[0] * (width * 2),
        info=SimpleNamespace(
            resolution=0.05,
            width=width,
            height=2,
            origin=SimpleNamespace(position=SimpleNamespace(x=origin_x, y=-1.0)),
        ),
    )


@pytest.fixture
def bridge_map(quest_node_mod, monkeypatch):
    """Мост с подставными часами и кодировщиком: PNG карты — это её ширина текстом."""
    clock = _Clock()
    monkeypatch.setattr(quest_node_mod, "time", clock)
    monkeypatch.setattr(quest_node_mod, "grid_to_png", lambda data, width, height: f"png {width}".encode())
    bridge = quest_node_mod.QuestBridge(node=_Node(), cmd_vel_quest_pub=_Publisher(), cmd_vel_emergency_pub=_Publisher())
    frames = []

    def publish_frame(name, payload):
        assert name == "map_2d"
        frames.append(msgpack.unpackb(payload, raw=False))

    monkeypatch.setattr(bridge, "publish_frame", publish_frame)
    return SimpleNamespace(bridge=bridge, clock=clock, frames=frames, module=quest_node_mod)


def test_no_pose_frames_until_the_map_comes(bridge_map):
    bridge_map.bridge.publish_map_pose(POSE)

    assert bridge_map.frames == []


def test_pose_frame_carries_the_geometry_and_no_picture(bridge_map):
    bridge_map.bridge.on_map(_grid(3, -4.0), POSE)
    bridge_map.clock.now += 0.2
    bridge_map.bridge.publish_map_pose((1.5, 2.0, 0.5))

    full, light = bridge_map.frames
    assert (full["width"], full["origin_x"], full["png"]) == (3, -4.0, b"png 3")
    assert (light["width"], light["origin_x"], light["robot_x"]) == (3, -4.0, 1.5)
    assert "png" not in light


def test_picture_is_repeated_for_those_who_joined_later(bridge_map):
    bridge_map.bridge.on_map(_grid(3, -4.0), POSE)
    bridge_map.clock.now += bridge_map.module.MAP_PNG_RESEND_PERIOD_S
    bridge_map.bridge.publish_map_pose(POSE)

    assert bridge_map.frames[-1]["png"] == b"png 3"


def test_map_is_encoded_no_more_than_once_a_period(bridge_map):
    bridge_map.bridge.on_map(_grid(3, -4.0), POSE)
    bridge_map.clock.now += 1.0
    bridge_map.bridge.on_map(_grid(5, -6.0), POSE)
    assert len(bridge_map.frames) == 1

    bridge_map.clock.now += bridge_map.module.MAP_PNG_MIN_PERIOD_S
    bridge_map.bridge.on_map(_grid(5, -6.0), POSE)
    assert bridge_map.frames[-1]["png"] == b"png 5"


def test_pose_during_encoding_goes_with_the_previous_map(bridge_map, monkeypatch):
    """Таймер позы сработал, пока рабочий поток кодирует новую карту: кадр целиком от прежней, не вперемешку."""
    bridge = bridge_map.bridge
    bridge.on_map(_grid(3, -4.0), POSE)
    bridge_map.clock.now += bridge_map.module.MAP_PNG_MIN_PERIOD_S

    def encode(data, width, height):
        bridge.publish_map_pose(POSE)
        return f"png {width}".encode()

    monkeypatch.setattr(bridge_map.module, "grid_to_png", encode)
    bridge.on_map(_grid(5, -6.0), POSE)

    during, after = bridge_map.frames[-2:]
    assert (during["width"], during["origin_x"], during["png"]) == (3, -4.0, b"png 3")
    assert (after["width"], after["origin_x"], after["png"]) == (5, -6.0, b"png 5")


def test_broken_grid_does_not_stop_the_node(bridge_map, monkeypatch, caplog):
    def broken(data, width, height):
        raise ValueError("grid data length 5 != 3×2 = 6")

    monkeypatch.setattr(bridge_map.module, "grid_to_png", broken)
    with caplog.at_level(logging.WARNING, logger="rob_box_quest.quest_node"):
        bridge_map.bridge.on_map(_grid(3, -4.0), POSE)

    assert bridge_map.frames == []
    assert "grid encode failed" in caplog.text
