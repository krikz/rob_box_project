"""Камера и лидар в клиенте мостика (вид «глазами робота», #5796) - там же, где в URDF робота.

По камере стоит экран и увеличен пол под ним, от лидара рисуются точки скана. Разойдись числа с роботом - карта под
ногами перестала бы сходиться с картинкой камеры и со сканом, а увидеть это можно только в шлеме.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[3]
XACRO = (SRC / "rob_box_description" / "urdf" / "rob_box.xacro").read_text(encoding="utf-8")
CLIENT_SRC = SRC / "rob_box_quest" / "webxr_client" / "src"
CLIENT = (CLIENT_SRC / "nav" / "robot_camera.ts").read_text(encoding="utf-8")


def _property(name: str) -> float:
    """Число из ``<xacro:property name=... value=...>``."""
    return float(re.search(rf'<xacro:property name="{name}" value="([-\d.]+)"', XACRO).group(1))


def _client(name: str) -> float:
    """Число из ``ROBOT_CAMERA`` клиента."""
    return float(re.search(rf"^  {name}: (-?[\d.]+),?$", CLIENT, re.MULTILINE).group(1))


def _constant(path: str, name: str) -> float:
    """Число из ``export const NAME = …;`` в файле клиента."""
    text = (CLIENT_SRC / path).read_text(encoding="utf-8")
    return float(re.search(rf"^export const {name} = ([\d.]+);$", text, re.MULTILINE).group(1))


def _base_link_z() -> float:
    """Высота ``base_link`` над полом."""
    return _property("wheel_radius") - _property("axle_z")


def test_lidar_stands_where_the_urdf_puts_it() -> None:
    origin = re.search(r'<xacro:lidar name="lslidar_n10" parent_link="base_link" origin_xyz="([^"]+)"', XACRO)
    x, y, z = map(float, origin.group(1).split())
    assert _constant("scene/lidar_payload.ts", "LIDAR_OFFSET_Z_M") == pytest.approx(-x)
    assert y == pytest.approx(0, abs=0.01), "клиент рисует скан без сдвига вбок"
    assert _constant("scene/lidar_overlay.ts", "LIDAR_HEIGHT_M") == pytest.approx(_base_link_z() + z)


def test_camera_stands_where_the_urdf_puts_it() -> None:
    origin = re.search(r'<xacro:oak_d_camera name="camera" parent_link="base_link" origin_xyz="([^"]+)"', XACRO)
    x, _y, z = map(float, origin.group(1).split())
    assert _client("forwardM") == pytest.approx(x)
    assert _client("heightM") == pytest.approx(_base_link_z() + z)
    assert _client("tiltDeg") == pytest.approx(_property("camera_mount_tilt_deg"))


def test_camera_sees_as_wide_as_the_sensor_of_the_urdf() -> None:
    sensor = XACRO[XACRO.index('<sensor name="oak_rgb_sensor"') :]
    fov = re.search(r"<horizontal_fov>([\d.]+)</horizontal_fov>", sensor)
    width, height = re.search(r"SIM_CAMERA_WIDTH (\d+)\).*?SIM_CAMERA_HEIGHT (\d+)\)", sensor, re.DOTALL).groups()
    aspect = re.search(r"^  aspect: (\d+) / (\d+)$", CLIENT, re.MULTILINE)
    assert _client("hfovRad") == pytest.approx(float(fov.group(1)))
    assert int(aspect.group(1)) / int(aspect.group(2)) == pytest.approx(int(width) / int(height))
