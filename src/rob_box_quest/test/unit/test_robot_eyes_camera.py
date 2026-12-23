"""Камера в клиенте мостика (вид «глазами робота», #5796) - та же, что в URDF робота.

По этим числам стоит экран и увеличен пол под ним. Разойдись они с роботом - карта под ногами перестала бы сходиться
с картинкой камеры, а увидеть это можно только в шлеме.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[3]
XACRO = (SRC / "rob_box_description" / "urdf" / "rob_box.xacro").read_text(encoding="utf-8")
CLIENT = (SRC / "rob_box_quest" / "webxr_client" / "src" / "nav" / "robot_camera.ts").read_text(encoding="utf-8")


def _property(name: str) -> float:
    """Число из ``<xacro:property name=... value=...>``."""
    return float(re.search(rf'<xacro:property name="{name}" value="([-\d.]+)"', XACRO).group(1))


def _client(name: str) -> float:
    """Число из ``ROBOT_CAMERA`` клиента."""
    return float(re.search(rf"^  {name}: (-?[\d.]+),?$", CLIENT, re.MULTILINE).group(1))


def test_camera_stands_where_the_urdf_puts_it() -> None:
    origin = re.search(r'<xacro:oak_d_camera name="camera" parent_link="base_link" origin_xyz="([^"]+)"', XACRO)
    x, _y, z = map(float, origin.group(1).split())
    base_link_z = _property("wheel_radius") - _property("axle_z")
    assert _client("forwardM") == pytest.approx(x)
    assert _client("heightM") == pytest.approx(base_link_z + z)
    assert _client("tiltDeg") == pytest.approx(_property("camera_mount_tilt_deg"))


def test_camera_sees_as_wide_as_the_sensor_of_the_urdf() -> None:
    sensor = XACRO[XACRO.index('<sensor name="oak_rgb_sensor"') :]
    fov = re.search(r"<horizontal_fov>([\d.]+)</horizontal_fov>", sensor)
    width, height = re.search(r"SIM_CAMERA_WIDTH (\d+)\).*?SIM_CAMERA_HEIGHT (\d+)\)", sensor, re.DOTALL).groups()
    aspect = re.search(r"^  aspect: (\d+) / (\d+)$", CLIENT, re.MULTILINE)
    assert _client("hfovRad") == pytest.approx(float(fov.group(1)))
    assert int(aspect.group(1)) / int(aspect.group(2)) == pytest.approx(int(width) / int(height))
