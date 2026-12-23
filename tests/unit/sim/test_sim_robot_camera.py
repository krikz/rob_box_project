"""Числа передней камеры для расчётов сима - те же, что в URDF робота."""

from __future__ import annotations

import math
import re
from pathlib import Path

import pytest
from rob_box_sim.geometry2d import Pose2D

from rob_box_sim import robot_camera

REPO = Path(__file__).resolve().parents[3]
XACRO = (REPO / "src" / "rob_box_description" / "urdf" / "rob_box.xacro").read_text(encoding="utf-8")


def _number(name: str) -> float:
    """Число из ``<xacro:property name=... value=...>``."""
    return float(re.search(rf'<xacro:property name="{name}" value="([-\d.]+)"', XACRO).group(1))


def test_camera_is_where_the_urdf_puts_it():
    origin = re.search(r'<xacro:oak_d_camera name="camera" parent_link="base_link" origin_xyz="([^"]+)"', XACRO)
    x, y, z = map(float, origin.group(1).split())
    assert robot_camera.CAMERA == Pose2D(x, y)
    assert robot_camera.CAMERA_Z == pytest.approx(_number("wheel_radius") - _number("axle_z") + z)
    assert robot_camera.CAMERA_TILT == pytest.approx(math.radians(_number("camera_mount_tilt_deg")))


def test_camera_sees_as_wide_as_the_sensor_of_the_urdf():
    sensor = XACRO[XACRO.index('<sensor name="oak_rgb_sensor"') :]
    fov = re.search(r"<horizontal_fov>([\d.]+)</horizontal_fov>", sensor)
    width, height = re.search(r"SIM_CAMERA_WIDTH (\d+)\).*?SIM_CAMERA_HEIGHT (\d+)\)", sensor, re.S).groups()
    assert robot_camera.CAMERA_HFOV == float(fov.group(1))
    assert robot_camera.CAMERA_ASPECT == pytest.approx(int(width) / int(height))
