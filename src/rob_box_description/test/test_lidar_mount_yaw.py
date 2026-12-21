"""Курс лидара на роботе (#6715): звено lslidar_n10 повёрнуто на -7,7° только у настоящего робота.

Замер на полу 21.12.2026: два прямых проезда по рулетке, разворот на месте и сверка камеры с лидаром дали один и тот же
поворот нуля данных N10 по часовой от оси корпуса. Сим — идеальный лидар (0 при sim:=true); стенд HIL собирает URDF
робота с LIDAR_MOUNT_YAW_DEG=0, иначе облако сима в base_link повернулось бы на 7,7°.
"""

import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
REPO = PKG.parents[1]
GOLDEN = PKG / "test" / "golden" / "rob_box_real.urdf"
XACRO = PKG / "urdf" / "rob_box.xacro"
HIL_COMPOSE = REPO / "docker" / "main" / "compose.hil.yaml"

LIDAR_YAW_DEG = -7.7


def _lidar_joint_rpy(urdf_path: Path):
    root = ET.parse(urdf_path).getroot()
    joint = next(j for j in root.iter("joint") if j.get("name") == "lslidar_n10_joint")
    return [float(v) for v in joint.find("origin").get("rpy").split()]


def test_golden_real_urdf_has_lidar_yaw():
    roll, pitch, yaw = _lidar_joint_rpy(GOLDEN)
    assert roll == 0.0 and pitch == 0.0
    assert math.isclose(yaw, math.radians(LIDAR_YAW_DEG), abs_tol=1e-9)


def test_xacro_default_matches_golden_and_sim_is_zero():
    text = XACRO.read_text(encoding="utf-8")
    default = re.search(r"\$\(optenv LIDAR_MOUNT_YAW_DEG (-?[0-9.]+)\)", text)
    assert default, "умолчание LIDAR_MOUNT_YAW_DEG в rob_box.xacro не найдено"
    assert float(default.group(1)) == LIDAR_YAW_DEG
    assert "0.0 if is_sim else radians(float(lidar_mount_yaw_deg))" in text
    assert "origin_rpy=\"${'0 0 %r' % lidar_mount_yaw}\"" in text


def test_hil_robot_state_publisher_gets_zero_lidar_yaw():
    text = HIL_COMPOSE.read_text(encoding="utf-8")
    block = text.split("robot-state-publisher:", 1)[1].split("\n  twist-mux:", 1)[0]
    assert "- LIDAR_MOUNT_YAW_DEG=0" in block
