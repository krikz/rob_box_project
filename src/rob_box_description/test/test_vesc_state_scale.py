"""Числа колёс VESC в боевом URDF: состояние по eRPM (#4360) и режим speed (#6733).

Формулы повторяют ``src/vesc_nexus/src/vesc_nexus/src/vesc_handler.cpp``:

* state (``updateMotion``):
  ``rad/s = erpm / pole_pairs * 2π / 60 / gear_ratio``, ``pole_pairs = max(1, poles // 2)``;
  position — интеграл этой скорости;
* режим speed (vesc_nexus 2.3.0, ``WheelSpeedRegulator``): прямая связь
  ``duty = wheel_rad_s / ω_max``, ``ω_max = 2π · max_rps / gear_ratio · U_bat / max_rps_voltage``,
  плюс ограниченная поправка ПИ по eRPM; ``min_duty`` не применяется.

#4360 (04.11): ``gear_ratio`` умножен на 1.326 — состояние колеса совпало с тахометром.
#6733 (21.12): ``max_rps`` — замер наклона duty → обороты (CAN, пол 14:57Z и кирпичи 15:06Z, 41,2 В):
7570–8530 eRPM на единицу duty, 8,6 об/с = 7740. Прежние 16.1772 (12.2 × 1.326) завышены в 1,7–2 раза:
в режиме duty их прикрывала добавка ``min_duty``. Параметры читаются из ``urdf/rob_box_ros2_control.xacro``
(боевой URDF; эталон — ``golden/rob_box_real.urdf``).
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
XACRO = PKG / "urdf" / "rob_box_ros2_control.xacro"
GOLDEN = PKG / "test" / "golden" / "rob_box_real.urdf"

# Конфиг до #4360.
OLD_GEAR = 2.17
SCALE = 1.326  # драйвер/тахометр, 04.11
WHEEL_RADIUS = 0.1143

# (команда м/с, драйвер об/мин при старом конфиге, тахометр об/мин) — замер 04.11,
# робот на кирпичах, right_front_wheel_joint.
MEASURED = [
    (0.2, 22.8, 17.3),
    (0.6, 45.6, 34.4),
    (1.0, 68.3, 51.5),
]

# Наклон duty → eRPM по колёсам, 21.12 (#6733): модель первого порядка по записи CAN, 41,2 В.
SLOPE_ERPM_PER_DUTY = {
    "left_front_wheel_joint": (7758, 8531),   # (пол, кирпичи)
    "right_front_wheel_joint": (7718, 8069),
    "left_rear_wheel_joint": (7570, 7053),    # тугое колесо, #6750
    "right_rear_wheel_joint": (7718, 7691),
}

# Проба режима speed на кирпичах 21.12 17:04Z: средний SET_DUTY исправных колёс (ЛП, ПП) на ступени, 41,0 В.
PROBE_DUTY = {
    0.1: (0.0477, 0.0482),
    0.2: (0.0933, 0.0940),
}


def _params(path: Path) -> tuple[dict[str, str], dict[str, dict[str, str]]]:
    root = ET.parse(path).getroot()
    for rc in root.iter("ros2_control"):
        plugin = rc.find("hardware/plugin")
        if plugin is not None and "vesc_nexus" in (plugin.text or ""):
            hw = {p.get("name"): p.text for p in rc.find("hardware").findall("param")}
            joints = {j.get("name"): {p.get("name"): p.text for p in j.findall("param")}
                      for j in rc.findall("joint")}
            return hw, joints
    raise AssertionError(f"нет ros2_control с vesc_nexus в {path}")


HW, JOINTS = _params(XACRO)
GEAR = float(HW["gear_ratio"])


def state_rpm(erpm: float, poles: int, gear: float) -> float:
    """updateMotion: eRPM → об/мин колеса."""
    rad_s = erpm / max(1, poles // 2) * 2 * math.pi / 60.0 / gear
    return rad_s * 60.0 / (2 * math.pi)


def erpm_from_state_rpm(rpm: float, poles: int, gear: float) -> float:
    return rpm * gear * max(1, poles // 2)


def feedforward_duty(wheel_m_s: float, max_rps: float, voltage: float) -> float:
    """Прямая связь режима speed: доля duty без поправки регулятора."""
    omega_max = 2 * math.pi * max_rps / GEAR * voltage / float(HW["max_rps_voltage"])
    return wheel_m_s / WHEEL_RADIUS / omega_max


def test_config_speed_mode_poles_untouched():
    assert HW["control_mode"] == "speed"
    assert float(HW["max_rps_voltage"]) == pytest.approx(41.0)
    assert len(JOINTS) == 4
    for name, jp in JOINTS.items():
        assert int(jp["poles"]) == 30, name


def test_golden_urdf_has_same_vesc_params_as_xacro():
    assert _params(GOLDEN) == (HW, JOINTS)


def test_gear_ratio_keeps_the_4360_fix():
    assert GEAR == pytest.approx(OLD_GEAR * SCALE, rel=1e-12)
    # min_duty остаётся для отката на duty; в speed драйвер его не применяет.
    assert float(HW["min_duty"]) == pytest.approx(0.05)


def test_max_rps_is_the_measured_duty_slope():
    """max_rps каждого колеса лежит внутри замеров наклона на полу и на кирпичах (±10 % — дело регулятора)."""
    for name, jp in JOINTS.items():
        erpm_at_full_duty = float(jp["max_rps"]) * int(jp["poles"]) // 2 * 60
        low = min(SLOPE_ERPM_PER_DUTY[name]) * 0.9
        high = max(SLOPE_ERPM_PER_DUTY[name]) * 1.1
        assert low <= erpm_at_full_duty <= high, (name, erpm_at_full_duty)


@pytest.mark.parametrize("wheel_m_s", sorted(PROBE_DUTY))
def test_feedforward_matches_the_bricks_probe(wheel_m_s):
    """Проба 17:04Z: исправным колёсам регулятор добавил к прямой связи меньше 4 % — калибровка верна."""
    max_rps = float(JOINTS["left_front_wheel_joint"]["max_rps"])
    expected = feedforward_duty(wheel_m_s, max_rps, 41.0)
    for measured in PROBE_DUTY[wheel_m_s]:
        assert measured / expected == pytest.approx(1.0, abs=0.04), (wheel_m_s, measured, expected)


def test_state_scale_is_one_over_1_326():
    poles = int(JOINTS["right_front_wheel_joint"]["poles"])
    for erpm in (100.0, 1484.3, 5000.0):
        assert state_rpm(erpm, poles, GEAR) / state_rpm(erpm, poles, OLD_GEAR) == pytest.approx(1 / SCALE)


@pytest.mark.parametrize("cmd_m_s,driver_rpm_old,tacho_rpm", MEASURED)
def test_measured_points_match_tachometer_after_fix(cmd_m_s, driver_rpm_old, tacho_rpm):
    poles = int(JOINTS["right_front_wheel_joint"]["poles"])
    erpm = erpm_from_state_rpm(driver_rpm_old, poles, OLD_GEAR)  # что прислал VESC
    new_rpm = state_rpm(erpm, poles, GEAR)
    # До правки драйвер завышал на 32–33 %; после — расхождение с тахометром < 1 %.
    assert abs(new_rpm / tacho_rpm - 1.0) < 0.01, (cmd_m_s, new_rpm, tacho_rpm)


def test_point_0_6_m_s_gives_about_34_rpm():
    erpm = erpm_from_state_rpm(45.6, 30, OLD_GEAR)
    assert state_rpm(erpm, 30, GEAR) == pytest.approx(34.39, abs=0.01)
