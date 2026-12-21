"""Параметры diff_drive_controller — только те, что объявляет версия Lyrical (ros2_controllers 6.11.1, #6302).

Неизвестный ключ в yaml контроллер молча игнорирует: он объявляет параметры через generate_parameter_library, а
лишние override-ы никто не читает. На переходе с Humble так умерли ``has_velocity_limits``/``has_acceleration_limits``/
``has_jerk_limits`` (ros2_controllers #1315: незаданный предел — NaN — выключен), ``min_acceleration`` (торможение —
``max_deceleration``), ``publish_rate`` (#2259), ``wheels_per_side`` (#958). Поведение при этом совпало с Humble
случайно: ограничитель control_toolbox 6.5 при незаданном торможении берёт разгон симметрично. А ``max_jerk: 0.0`` при
``has_jerk_limits: false`` (bringup-конфиг) из «выключено» стал пределом рывка 0 — разгон с места запрещён.

Страж: ключи наших файлов — из списка версии; рывок не ноль; разгон и торможение шасси по модулю равны, как на Humble
(проверено портом ``RateLimiter::set_params``/``limit_first_derivative`` из
https://github.com/ros-controls/control_toolbox/blob/6.5.0/control_toolbox/include/control_toolbox/rate_limiter.hpp).
"""

import math
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
ROBOT = ROOT / "docker/main/config/controllers/controller_manager.yaml"  # служба ros2-control на роботе
BRINGUP = ROOT / "docker/main/config/vesc_nexus/robot_controller.yaml"  # rob_box_bringup/rob_box_control.launch.py
SIM_DRIVE = ROOT / "src/rob_box_sim/config/sim_drive.yaml"  # сим поверх ROBOT

# https://github.com/ros-controls/ros2_controllers/blob/6.11.1/diff_drive_controller/src/diff_drive_controller_parameter.yaml
_AXIS = (
    "max_velocity",
    "min_velocity",
    "max_acceleration",
    "max_deceleration",
    "max_acceleration_reverse",
    "max_deceleration_reverse",
    "max_jerk",
    "min_jerk",
)
DIFF_DRIVE_6_11 = {
    "left_wheel_names",
    "right_wheel_names",
    "wheel_separation",
    "wheel_radius",
    "wheel_separation_multiplier",
    "left_wheel_radius_multiplier",
    "right_wheel_radius_multiplier",
    "tf_frame_prefix_enable",
    "tf_frame_prefix",
    "odom_frame_id",
    "base_frame_id",
    "pose_covariance_diagonal",
    "twist_covariance_diagonal",
    "open_loop",
    "position_feedback",
    "enable_odom_tf",
    "cmd_vel_timeout",
    "publish_limited_velocity",
    "velocity_rolling_window_size",
    *(f"linear.x.{name}" for name in _AXIS),
    *(f"angular.z.{name}" for name in _AXIS),
}
# Параметры любого контроллера (controller_interface 6.14, ros2_control #3782).
CONTROLLER_6_14 = {"update_rate", "is_async", "thread_priority", "type"}


def _flat(params: dict, prefix: str = "") -> dict:
    """``linear: x: max_velocity`` и плоский ``linear.x.max_velocity`` — один и тот же параметр."""
    flat = {}
    for key, value in params.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            flat.update(_flat(value, f"{name}."))
        else:
            flat[name] = value
    return flat


def _diff_drive(path: Path) -> dict:
    return _flat(yaml.safe_load(path.read_text(encoding="utf-8"))["diff_drive_controller"]["ros__parameters"])


@pytest.mark.parametrize("path", [ROBOT, BRINGUP, SIM_DRIVE], ids=["robot", "bringup", "sim"])
def test_only_parameters_the_lyrical_controller_declares(path: Path) -> None:
    unknown = sorted(set(_diff_drive(path)) - DIFF_DRIVE_6_11 - CONTROLLER_6_14)
    assert not unknown, f"{path.relative_to(ROOT)}: diff_drive_controller 6.11 молча проигнорирует {unknown}"


@pytest.mark.parametrize("path", [ROBOT, BRINGUP], ids=["robot", "bringup"])
def test_jerk_limit_is_not_zero(path: Path) -> None:
    """Ноль — не «выключено», а предел: ``RateLimiter`` выключает только NaN."""
    params = _diff_drive(path)
    zero = [name for name, value in params.items() if name.endswith("jerk") and float(value) == 0.0]
    assert not zero, f"{path.relative_to(ROOT)}: {zero} = 0 запрещает разгон с места"


def _rate_limiter(params: dict, axis: str) -> dict:
    """Порт ``RateLimiter::set_params`` (первая производная): параметры diff_drive -> пределы по знаку скорости."""
    nan = float("nan")
    get = lambda name: float(params.get(f"{axis}.{name}", nan))  # noqa: E731
    max_pos = get("max_acceleration")  # max_first_derivative_pos
    min_neg = get("max_acceleration_reverse")  # min_first_derivative_neg
    min_pos = get("max_deceleration")  # min_first_derivative_pos
    max_neg = get("max_deceleration_reverse")  # max_first_derivative_neg
    assert not math.isnan(max_pos), f"{axis}: без max_acceleration ограничитель разгона выключен"
    if math.isnan(min_neg):
        min_neg = -max_pos
    if math.isnan(max_neg):
        max_neg = max_pos
    if math.isnan(min_pos):
        min_pos = min_neg
    # limit_first_derivative: v0 > 0 — [min_pos, max_pos], v0 < 0 — [min_neg, max_neg], v0 == 0 — [min_neg, max_pos].
    return {"forward": (min_pos, max_pos), "reverse": (min_neg, max_neg), "rest": (min_neg, max_pos)}


@pytest.mark.parametrize("axis", ["linear.x", "angular.z"])
def test_chassis_accelerates_and_brakes_alike_as_on_humble(axis: str) -> None:
    """На Humble: ``min_acceleration = -max_acceleration`` — тот же предел в обе стороны при любом знаке скорости."""
    params = _diff_drive(ROBOT)
    limit = float(params[f"{axis}.max_acceleration"])
    assert float(params[f"{axis}.max_deceleration"]) == -limit, "торможение задано явно и равно разгону"
    for sign, bounds in _rate_limiter(params, axis).items():
        assert bounds == (-limit, limit), (sign, bounds)
