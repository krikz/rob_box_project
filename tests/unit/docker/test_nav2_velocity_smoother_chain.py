"""Сглаживатель Nav2 в цепочке команды (#5455): его пределы согласованы с контроллером, шасси и деревом.

С 11.12.2026 (решение владельца) ``velocity_smoother`` стоит между Nav2 и ``twist_mux`` и на роботе:
``controller_server`` и ``behavior_server`` → ``cmd_vel_nav`` → сглаживатель → ``cmd_vel``. Его параметры
перестали быть мёртвыми строками yaml, и у каждого появился сосед, с которым он обязан сходиться:

* пределы не ниже пределов самого DWB — иначе робот не выполняет траекторию, которую контроллер посчитал;
* пределы не выше ограничителя шасси — колёсная одометрия ``open_loop`` интегрирует команду до ограничителя,
  и команда быстрее него уводит одометрию от корпуса (стенд HIL 11.12: до 7.6° за 0.3 с без сглаживателя);
* потолки скорости не режут ни DWB, ни Spin;
* мёртвая зона ниже любой скорости, с которой Nav2 всерьёз едет: команда под ней обнуляется, и BackUp
  на 2.5 см/с при зоне 3 см/с стоял бы до своего таймаута.
"""

import re
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
MAIN = REPO / "docker" / "main"
NAV2 = yaml.safe_load((MAIN / "config" / "nav2" / "nav2_params.yaml").read_text(encoding="utf-8"))
CHASSIS = yaml.safe_load((MAIN / "config" / "controllers" / "controller_manager.yaml").read_text(encoding="utf-8"))[
    "diff_drive_controller"
]["ros__parameters"]
MUX = yaml.safe_load((MAIN / "config" / "twist_mux" / "twist_mux.yaml").read_text(encoding="utf-8"))["twist_mux"][
    "ros__parameters"
]
TREES = sorted((MAIN / "config" / "nav2" / "behavior_trees").glob("*.xml"))

SMOOTHER = NAV2["velocity_smoother"]["ros__parameters"]
DWB = NAV2["controller_server"]["ros__parameters"]["FollowPath"]
BEHAVIORS = NAV2["behavior_server"]["ros__parameters"]
LINEAR, ANGULAR = 0, 2  # оси сглаживателя: [x, y, theta]


def test_smoother_is_open_loop_and_runs_at_least_as_often_as_the_controller():
    assert SMOOTHER["feedback"] == "OPEN_LOOP"
    assert SMOOTHER["smoothing_frequency"] >= NAV2["controller_server"]["ros__parameters"]["controller_frequency"]


def test_smoother_is_started_by_the_navigation_lifecycle_manager():
    """Узел не активирован — в /cmd_vel не пишет никто, и Nav2 «едет» в пустоту."""
    assert "velocity_smoother" in NAV2["lifecycle_manager_navigation"]["ros__parameters"]["node_names"]


@pytest.mark.parametrize(
    "axis, accel_key, decel_key",
    [(LINEAR, "acc_lim_x", "decel_lim_x"), (ANGULAR, "acc_lim_theta", "decel_lim_theta")],
)
def test_smoother_is_not_stricter_than_the_controller(axis, accel_key, decel_key):
    assert SMOOTHER["max_accel"][axis] >= DWB[accel_key]
    assert abs(SMOOTHER["max_decel"][axis]) >= abs(DWB[decel_key])


@pytest.mark.parametrize("axis, chassis_axis", [(LINEAR, "linear.x"), (ANGULAR, "angular.z")])
def test_smoother_stays_within_the_chassis_limiter(axis, chassis_axis):
    # diff_drive_controller 6.x (#6302): флагов has_*_limits нет, торможение шасси — max_deceleration.
    limit = float(CHASSIS[f"{chassis_axis}.max_acceleration"])
    assert float(CHASSIS[f"{chassis_axis}.max_deceleration"]) == -limit
    assert SMOOTHER["max_accel"][axis] <= limit
    assert abs(SMOOTHER["max_decel"][axis]) <= limit


def test_smoother_signs_are_the_ones_nav2_expects():
    assert all(value >= 0.0 for value in SMOOTHER["max_accel"])
    assert all(value <= 0.0 for value in SMOOTHER["max_decel"])
    assert SMOOTHER["max_accel"][1] == 0.0 and SMOOTHER["max_decel"][1] == 0.0  # боком шасси не ходит


def test_smoother_does_not_clip_the_controller_or_spin():
    assert SMOOTHER["max_velocity"][LINEAR] >= DWB["max_vel_x"]
    assert SMOOTHER["min_velocity"][LINEAR] <= DWB["min_vel_x"]
    fastest_turn = max(DWB["max_vel_theta"], BEHAVIORS["max_rotational_vel"])
    assert SMOOTHER["max_velocity"][ANGULAR] >= fastest_turn
    assert SMOOTHER["min_velocity"][ANGULAR] <= -fastest_turn


def _backup_speeds():
    speeds = []
    for tree in TREES:
        speeds += [float(value) for value in re.findall(r'backup_speed="([0-9.]+)"', tree.read_text(encoding="utf-8"))]
    return speeds


def test_nothing_nav2_drives_with_falls_into_the_deadband():
    linear_deadband, angular_deadband = SMOOTHER["deadband_velocity"][LINEAR], SMOOTHER["deadband_velocity"][ANGULAR]
    backups = _backup_speeds()
    assert backups, "в деревьях нет BackUp со скоростью — проверка потеряла предмет"
    assert min(backups) > linear_deadband
    assert DWB["min_speed_xy"] > linear_deadband
    assert BEHAVIORS["min_rotational_vel"] > angular_deadband


def test_one_smoother_step_from_rest_is_not_swallowed_forever():
    """OPEN_LOOP копит команду до мёртвой зоны: со второго-третьего такта разгон виден на выходе."""
    step = SMOOTHER["max_accel"][LINEAR] / SMOOTHER["smoothing_frequency"]
    assert 0.0 < step and 3 * step >= SMOOTHER["deadband_velocity"][LINEAR]


def test_mux_keeps_the_navigation_input_alive_between_smoother_messages():
    period_s = 1.0 / SMOOTHER["smoothing_frequency"]
    assert MUX["topics"]["navigation"]["topic"] == "cmd_vel"
    assert MUX["topics"]["navigation"]["timeout"] >= 4 * period_s


def test_stop_from_full_speed_is_short():
    """По нулю контроллера робот встаёт быстрее, чем mux отдаёт вход (0.5 с) и чем ждёт проверка стенда (1 с)."""
    linear_s = DWB["max_vel_x"] / abs(SMOOTHER["max_decel"][LINEAR])
    path_m = DWB["max_vel_x"] ** 2 / (2.0 * abs(SMOOTHER["max_decel"][LINEAR]))
    angular_s = max(DWB["max_vel_theta"], BEHAVIORS["max_rotational_vel"]) / abs(SMOOTHER["max_decel"][ANGULAR])
    assert linear_s <= 0.3 + 1e-9 and path_m <= 0.025
    assert angular_s <= 0.6 + 1e-9


def test_robot_compose_puts_the_smoother_into_the_chain():
    compose = yaml.safe_load((MAIN / "docker-compose.yaml").read_text(encoding="utf-8"))
    environment = compose["services"]["nav2"]["environment"]
    assert "NAV2_SMOOTH_CMD_VEL=${NAV2_SMOOTH_CMD_VEL:-true}" in environment
