"""Оверлеи скорости Nav2 (``docker/main/config/nav2/speed_*.yaml``): 0.25 м/с всем поездкам (вопрос владельца
20.12.2026, #6302) и «за мной» до 0.4 при 0.25 у остальных (#6080).

Оверлей включает ``NAV2_SPEED_OVERLAY`` (``start_nav2_direct.sh``, по умолчанию пусто). Здесь — что он меняет только
ход вперёд: предел каждого DWB, разгон и торможение численно равны ему, сглаживатель на 0.05 шире самого быстрого.
Ключи есть в боевом ``nav2_params.yaml`` с тем же типом (опечатку Nav2 молча не прочтёт), ход назад и разворот не
тронуты, путь торможения короче зоны сторожа на этой скорости (#7022).
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
NAV2_CONFIG = REPO / "docker" / "main" / "config" / "nav2"
PARAMS = NAV2_CONFIG / "nav2_params.yaml"
sys.path.insert(0, str(REPO / "src" / "rob_box_teleop"))

from rob_box_teleop import proximity as px  # noqa: E402

#: Файл → предел каждого DWB, м/с.
OVERLAYS = {
    "speed_025.yaml": {"FollowPath": 0.25, "FollowPathBackUp": 0.25, "FollowPerson": 0.25},
    "speed_follow_040.yaml": {"FollowPath": 0.25, "FollowPathBackUp": 0.25, "FollowPerson": 0.4},
}

every_overlay = pytest.mark.parametrize("name", sorted(OVERLAYS))


def _load(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _leaves(tree: dict, prefix: tuple = ()) -> dict:
    out = {}
    for key, value in tree.items():
        if isinstance(value, dict):
            out.update(_leaves(value, prefix + (key,)))
        else:
            out[prefix + (key,)] = value
    return out


def test_every_speed_overlay_of_the_robot_is_checked_here():
    # speed_zones.yaml — не скорость, а маска зон (свой тест).
    assert {path.name for path in NAV2_CONFIG.glob("speed_*.yaml")} - {"speed_zones.yaml"} == set(OVERLAYS)


@every_overlay
def test_overlay_keys_exist_in_robot_params_with_the_same_type(name):
    base = _leaves(_load(PARAMS))
    for path, value in _leaves(_load(NAV2_CONFIG / name)).items():
        assert path in base, f"ключа {'.'.join(path)} нет в nav2_params.yaml — Nav2 его молча не прочтёт"
        assert type(value) is type(base[path]), path
        if isinstance(value, list):
            assert len(value) == len(base[path]) and all(isinstance(item, float) for item in value), path


@every_overlay
def test_overlay_sets_only_the_forward_speed_of_every_dwb(name):
    """Ход назад, разворот и торможение сглаживателя оверлей не трогает: этих ключей в нём нет."""
    overlay = _load(NAV2_CONFIG / name)
    assert set(overlay) == {"controller_server", "velocity_smoother"}
    # Разгон и торможение численно равны скорости — как в nav2_params.yaml (0.15 при 0.15).
    assert overlay["controller_server"]["ros__parameters"] == {
        controller: {"max_vel_x": speed, "max_speed_xy": speed, "acc_lim_x": speed, "decel_lim_x": -speed}
        for controller, speed in OVERLAYS[name].items()
    }
    base = _load(PARAMS)["controller_server"]["ros__parameters"]
    assert set(OVERLAYS[name]) == set(base["controller_plugins"])
    for controller in base["controller_plugins"]:
        block = base[controller]
        assert block["acc_lim_x"] == -block["decel_lim_x"] == block["max_vel_x"] == block["max_speed_xy"], controller


@every_overlay
def test_smoother_stays_wider_than_the_fastest_dwb_by_the_same_margin(name):
    base = _load(PARAMS)
    base_smoother = base["velocity_smoother"]["ros__parameters"]
    margin = base_smoother["max_velocity"][0] - base["controller_server"]["ros__parameters"]["FollowPath"]["max_vel_x"]
    smoother = _load(NAV2_CONFIG / name)["velocity_smoother"]["ros__parameters"]
    assert set(smoother) == {"max_velocity", "max_accel"}
    widest = max(OVERLAYS[name].values()) + margin
    assert smoother["max_velocity"][0] == pytest.approx(widest)
    assert smoother["max_accel"][0] == pytest.approx(widest)
    # Боковой и угловой потолки — как в nav2_params.yaml: разворот этим оверлеем не ускоряется.
    assert smoother["max_velocity"][1:] == base_smoother["max_velocity"][1:]
    assert smoother["max_accel"][1:] == base_smoother["max_accel"][1:]


@every_overlay
def test_dwb_brakes_shorter_than_the_zone_of_the_guard(name):
    """Перед препятствием первым встаёт Nav2, а не сторож: путь торможения DWB короче зоны стопа на этой скорости."""
    for speed in OVERLAYS[name].values():
        braking_m = speed**2 / (2 * speed)  # decel_lim_x численно равен скорости
        assert braking_m < px.forward_stop(speed, px.Thresholds())
