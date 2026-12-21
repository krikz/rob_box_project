"""Оверлей скорости 0.25 м/с (``docker/main/config/nav2/speed_025.yaml``; вопрос владельца 20.12.2026, #6302).

Оверлей включает ``NAV2_SPEED_OVERLAY`` (``start_nav2_direct.sh``, по умолчанию пусто). Здесь — что он меняет ровно то,
что мерили в A/B сима 20.12 (оба DWB одинаково, разгон и торможение пропорционально скорости, сглаживатель на 0.05
шире), и ничего больше: ключи есть в боевом ``nav2_params.yaml`` с тем же типом (опечатку Nav2 молча не прочтёт),
ход назад и разворот не тронуты, скорость — в пределах, где защита успевает (счёт Мотора 20.12: ~0.33 м/с).
"""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
NAV2_CONFIG = REPO / "docker" / "main" / "config" / "nav2"
OVERLAY = NAV2_CONFIG / "speed_025.yaml"
PARAMS = NAV2_CONFIG / "nav2_params.yaml"

SPEED = 0.25
#: Линейный стоп защиты укладывается в стоп-зону 0.20 м с запасом 5 см до ~0.33 м/с (Мотор, доска 20.12 19:03Z).
GUARD_SPEED_LIMIT = 0.33
CONTROLLERS = ("FollowPath", "FollowPathBackUp")
DWB_KEYS = {"max_vel_x", "max_speed_xy", "acc_lim_x", "decel_lim_x"}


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


def test_overlay_keys_exist_in_robot_params_with_the_same_type():
    base = _leaves(_load(PARAMS))
    for path, value in _leaves(_load(OVERLAY)).items():
        assert path in base, f"ключа {'.'.join(path)} нет в nav2_params.yaml — Nav2 его молча не прочтёт"
        assert type(value) is type(base[path]), path
        if isinstance(value, list):
            assert len(value) == len(base[path]) and all(isinstance(item, float) for item in value), path


def test_overlay_changes_only_forward_speed_of_both_dwb_and_the_smoother():
    overlay = _load(OVERLAY)
    assert set(overlay) == {"controller_server", "velocity_smoother"}
    controllers = overlay["controller_server"]["ros__parameters"]
    assert set(controllers) == set(CONTROLLERS)
    for name in CONTROLLERS:
        assert set(controllers[name]) == DWB_KEYS, name
    assert set(overlay["velocity_smoother"]["ros__parameters"]) == {"max_velocity", "max_accel"}


def test_both_dwb_blocks_are_equal_and_proportional():
    controllers = _load(OVERLAY)["controller_server"]["ros__parameters"]
    assert controllers["FollowPath"] == controllers["FollowPathBackUp"]
    block = controllers["FollowPath"]
    assert block["max_vel_x"] == block["max_speed_xy"] == pytest.approx(SPEED)
    # Как в nav2_params.yaml: разгон и торможение численно равны скорости (0.15 при 0.15).
    base = _load(PARAMS)["controller_server"]["ros__parameters"]["FollowPath"]
    assert base["acc_lim_x"] == pytest.approx(base["max_vel_x"])
    assert base["decel_lim_x"] == pytest.approx(-base["max_vel_x"])
    assert block["acc_lim_x"] == pytest.approx(SPEED)
    assert block["decel_lim_x"] == pytest.approx(-SPEED)


def test_smoother_stays_wider_than_dwb_by_the_same_margin():
    base = _load(PARAMS)
    base_smoother = base["velocity_smoother"]["ros__parameters"]
    base_dwb = base["controller_server"]["ros__parameters"]["FollowPath"]
    base_margin = base_smoother["max_velocity"][0] - base_dwb["max_vel_x"]
    smoother = _load(OVERLAY)["velocity_smoother"]["ros__parameters"]
    assert smoother["max_velocity"][0] == pytest.approx(SPEED + base_margin)
    assert smoother["max_accel"][0] == pytest.approx(SPEED + base_margin)
    # Боковой и угловой потолки — как в nav2_params.yaml: разворот этим оверлеем не ускоряется.
    assert smoother["max_velocity"][1:] == base_smoother["max_velocity"][1:]
    assert smoother["max_accel"][1:] == base_smoother["max_accel"][1:]


def test_reverse_turn_and_braking_of_the_smoother_are_untouched():
    leaves = {".".join(path) for path in _leaves(_load(OVERLAY))}
    for name in CONTROLLERS:
        for key in ("min_vel_x", "max_vel_theta", "acc_lim_theta", "decel_lim_theta"):
            assert f"controller_server.ros__parameters.{name}.{key}" not in leaves
    assert "velocity_smoother.ros__parameters.max_decel" not in leaves
    assert "velocity_smoother.ros__parameters.min_velocity" not in leaves


def test_speed_is_within_what_the_guard_stops_in_time():
    assert SPEED < GUARD_SPEED_LIMIT
    # DWB тормозит с 0.25 за v²/(2·decel) = 0.125 м — короче стоп-зоны защиты 0.20 м.
    block = _load(OVERLAY)["controller_server"]["ros__parameters"]["FollowPath"]
    braking_m = block["max_vel_x"] ** 2 / (2 * -block["decel_lim_x"])
    assert braking_m == pytest.approx(0.125) and braking_m < 0.20
