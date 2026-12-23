"""Разворот Nav2 на месте 0.3 рад/с — вместе с порогом сторожа от скорости (#6783, остаток #6629).

Сим 21.12.2026 на физике #6769 (ось разворота у базы, как у робота на полу), сторож в стеке, ``dead_end``: тупик
берётся 9 целей из 9 только при развороте Nav2 0.3 рад/с и пороге сторожа на развороте
``d(w) = max(0.05; 0.02 + 0.13·|w|)`` (0.059 м на 0.3). На 0.6 сторожу нужно 0.098 м, а DWB крутится у стены
с зазором 0.07–0.11 м — сторож обрывает разворот посреди. Доска KEK ``20261221T1747Z_vector6_release.md``.

Все, кто крутит корпус на месте по Nav2, — DWB (все контроллеры, у цели — ``RotateToGoal``) и ``Spin`` поведений —
держат одну скорость. Свой ``TurnSpin`` (разворот перед ``FollowPath``, до π) с ней не укладывался бы в прежние 10 с.
"""

from __future__ import annotations

import math
import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[3]
NAV2 = ROOT / "docker/main/config/nav2"
TREES = ("navigate_to_pose_w_replanning.xml", "navigate_through_poses.xml")
SPIN_RAD_S = 0.3
#: Порог сторожа на развороте при этой скорости, м (формула Сокола, #6783).
GUARD_AT_SPIN_M = max(0.05, 0.02 + 0.13 * SPIN_RAD_S)
#: Самый малый зазор DWB у стены при развороте на месте в ``dead_end`` (сим 21.12, 0.6 рад/с), м.
DWB_SPIN_CLEARANCE_M = 0.07
#: Срок штатного Spin в Nav2 1.5 по умолчанию, с (``spin`` в дереве без ``time_allowance``).
DEFAULT_SPIN_ALLOWANCE_S = 10.0


def _params() -> dict:
    return yaml.safe_load((NAV2 / "nav2_params.yaml").read_text(encoding="utf-8"))


def _turn_time(angle: float, rate: float, accel: float) -> float:
    """Время разворота на угол при трапеции скорости: разгон и торможение с ``accel``, полка ``rate``."""
    ramp = rate / accel
    return abs(angle) / rate + ramp


def test_every_in_place_turn_of_nav2_has_one_speed() -> None:
    controller = _params()["controller_server"]["ros__parameters"]
    behaviors = _params()["behavior_server"]["ros__parameters"]
    speeds = {name: controller[name]["max_vel_theta"] for name in controller["controller_plugins"]}
    assert speeds == {"FollowPath": SPIN_RAD_S, "FollowPathBackUp": SPIN_RAD_S, "FollowPerson": SPIN_RAD_S}
    assert behaviors["max_rotational_vel"] == SPIN_RAD_S
    assert behaviors["min_rotational_vel"] <= SPIN_RAD_S


def test_guard_threshold_at_this_speed_leaves_room_to_turn() -> None:
    assert GUARD_AT_SPIN_M < DWB_SPIN_CLEARANCE_M


def test_turn_spin_before_follow_path_fits_its_time_allowance() -> None:
    behaviors = _params()["behavior_server"]["ros__parameters"]
    need = _turn_time(math.pi, behaviors["max_rotational_vel"], behaviors["rotational_acc_lim"])
    assert need > DEFAULT_SPIN_ALLOWANCE_S, "при 0.3 рад/с разворот на π дольше 10 с — срок разворота нужен явно"
    for tree in TREES:
        text = (NAV2 / "behavior_trees" / tree).read_text(encoding="utf-8")
        found = re.findall(r'<Spin\b[^>]*spin_dist="\{turn_spin_dist\}"[^>]*time_allowance="([0-9.]+)"', text)
        assert found, f"{tree}: разворот до курса (Spin TurnToPath) без time_allowance — по умолчанию 10 с"
        assert all(float(value) >= need + 2.0 for value in found), (tree, found, need)


def test_recovery_spin_fits_default_allowance() -> None:
    behaviors = _params()["behavior_server"]["ros__parameters"]
    for tree in TREES:
        text = (NAV2 / "behavior_trees" / tree).read_text(encoding="utf-8")
        for match in re.finditer(r"<Spin\b([^>]*)/>", text):
            attributes = match.group(1)
            if "{turn_spin_dist}" in attributes:
                continue  # разворот до курса: угол с доски, срок — тест выше
            angle = float(re.search(r'spin_dist="([0-9.]+)"', attributes).group(1))
            allowance_match = re.search(r'time_allowance="([0-9.]+)"', attributes)
            allowance = float(allowance_match.group(1)) if allowance_match else DEFAULT_SPIN_ALLOWANCE_S
            need = _turn_time(angle, behaviors["max_rotational_vel"], behaviors["rotational_acc_lim"])
            assert need + 2.0 <= allowance, (tree, angle, need, allowance)
