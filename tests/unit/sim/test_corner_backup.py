"""Угол/тупик (#4607): впереди ближе порога защиты, сзади свободно — ``backup``, иначе ``spin``.

Порог не новый: ``corner_backup.STOP_M`` равен ``proximity.Thresholds.stop_m``
и ``coverage_plan.GUARD_STOP_M``. В дерево NavigateToPose формула не вшита:
Humble Nav2 1.1.20 / BehaviorTree.CPP v3 не знает узел Script (прогон 18:47Z),
зазоры в дерево не приходят. Отъезд — штатный BackUp на первой ступени
лестницы восстановлений: с него начинает каждая цель, Spin и Wait стоят
между отъездами (#5570, ``tests/unit/docker/test_recovery_order.py``).
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from rob_box_sim.corner_backup import BACKUP, SPIN, STOP_M, corner_escape
from rob_box_sim.coverage_plan import GUARD_STOP_M

REPO = Path(__file__).resolve().parents[3]
BT_DIR = REPO / "docker/main/config/nav2/behavior_trees"
TREE = BT_DIR / "navigate_to_pose_w_replanning.xml"
THROUGH = BT_DIR / "navigate_through_poses.xml"
PARAMS = REPO / "docker/main/config/nav2/nav2_params.yaml"


def test_stop_m_is_the_existing_proximity_threshold_not_a_new_corner_constant():
    import sys

    sys.path.insert(0, str(REPO / "src/rob_box_teleop"))
    from rob_box_teleop.proximity import Thresholds

    assert STOP_M == Thresholds().stop_m == GUARD_STOP_M == 0.20


def test_corner_with_wall_ahead_and_clear_behind_backs_up_not_spin():
    assert corner_escape(ahead_m=0.19, behind_m=1.0) == BACKUP
    assert corner_escape(ahead_m=0.0, behind_m=STOP_M) == BACKUP
    assert corner_escape(ahead_m=-0.01, behind_m=2.0) == BACKUP


def test_open_floor_and_rear_dead_end_still_spin():
    assert corner_escape(ahead_m=STOP_M, behind_m=1.0) == SPIN
    assert corner_escape(ahead_m=1.0, behind_m=1.0) == SPIN
    assert corner_escape(ahead_m=0.05, behind_m=0.05) == SPIN
    assert corner_escape(ahead_m=0.05, behind_m=STOP_M - 0.01) == SPIN


def test_missing_range_does_not_invent_a_backup():
    assert corner_escape(ahead_m=float("nan"), behind_m=1.0) == SPIN
    assert corner_escape(ahead_m=0.05, behind_m=float("nan")) == SPIN
    assert corner_escape(ahead_m=None, behind_m=1.0) == SPIN  # type: ignore[arg-type]


def _loaded_bt_paths() -> list[Path]:
    """Деревья, которые bt_navigator реально грузит (default_*_bt_xml)."""
    bt = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))["bt_navigator"][
        "ros__parameters"
    ]
    loaded = []
    for key, path in (
        ("default_nav_to_pose_bt_xml", TREE),
        ("default_nav_through_poses_bt_xml", THROUGH),
    ):
        assert bt[key].endswith(path.name)
        loaded.append(path)
    return loaded


def test_loaded_behavior_trees_have_no_script_node():
    """Humble не знает Script. Узел под другим именем тоже не оставляем."""
    for path in _loaded_bt_paths():
        root = ET.parse(path).getroot()
        tags = {el.tag for el in root.iter()}
        assert "Script" not in tags, path.name
        assert not any(tag.lower() == "script" for tag in tags), path.name
        text = path.read_text(encoding="utf-8")
        assert "<Script" not in text and "bt_script" not in text


def test_navigate_recovery_backs_up_unconditionally_not_by_script():
    """Отъезд — штатный BackUp v3 на первой ступени, не Script и не ``if``.

    Прогон 18:47Z убрал Script: Humble BT.CPP v3 его не грузит. Раунд 3
    Gate 2 (21.11, дерево a898292): «Running backup» = 0 и
    «Running spin 1.57» = 0 — BackUp стоял после ребёнка с очисткой карт,
    а внешний цикл за прогон сработал один раз, и до него дело не дошло.
    Теперь он внутри первого Sequence: сзади lethal своя проверка
    столкновения роняет BackUp, и тем же восстановлением идёт ход вперёд
    (BackUpElseForward, #5570, стенд 12.12.2026); заперто с обеих сторон —
    падает Sequence, ступень отказывает, и ход переходит к Spin. С отъезда
    начинает каждая цель: восстановления — лестница, а не круг (#5570).
    Формула ``corner_escape`` по-прежнему в дерево не вшита — зазоры в
    него не приходят.
    """
    recovery = ET.parse(TREE).getroot().find("BehaviorTree/RecoveryNode")
    assert recovery is not None
    assert recovery.find(".//RoundRobin") is None
    # Ступени снаружи внутрь: Wait, Spin, отъезд. Исполняются изнутри наружу.
    wait_step, spin_step, escape_step = recovery, recovery[0], recovery[0][0]
    assert [step.get("name") for step in (wait_step, spin_step, escape_step)] == [
        "NavigateRecovery",
        "NavigateElseSpin",
        "NavigateElseEscape",
    ]
    assert escape_step[0].tag == "PipelineSequence"
    first = escape_step.find("ReactiveFallback/Sequence")
    assert first is not None and first.get("name") == "ClearThenEscape"
    backup = first.find("Fallback/BackUp")
    assert backup is not None and backup.get("if") is None
    assert list(backup) == []
    spin = spin_step.find("ReactiveFallback/Spin")
    assert spin is not None and spin.get("spin_dist") == "1.57"
    assert spin.get("if") is None
    assert list(spin) == []
    assert wait_step.find("ReactiveFallback/Wait") is not None
    # Fallback есть только внутри отъезда: выбор «назад или вперёд» по отказу, не между восстановлениями.
    slots = [step.find("ReactiveFallback") for step in (escape_step, spin_step, wait_step)]
    assert [node.get("name") for slot in slots for node in slot.iter("Fallback")] == ["BackUpElseForward"]
    assert [child.tag for child in first.find("Fallback")] == ["BackUp", "DriveOnHeading"]
    assert recovery.find(".//Script") is None


def test_backup_stop_m_stays_the_proximity_threshold():
    """Порог формулы не выдуман и не сдвинут. В дерево он не вшит."""
    bt = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))["bt_navigator"][
        "ros__parameters"
    ]
    assert float(bt["backup_stop_m"]) == STOP_M
    # Nav2 1.5 (#6302) грузит nav2_back_up_action_bt_node сам; повтор в plugin_lib_names роняет bt_navigator.
    assert "nav2_back_up_action_bt_node" not in bt["plugin_lib_names"]
    body = "".join(el.text or "" for el in ET.parse(TREE).getroot().iter())
    assert "corner_escape" not in body


@pytest.mark.parametrize(
    "ahead,behind,want",
    [
        (0.199, 0.20, BACKUP),
        (0.20, 0.20, SPIN),
        (0.10, float("inf"), BACKUP),
    ],
)
def test_threshold_is_strictly_closer_than_stop_m(ahead, behind, want):
    assert corner_escape(ahead, behind) == want
