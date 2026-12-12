"""Отъезд стоит первым ребёнком внешнего восстановления NavigateToPose, вместе с очисткой карт.

С 12.12.2026 отъезд — от препятствия: BackUp, а если его проверка столкновения отказала — DriveOnHeading вперёд
на те же 0.15 м; перед отъездом секунда, за которую local_costmap заполняется после очистки (#5570, вечерний стенд
HIL: 17 отказов BackUp из 17 у стены за спиной, каждый с ходом назад 1–1.6 см до первой проверки столкновения).

Здесь проверяется устройство ветки в файле дерева, а не то, что исполняется. Исполняется круг: BackUp, Spin,
Wait, снова BackUp — место в круге переживает цель, и отъезд достаётся одному восстановлению из трёх (#5570;
копия правил узлов и запись стенда HIL 12.12.2026 — ``test_recovery_round_robin.py``). До 12.12.2026 в этом
заголовке было записано, что исполняется только первый ребёнок: так прочитали прогон Gate 2 21.11 (дерево
a898292, стенд Depot, 2×10 целей), где внешний цикл сработал один раз.

BackUp — штатный узел BehaviorTree.CPP v3 (плагин ``backup`` уже в ``behavior_server``), без Script и без
``if``: Humble BT.CPP v3 узел Script не знает (прогон 18:47Z, #4797).
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
TREE = (
    REPO
    / "docker"
    / "main"
    / "config"
    / "nav2"
    / "behavior_trees"
    / "navigate_to_pose_w_replanning.xml"
)
PARAMS = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"

# Порт по умолчанию BackUpAction (Humble back_up_action.hpp). Меньше stop_m
# guard (0.20): отъезд сам не заходит за порог стопа в коридоре хода.
BACKUP_DIST_M = 0.15
BACKUP_SPEED_M_S = 0.025
# Пауза между очисткой карт и отъездом, с.
COSTMAP_REFILL_S = 1


def _recovery_actions() -> ET.Element:
    root = ET.parse(TREE).getroot()
    actions = root.find("BehaviorTree/RecoveryNode/ReactiveFallback/RoundRobin")
    assert actions is not None and actions.get("name") == "RecoveryActions"
    return actions


def test_recovery_round_robin_backs_up_before_spin():
    """Отъезд — в первом ребёнке RoundRobin, до Spin, без Script и if.

    Порядок детей — это порядок круга, а не «что исполнится»: каждое восстановление берёт следующего
    (``test_recovery_round_robin.py``).
    """
    actions = _recovery_actions()
    assert [child.tag for child in actions] == [
        "Sequence",
        "Spin",
        "Wait",
    ]
    first = actions.find("Sequence")
    assert first.get("name") == "ClearThenEscape"
    assert [child.tag for child in first] == [
        "ClearEntireCostmap",
        "ClearEntireCostmap",
        "Wait",
        "Fallback",
    ]
    local, global_map = first.findall("ClearEntireCostmap")
    assert local.get("service_name") == "local_costmap/clear_entirely_local_costmap"
    assert (
        global_map.get("service_name") == "global_costmap/clear_entirely_global_costmap"
    )

    refill = first.find("Wait")
    assert refill.get("name") == "CostmapRefills"
    assert refill.get("wait_duration") == str(COSTMAP_REFILL_S)

    escape = first.find("Fallback")
    assert escape.get("name") == "BackUpElseForward"
    assert [child.tag for child in escape] == ["BackUp", "DriveOnHeading"]
    backup = escape.find("BackUp")
    assert backup.get("backup_dist") == f"{BACKUP_DIST_M:.2f}"
    assert backup.get("backup_speed") == f"{BACKUP_SPEED_M_S:.3f}"
    # Вперёд — тем же шагом и той же скоростью, что назад: порог защиты корпуса тот же (комментарий в дереве).
    forward = escape.find("DriveOnHeading")
    assert forward.get("dist_to_travel") == f"{BACKUP_DIST_M:.2f}"
    assert forward.get("speed") == f"{BACKUP_SPEED_M_S:.3f}"
    assert float(forward.get("time_allowance")) > BACKUP_DIST_M / BACKUP_SPEED_M_S
    # Условие выбора — атрибут if или узел Script; Humble v3 Script не грузит.
    # Выбор стороны — не условием, а отказом: сзади lethal — своя проверка столкновения
    # роняет BackUp, и Fallback едет вперёд; заперто с обеих сторон — падает Sequence,
    # RoundRobin идёт к Spin.
    assert backup.get("if") is None
    assert forward.get("if") is None
    assert actions.find(".//Script") is None

    spin = actions.find("Spin")
    assert spin.get("spin_dist") == "1.57"
    assert spin.get("is_recovery") in (None, "true")
    wait = actions.find("Wait")
    assert wait.get("wait_duration") == "5"


def test_backup_plugin_is_loaded_and_checks_collision():
    """Плагин backup объявлен, а проверка столкновения — на уровне сервера.

    Humble BackUp читает simulate_ahead_time без префикса плагина
    (drive_on_heading.hpp). Ключ backup.simulate_ahead_time Nav2 не читает.
    """
    doc = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    bt = doc["bt_navigator"]["ros__parameters"]
    assert "nav2_back_up_action_bt_node" in bt["plugin_lib_names"]
    assert "nav2_drive_on_heading_bt_node" in bt["plugin_lib_names"]
    assert "nav2_wait_action_bt_node" in bt["plugin_lib_names"]

    behavior = doc["behavior_server"]["ros__parameters"]
    assert "backup" in behavior["behavior_plugins"]
    assert behavior["backup"]["plugin"] == "nav2_behaviors/BackUp"
    assert "drive_on_heading" in behavior["behavior_plugins"]
    assert behavior["drive_on_heading"]["plugin"] == "nav2_behaviors/DriveOnHeading"
    assert behavior["simulate_ahead_time"] == 2.0
    assert "simulate_ahead_time" not in behavior["backup"]
    # Spin/BackUp ищут позу в той же costmap, что и проверка столкновения.
    assert behavior["costmap_topic"] == "local_costmap/costmap_raw"
    assert behavior["global_frame"] == "odom"


def test_costmap_refills_before_the_escape_checks_for_collision():
    """Секунды паузы хватает, чтобы behavior_server получил заполненную карту после очистки.

    Очистка отдаёт пустую карту сразу (costmap_publish_on_clear.patch). Следующая, уже с препятствиями, приходит
    не позже такта обновления local_costmap плюс такт публикации; копия у behavior_server годна
    ``costmap_freshness_tolerance``. На стенде без паузы первый такт проверки столкновения пропускался
    («Costmap copy stale - skipping collision tick»), и BackUp ехал 0.6 с до отказа.
    """
    doc = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    costmap = doc["local_costmap"]["local_costmap"]["ros__parameters"]
    refill_s = 1.0 / costmap["update_frequency"] + 1.0 / costmap["publish_frequency"]
    assert refill_s < COSTMAP_REFILL_S
    behavior = doc["behavior_server"]["ros__parameters"]
    assert behavior["costmap_topic"] == "local_costmap/costmap_raw"
    assert behavior["costmap_freshness_tolerance"] < COSTMAP_REFILL_S
