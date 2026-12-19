"""Дерево NavigateToPose не пересчитывает годный путь каждую секунду.

HIL Depot 16.11 (#4682): у стены x≈−3.5 план раз в секунду менял обход
(север / юг), робот метался и не доезжал M4, R3, R4. Плагин проверки пути
уже подключён (Humble — IsPathValid, Nav2 1.5 — ValidatePath, #6302). Контракт — дерево Humble
navigate_w_recovery_and_replanning_only_if_path_becomes_invalid:
новый план только если цель обновилась или текущий путь не годен.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from nav2_bt_plugins import loaded_bt_plugins

REPO = Path(__file__).resolve().parents[3]
PARAMS = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
TREE = (
    REPO
    / "docker"
    / "main"
    / "config"
    / "nav2"
    / "behavior_trees"
    / "navigate_to_pose_w_replanning.xml"
)


def _root() -> ET.Element:
    return ET.parse(TREE).getroot()


def test_params_load_this_tree_and_the_path_check_plugin():
    doc = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    bt = doc["bt_navigator"]["ros__parameters"]
    assert bt["default_nav_to_pose_bt_xml"].endswith(
        "navigate_to_pose_w_replanning.xml"
    )
    assert "validate_path_action_bt_node" in loaded_bt_plugins(bt)


def test_compute_path_runs_only_when_goal_changed_or_path_invalid():
    rate = _root().find(".//RateController")
    assert rate is not None
    recovery = rate.find("RecoveryNode")
    assert recovery is not None and recovery.get("name") == "ComputePathToPose"
    fallback = recovery.find("Fallback")
    assert (
        fallback is not None
    ), "годный путь не должен попадать сразу в ComputePathToPose"
    gate = fallback.find("ReactiveSequence")
    assert gate is not None
    inverter = gate.find("Inverter")
    assert inverter is not None and inverter.find("GlobalUpdatedGoal") is not None
    valid = gate.find("ValidatePath")
    assert valid is not None and valid.get("path") == "{path}"
    compute = fallback.find("ComputePathToPose")
    assert compute is not None
    assert compute.get("goal") == "{goal}" and compute.get("path") == "{path}"
    assert recovery.find("ComputePathToPose") is None


def test_follow_path_retry_gets_a_fresh_path_from_the_robot():
    """Перед повтором FollowPath путь считается заново (#5292).

    Годный путь в обычной езде не пересчитывается (тест выше), но после срыва FollowPath
    прежний путь начинается у точки старта, а DWB 1.1.20 ищет начало отрезка только в
    первых ``prune_distance`` метрах пути и не дальше порога от робота
    (``test_dwb_plan_window.window``). Робот уехал дальше — отрезок пуст, повтор обречён.
    """
    follow = _root().find(".//PipelineSequence[@name='NavigateWithReplanning']/RecoveryNode[@name='FollowPath']")
    assert follow is not None and follow.get("number_of_retries") == "1"
    assert [child.tag for child in follow] == ["Sequence", "Sequence"]
    attempt, recover = list(follow)
    assert attempt.get("name") == "TurnThenFollow" and recover.get("name") == "ClearThenReplan"
    assert [child.tag for child in recover] == ["ClearEntireCostmap", "ComputePathToPose"]
    clear = recover.find("ClearEntireCostmap")
    assert clear.get("service_name") == "local_costmap/clear_entirely_local_costmap"
    compute = recover.find("ComputePathToPose")
    # Тот же ключ доски, что читает FollowPath, и тот же планировщик, что в основной ветке.
    main = _root().find(".//RateController//ComputePathToPose")
    assert compute.attrib == main.attrib
    assert attempt.find("FollowPath").get("path") == compute.get("path") == "{path}"


def test_old_path_far_behind_gives_dwb_an_empty_window():
    """Правило DWB, из-за которого повтор со старым путём обречён: длинный путь, робот у его конца."""
    from test_dwb_plan_window import window  # копия transformGlobalPlan 1.1.20

    doc = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    follow = doc["controller_server"]["ros__parameters"]["FollowPath"]
    local = doc["local_costmap"]["local_costmap"]["ros__parameters"]
    prune = follow.get("prune_distance", 2.0)
    forward = follow.get("forward_prune_distance", 2.0)
    half = max(local["width"], local["height"]) / 2.0
    path = [(index * 0.05, 0.0) for index in range(26 * 20 + 1)]  # 26 м по прямой, шаг 5 см
    # Робот в начале пути и в паре метров от него — отрезок есть.
    for x in (0.0, 0.5, prune + min(half, prune) - 0.1):
        begin, end = window(path, (x, 0.1), prune, forward, half)
        assert end > begin, x
    # Робот на 25-м метре (HIL 08.12, цель stairs): в первых prune метрах пути нет точки ближе порога.
    begin, end = window(path, (25.0, 0.4), prune, forward, half)
    assert begin == end, "DWB нашёл бы место на старом пути — тогда правка дерева не нужна"
    # Свежий путь от робота — отрезок есть.
    fresh = [(25.0 + index * 0.05, 0.4) for index in range(40)]
    begin, end = window(fresh, (25.0, 0.4), prune, forward, half)
    assert end - begin >= 20


def test_stuck_recovery_stays():
    recovery = _root().find("BehaviorTree/RecoveryNode")
    # С 13.12.2026 внешние восстановления — лестница из трёх RecoveryNode по одному повтору (#5570): на цель
    # отъезд, Spin, отъезд, Wait, отъезд, Spin, отъезд (tests/unit/docker/test_recovery_order.py).
    assert recovery is not None and recovery.get("number_of_retries") == "1"
    assert recovery.find(".//FollowPath") is not None
    # Прогон 18:47Z: Script (BT.CPP v4) Humble не грузит. Отъезд — штатный
    # узел BackUp v3, без Script и без if (Gate 2 21.11, R1 проход B).
    assert recovery.find(".//Script") is None
    assert recovery.find(".//RecoveryNode[@name='NavigateElseEscape']/ReactiveFallback//BackUp") is not None
    assert recovery.find("./RecoveryNode[@name='NavigateElseSpin']/ReactiveFallback/Spin") is not None
    assert recovery.find("./ReactiveFallback/Wait") is not None
    # Круга нет: порядок восстановлений не зависит от прошлой цели.
    assert recovery.find(".//RoundRobin") is None


def test_turn_spin_is_not_recovery_while_path_valid():
    """Разворот до курса не считает recovery при годном пути (#4682).

    Humble Spin default is_recovery=true → on_tick increment_recovery_count.
    TurnThenFollow крутится на старте Sequence и после retry FollowPath, пока
    PLAN tail ещё в цели. Счётчик recovery — только context clear / внешние
    восстановления после провала progress или ComputePath.

    С 08.12 разворот до курса шлёт узел TurnSpin (#4475): штатный Spin в Humble
    читает spin_dist один раз, в конструкторе, и угол с доски до него не доходил.
    TurnSpin счётчик восстановлений не трогает вовсе — порта is_recovery у него нет.
    """
    recovery = _root().find("BehaviorTree/RecoveryNode")
    follow = recovery.find(".//PipelineSequence/RecoveryNode[@name='FollowPath']")
    assert follow.find("Sequence[@name='TurnThenFollow']/Spin") is None
    turn_spin = follow.find("Sequence[@name='TurnThenFollow']/TurnSpin")
    assert turn_spin is not None
    assert turn_spin.get("spin_dist") == "{turn_spin_dist}"
    plugin = (REPO / "docker" / "main" / "nav2" / "would_spin_on_stall.cpp").read_text(encoding="utf-8")
    turn_spin_class = plugin[plugin.index("class TurnSpin"):plugin.index("}  // namespace rob_box")]
    assert "increment_recovery_count" not in turn_spin_class
    stuck_spin = recovery.find(".//ReactiveFallback[@name='SpinFallback']/Spin")
    assert stuck_spin is not None and stuck_spin.get("spin_dist") == "1.57"
    assert stuck_spin.get("is_recovery") in (None, "true")
