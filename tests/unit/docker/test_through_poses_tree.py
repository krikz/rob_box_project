"""Дерево NavigateThroughPoses восстанавливается так же, как NavigateToPose (#5620).

NavigateThroughPoses шлёт обход покрытием: полоса уходит одной целью (``scripts/hil/video/route.py``,
``run_lane``; #4560). До 15.12.2026 его внешнее восстановление было устроено как в дереве NavigateToPose до #5570:
один ``RecoveryNode`` на один повтор и ``RoundRobin`` — очистка карт, Spin, Wait. Круг помнил место между целями
(правила узлов — ``test_recovery_order.py``), и каждая полоса получала одно восстановление — то, на котором
остановилась прошлая; отъезда в дереве не было вовсе. Разворота до курса перед FollowPath (#4475), выбора
контроллера (#5444) и свежего пути перед повтором FollowPath (#5292) в нём тоже не было: дерево отстало.

Здесь держится, чтобы не отстало снова: всё дерево цели, кроме плана, совпадает с деревом NavigateToPose узел в
узел (комментарии не в счёт), а модель восстановлений из ``test_recovery_order.py`` идёт на нём той же лестницей.
Отличается только план: ``RemovePassedGoals`` и ``ComputePathThroughPoses`` раз в секунду и перед повтором
FollowPath.

На стенде это дерево до правки по этому поводу не гоняли: «до» ниже — модель по тем же правилам узлов, что
подтверждены стендом для NavigateToPose.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from nav2_bt_plugins import loaded_bt_plugins
from test_recovery_order import FAILURE, LADDER, SUCCESS, Robot

REPO = Path(__file__).resolve().parents[3]
TREES = REPO / "docker" / "main" / "config" / "nav2" / "behavior_trees"
THROUGH_TREE = TREES / "navigate_through_poses.xml"
TO_POSE_TREE = TREES / "navigate_to_pose_w_replanning.xml"
PARAMS = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"

#: Узлы BehaviorTree.CPP 3.8.7 — их фабрика знает без плагинов.
BUILTIN = {"root", "BehaviorTree", "Sequence", "Fallback", "ReactiveSequence", "ReactiveFallback", "SetBlackboard"}
#: Какая библиотека регистрирует узел дерева (Nav2 1.5 грузит свои сам, свои — из ``plugin_lib_names``, #6302).
PLUGIN_OF = {
    "RecoveryNode": "nav2_recovery_node_bt_node",
    "PipelineSequence": "nav2_pipeline_sequence_bt_node",
    "RateController": "nav2_rate_controller_bt_node",
    "RemovePassedGoals": "nav2_remove_passed_goals_action_bt_node",
    "ComputePathThroughPoses": "nav2_compute_path_through_poses_action_bt_node",
    "ClearEntireCostmap": "nav2_clear_costmap_service_bt_node",
    "WouldSpinOnStall": "rob_box_would_spin_on_stall_bt_node",
    "TurnSpin": "rob_box_would_spin_on_stall_bt_node",
    "FollowPath": "nav2_follow_path_action_bt_node",
    "GoalUpdated": "nav2_goal_updated_condition_bt_node",
    "Wait": "nav2_wait_action_bt_node",
    "BackUp": "nav2_back_up_action_bt_node",
    "DriveOnHeading": "nav2_drive_on_heading_bt_node",
    "Spin": "nav2_spin_action_bt_node",
}

#: Ветка восстановления дерева NavigateThroughPoses до 15.12.2026 (#5620): круг без отъезда, повтор один.
BRANCH_THROUGH_BEFORE = """
<ReactiveFallback name="RecoveryFallback">
  <GoalUpdated/>
  <RoundRobin name="RecoveryActions">
    <Sequence name="ClearingActions">
      <ClearEntireCostmap name="ClearLocalCostmap-Subtree"/>
      <ClearEntireCostmap name="ClearGlobalCostmap-Subtree"/>
    </Sequence>
    <Spin spin_dist="1.57"/>
    <Wait wait_duration="5"/>
  </RoundRobin>
</ReactiveFallback>
"""
RETRIES_THROUGH_BEFORE = 1


def _root(tree: Path) -> ET.Element:
    return ET.parse(tree).getroot()


def _canonical(element: ET.Element) -> tuple:
    """Узел без комментариев: тег, атрибуты, дети по порядку. Навигационная ветка — заглушка с именем."""
    if element.tag == "PipelineSequence":
        return (element.tag, element.get("name"))
    return (element.tag, tuple(sorted(element.attrib.items())), tuple(_canonical(child) for child in element))


def _follow(tree: Path) -> ET.Element:
    follow = _root(tree).find(".//PipelineSequence[@name='NavigateWithReplanning']/RecoveryNode[@name='FollowPath']")
    assert follow is not None, tree.name
    return follow


def _plan(tree: Path) -> ET.Element:
    plan = _root(tree).find(".//PipelineSequence[@name='NavigateWithReplanning']/RateController")
    assert plan is not None, tree.name
    return plan


def test_params_load_this_tree_with_every_plugin_it_uses():
    bt = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))["bt_navigator"]["ros__parameters"]
    assert bt["default_nav_through_poses_bt_xml"] == "/config/nav2/behavior_trees/" + THROUGH_TREE.name
    libraries = loaded_bt_plugins(bt)
    for tag in {element.tag for element in _root(THROUGH_TREE).iter()} - BUILTIN:
        assert tag in PLUGIN_OF, f"узел {tag}: неизвестно, какой плагин его регистрирует"
        assert PLUGIN_OF[tag] in libraries, f"узел {tag}: {PLUGIN_OF[tag]} bt_navigator не загрузит"


def test_recovery_ladder_is_the_same_as_in_navigate_to_pose():
    """Всё вокруг навигационной ветки — лестница, отъезд, Spin, Wait и прерывание новой целью — узел в узел."""
    through = _root(THROUGH_TREE).find("BehaviorTree/RecoveryNode")
    to_pose = _root(TO_POSE_TREE).find("BehaviorTree/RecoveryNode")
    assert through.get("name") == "NavigateRecovery"
    assert _canonical(through) == _canonical(to_pose)
    # Круга нет нигде: порядок восстановлений не зависит от прошлой полосы.
    assert _root(THROUGH_TREE).find(".//RoundRobin") is None


def test_turn_then_follow_is_the_same_as_in_navigate_to_pose():
    """Разворот до курса, выбор контроллера и FollowPath — те же узлы с теми же портами (#4475, #5444)."""
    through, to_pose = _follow(THROUGH_TREE), _follow(TO_POSE_TREE)
    assert through.get("number_of_retries") == to_pose.get("number_of_retries") == "1"
    assert [child.get("name") for child in through] == ["TurnThenFollow", "ClearThenReplan"]
    attempt = through.find("Sequence[@name='TurnThenFollow']")
    assert _canonical(attempt) == _canonical(to_pose.find("Sequence[@name='TurnThenFollow']"))


def test_follow_path_retry_gets_a_fresh_path_through_the_goals_left():
    """Перед повтором FollowPath: очистка local costmap, пройденные точки долой, путь от робота (#5292)."""
    recover = _follow(THROUGH_TREE).find("Sequence[@name='ClearThenReplan']")
    assert [child.tag for child in recover] == ["ClearEntireCostmap", "RemovePassedGoals", "ComputePathThroughPoses"]
    to_pose_clear = _follow(TO_POSE_TREE).find("Sequence[@name='ClearThenReplan']/ClearEntireCostmap")
    assert recover.find("ClearEntireCostmap").attrib == to_pose_clear.attrib
    # Те же точки, тот же радиус и тот же планировщик, что в плане раз в секунду, и тот же ключ пути, что у FollowPath.
    plan = _plan(THROUGH_TREE).find("RecoveryNode/ReactiveSequence")
    assert recover.find("RemovePassedGoals").attrib == plan.find("RemovePassedGoals").attrib
    assert recover.find("ComputePathThroughPoses").attrib == plan.find("ComputePathThroughPoses").attrib
    follow_path = _follow(THROUGH_TREE).find("Sequence[@name='TurnThenFollow']/FollowPath")
    assert recover.find("ComputePathThroughPoses").get("path") == follow_path.get("path") == "{path}"


def test_plan_drops_passed_goals_before_every_replan():
    """План раз в секунду через оставшиеся точки: пройденную (ближе радиуса) узел убирает до плана.

    По числу оставшихся точек ``route.run_lane`` считает пройденные точки полосы, поэтому план не переведён на
    «только если путь не годен» (#4682), как в NavigateToPose.
    """
    plan = _plan(THROUGH_TREE)
    assert plan.get("hz") == "1.0"
    recovery = plan.find("RecoveryNode")
    assert recovery.get("name") == "ComputePathThroughPoses" and recovery.get("number_of_retries") == "1"
    sequence, clear = list(recovery)
    assert sequence.tag == "ReactiveSequence"
    assert [child.tag for child in sequence] == ["RemovePassedGoals", "ComputePathThroughPoses"]
    assert clear.get("service_name") == "global_costmap/clear_entirely_global_costmap"
    remove, compute = list(sequence)
    assert remove.get("input_goals") == remove.get("output_goals") == compute.get("goals") == "{goals}"
    params = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    tolerance = params["controller_server"]["ros__parameters"]["general_goal_checker"]["xy_goal_tolerance"]
    # Радиус больше допуска цели: точку, которую goal checker принял бы, узел уже убрал.
    assert float(remove.get("radius")) > tolerance
    assert remove.get("robot_base_frame") == params["bt_navigator"]["ros__parameters"]["robot_base_frame"]
    assert compute.get("planner_id") == "GridBased"


def test_every_lane_starts_with_the_escape():
    """Девять полос, в каждой один срыв навигации: девять отъездов, Spin и Wait не запускались."""
    robot = Robot(tree=THROUGH_TREE)
    for _ in range(9):
        assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp"] * 9


def test_one_lane_walks_the_ladder_and_is_refused_on_the_eighth_failure():
    robot = Robot(tree=THROUGH_TREE)
    assert robot.goal([FAILURE] * 7 + [SUCCESS]) == SUCCESS
    assert robot.recoveries() == LADDER
    robot = Robot(tree=THROUGH_TREE)
    assert robot.goal([FAILURE] * 8) == FAILURE
    assert robot.recoveries() == LADDER


def test_tree_before_gave_each_lane_one_recovery_in_turn_and_never_drove_away():
    """Дерево до #5620 на тех же срывах: полосы по очереди получали очистку карт, Spin и Wait; отъезда нет.

    Второй срыв в полосе — отказ цели: повтор был один.
    """
    robot = Robot(BRANCH_THROUGH_BEFORE, retries=RETRIES_THROUGH_BEFORE)
    for _ in range(6):
        assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["Spin", "Wait"] * 2
    assert robot.clears() == 2 * 2
    assert "BackUp" not in robot.started and "DriveOnHeading" not in robot.started
    assert robot.goal([FAILURE, FAILURE, SUCCESS]) == FAILURE
