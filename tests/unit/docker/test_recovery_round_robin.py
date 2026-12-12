"""Какие восстановления дерево навигации исполняет на самом деле (#5570).

Внешнее восстановление NavigateToPose — ``RoundRobin`` из трёх детей: очистка карт и BackUp, Spin на 90°, Wait.
До 12.12.2026 в дереве, руководстве и тестах было записано, что исполняется только первый («каждый внешний цикл
физически отъезжает»). Журналы стенда HIL 12.12.2026 показали круг: BackUp, Spin, Wait, снова BackUp — и место в
круге переживает цель.

Здесь копия правил узлов управления, по которым ходит ветка восстановления, и прогон на ней того, что записано
на стенде. Источники правил:

* ``RecoveryNode`` и ``RoundRobin`` — ``nav2_behavior_tree/plugins/control`` на коммите Nav2, закреплённом в
  образе (``a0970867``, 1.1.20);
* ``Sequence``, ``Fallback``, ``ReactiveFallback`` и ``ControlNode::haltChild`` — BehaviorTree.CPP 3.8.7 (версия
  пакета ``ros-humble-behaviortree-cpp-v3`` в образе ``nav2``, сверено 12.12.2026).

Суть в двух местах. ``RoundRobin`` на успехе ребёнка сам сдвигает номер на следующего и возвращает SUCCESS;
обнуляет номер только его ``halt()``. А ``haltChild`` останавливает ребёнка, только если тот RUNNING: к моменту,
когда ``RecoveryNode`` зовёт его после удачного восстановления, ветка уже SUCCESS, и до ``RoundRobin::halt()``
дело не доходит. Дерево в ``bt_navigator`` одно на все цели.

Навигационная ветка (план, разворот, FollowPath со своим повтором) здесь подставная: тест про то, что следует
за её отказом. Ветка восстановления строится из файла дерева — поменяют её устройство, поменяется и прогон.

С 12.12.2026 (вечерний стенд HIL, #5570) отъезд в первом ребёнке — от препятствия: BackUp, а если его проверка
столкновения отказала — DriveOnHeading вперёд. Прежняя ветка (только BackUp) лежит здесь строкой ``BRANCH_BEFORE``:
на ней воспроизводится запись того стенда, где корпус восемь минут стоял задним углом у стены.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
TREE = REPO / "docker" / "main" / "config" / "nav2" / "behavior_trees" / "navigate_to_pose_w_replanning.xml"

IDLE, RUNNING, SUCCESS, FAILURE = "IDLE", "RUNNING", "SUCCESS", "FAILURE"


class Node:
    """Узел дерева: ``execute_tick`` запоминает исход, ``halt`` возвращает в IDLE."""

    def __init__(self, name: str, children: list["Node"] | None = None) -> None:
        self.name = name
        self.children = children or []
        self.status = IDLE

    def execute_tick(self) -> str:
        self.status = self.tick()
        return self.status

    def tick(self) -> str:
        raise NotImplementedError

    def halt(self) -> None:
        self.status = IDLE


class Control(Node):
    """``BT::ControlNode`` 3.8.7: останавливает только детей в RUNNING, статус сбрасывает всем."""

    def halt_child(self, index: int) -> None:
        child = self.children[index]
        if child.status == RUNNING:
            child.halt()
        child.status = IDLE

    def reset_children(self) -> None:
        for index in range(len(self.children)):
            self.halt_child(index)

    def halt(self) -> None:
        self.reset_children()
        self.status = IDLE


class Sequence(Control):
    def __init__(self, name, children):
        super().__init__(name, children)
        self.index = 0

    def tick(self) -> str:
        while self.index < len(self.children):
            status = self.children[self.index].execute_tick()
            if status == RUNNING:
                return RUNNING
            if status == FAILURE:
                self.reset_children()
                self.index = 0
                return FAILURE
            self.index += 1
        self.reset_children()
        self.index = 0
        return SUCCESS

    def halt(self) -> None:
        self.index = 0
        super().halt()


class Fallback(Control):
    def __init__(self, name, children):
        super().__init__(name, children)
        self.index = 0

    def tick(self) -> str:
        while self.index < len(self.children):
            status = self.children[self.index].execute_tick()
            if status == RUNNING:
                return RUNNING
            if status == SUCCESS:
                self.reset_children()
                self.index = 0
                return SUCCESS
            self.index += 1
        self.reset_children()
        self.index = 0
        return FAILURE

    def halt(self) -> None:
        self.index = 0
        super().halt()


class ReactiveFallback(Control):
    def tick(self) -> str:
        failures = 0
        for index, child in enumerate(self.children):
            status = child.execute_tick()
            if status == RUNNING:
                for other in range(len(self.children)):
                    if other != index:
                        self.halt_child(other)
                return RUNNING
            if status == SUCCESS:
                self.reset_children()
                return SUCCESS
            failures += 1
        self.reset_children()
        return FAILURE


class RoundRobin(Control):
    """``nav2_behavior_tree::RoundRobinNode``: номер ребёнка — поле узла, обнуляет его только ``halt``."""

    def __init__(self, name, children):
        super().__init__(name, children)
        self.index = 0
        self.failed = 0

    def tick(self) -> str:
        while self.failed < len(self.children):
            status = self.children[self.index].execute_tick()
            if status == RUNNING:
                return RUNNING
            self.index = (self.index + 1) % len(self.children)
            if status == SUCCESS:
                self.failed = 0
                self.reset_children()
                return SUCCESS
            self.failed += 1
        self.halt()
        return FAILURE

    def halt(self) -> None:
        super().halt()
        self.index = 0
        self.failed = 0


class RecoveryNode(Control):
    """``nav2_behavior_tree::RecoveryNode``: первый ребёнок — дело, второй — восстановление."""

    def __init__(self, name, children, retries: int):
        super().__init__(name, children)
        self.retries = retries
        self.retry_count = 0
        self.index = 0

    def tick(self) -> str:
        while self.index < 2 and self.retry_count <= self.retries:
            status = self.children[self.index].execute_tick()
            if status == RUNNING:
                return RUNNING
            if self.index == 0:
                if status == SUCCESS:
                    self.halt()
                    return SUCCESS
                if self.retry_count >= self.retries:
                    self.halt()
                    return FAILURE
                self.halt_child(0)
                self.index = 1
            elif status == SUCCESS:
                self.halt_child(1)
                self.retry_count += 1
                self.index = 0
            else:
                self.halt()
                return FAILURE
        self.halt()
        return FAILURE

    def halt(self) -> None:
        super().halt()
        self.retry_count = 0
        self.index = 0


class Action(Node):
    """Действие: первый такт — RUNNING (запрос ушёл серверу), второй — исход. Исходы по очереди из ``results``."""

    def __init__(self, name: str, started: list[str], results: dict[str, list[str]]) -> None:
        super().__init__(name)
        self._started = started
        self._results = results

    def tick(self) -> str:
        if self.status != RUNNING:
            self._started.append(self.name)
            return RUNNING
        queue = self._results.get(self.name)
        return queue.pop(0) if queue else SUCCESS


class NoNewGoal(Node):
    """``GoalUpdated`` без новой цели."""

    def tick(self) -> str:
        return FAILURE


CONTROLS = {"Sequence": Sequence, "Fallback": Fallback, "ReactiveFallback": ReactiveFallback, "RoundRobin": RoundRobin}
ACTIONS = {"ClearEntireCostmap", "BackUp", "DriveOnHeading", "Spin", "Wait"}
#: Действия, которые двигают корпус или ждут вместо езды: то, что видно в журнале behavior_server как восстановление.
RECOVERIES = {"BackUp", "DriveOnHeading", "Spin", "Wait"}

#: Ветка восстановления до 12.12.2026, вечер: отъезд только назад.
BRANCH_BEFORE = """
<ReactiveFallback name="RecoveryFallback">
  <GoalUpdated/>
  <RoundRobin name="RecoveryActions">
    <Sequence name="ClearThenBackUp">
      <ClearEntireCostmap name="ClearLocalCostmap-Subtree"/>
      <ClearEntireCostmap name="ClearGlobalCostmap-Subtree"/>
      <BackUp backup_dist="0.15" backup_speed="0.025"/>
    </Sequence>
    <Spin spin_dist="1.57"/>
    <Wait wait_duration="5"/>
  </RoundRobin>
</ReactiveFallback>
"""


class Robot:
    """Дерево цели с подставной навигацией и настоящей (по файлу) веткой восстановления."""

    def __init__(self, recovery_branch: str | None = None) -> None:
        self.started: list[str] = []
        self.results: dict[str, list[str]] = {}
        outer = ET.parse(TREE).getroot().find("BehaviorTree/RecoveryNode")
        assert outer is not None and outer.get("name") == "NavigateRecovery"
        navigation, recovery = list(outer)
        assert navigation.tag == "PipelineSequence"
        if recovery_branch is not None:
            recovery = ET.fromstring(recovery_branch)
        self.root = RecoveryNode(
            "NavigateRecovery",
            [Action("Navigate", self.started, self.results), self._build(recovery)],
            retries=int(outer.get("number_of_retries")),
        )

    def _build(self, element: ET.Element) -> Node:
        children = [self._build(child) for child in element]
        if element.tag in CONTROLS:
            return CONTROLS[element.tag](element.get("name", element.tag), children)
        if element.tag == "GoalUpdated":
            return NoNewGoal("GoalUpdated")
        assert element.tag in ACTIONS, f"узел {element.tag} в ветке восстановления тесту незнаком"
        assert not children
        # Имя из файла отличает паузу перед отъездом (CostmapRefills) от восстановления Wait.
        return Action(element.get("name", element.tag), self.started, self.results)

    def goal(self, navigation: list[str], cancel_after_ticks: int | None = None) -> str:
        """Одна цель NavigateToPose. ``navigation`` — исходы навигационной ветки по порядку попыток."""
        self.results["Navigate"] = list(navigation)
        for tick in range(1000):
            status = self.root.execute_tick()
            if status != RUNNING:
                return status
            if cancel_after_ticks is not None and tick + 1 >= cancel_after_ticks:
                self.halt_all()
                return "CANCELED"
        raise AssertionError("цель не кончилась за 1000 тактов")

    def halt_all(self) -> None:
        """``BehaviorTreeEngine::haltAllActions``: halt корня и каждого узла, который ещё RUNNING."""
        self.root.halt()
        stack = [self.root]
        while stack:
            node = stack.pop()
            if node.status == RUNNING:
                node.halt()
            stack.extend(node.children)

    def recoveries(self) -> list[str]:
        """Что запускалось из восстановлений, без очистки карт, паузы перед отъездом и самой навигации."""
        return [name for name in self.started if name in RECOVERIES]

    def clears(self) -> int:
        """Сколько раз звали очистку карт."""
        return sum(1 for name in self.started if name.startswith("Clear"))


def test_recovery_branch_is_the_round_robin_this_model_knows():
    """Ветка восстановления в файле — та, под которую записаны прогоны ниже."""
    actions = ET.parse(TREE).getroot().find("BehaviorTree/RecoveryNode/ReactiveFallback/RoundRobin")
    assert actions is not None
    assert [child.tag for child in actions] == ["Sequence", "Spin", "Wait"]
    first = actions.find("Sequence")
    assert [child.tag for child in first] == ["ClearEntireCostmap", "ClearEntireCostmap", "Wait", "Fallback"]
    assert [child.tag for child in first.find("Fallback")] == ["BackUp", "DriveOnHeading"]
    # Пауза перед отъездом названа: по имени её отличают от восстановления Wait и модель, и журнал теста.
    assert first.find("Wait").get("name") == "CostmapRefills"
    assert actions.find("Wait").get("name") is None


def test_backup_is_every_third_recovery_not_every_one():
    """Девять срывов навигации подряд в девяти целях: отъездов три, а не девять."""
    robot = Robot()
    for _ in range(9):
        assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "Spin", "Wait"] * 3
    # Очистка карт стоит в том же ребёнке, что и отъезд: она тоже идёт раз в три восстановления.
    assert robot.clears() == 2 * 3


#: Стенд HIL 12.12.2026, сеанс 11:16–12:09Z (nav2-humble-dev-4e57ca7, контейнер nav2 не перезапускался): пробы
#: по порядку, число внешних восстановлений в каждой и чем цель кончилась. Отказы действий — из журнала
#: behavior_server: в w3 Spin вышел по сроку («Exceeded time allowance»), в w9 — по «Collision Ahead».
STAND_SESSION = (
    ("g5", 1, {}, "reached"),
    ("w3", 1, {"Spin": [FAILURE]}, "canceled"),
    ("w4", 3, {}, "canceled"),
    ("w5", 2, {}, "reached"),
    ("w6", 0, {}, "reached"),
    ("w7", 1, {}, "reached"),
    ("g7", 1, {}, "reached"),
    ("g8", 3, {}, "reached"),
    ("w8", 2, {}, "canceled"),
    ("w9", 2, {"Spin": [FAILURE]}, "canceled"),
)
#: То, что behavior_server исполнил в этих пробах, по времени: «Running backup», «Turning 1.57», «Running wait».
STAND_RECOVERIES = {
    "g5": ["BackUp"],
    "w3": ["Spin", "Wait"],
    "w4": ["BackUp", "Spin", "Wait"],
    "w5": ["BackUp", "Spin"],
    "w6": [],
    "w7": ["Wait"],
    "g7": ["BackUp"],
    "g8": ["Spin", "Wait", "BackUp"],
    "w8": ["Spin", "Wait"],
    "w9": ["BackUp", "Spin", "Wait"],
}


def test_recoveries_recorded_on_the_stand_follow_the_cycle_across_goals():
    """Запись стенда воспроизводится: круг продолжается из цели в цель, чем бы она ни кончилась.

    ``w5`` кончилась на Spin — следующая проба с восстановлением, ``w7``, начала с Wait: в ней корпус 42 с стоял
    у стены, а восстановлением оказалось ожидание. ``g8`` начала со Spin, потому что ``g7`` взяла BackUp.
    """
    robot = Robot()
    for label, failures, action_results, end in STAND_SESSION:
        before = len(robot.recoveries())
        robot.results.update({name: list(results) for name, results in action_results.items()})
        if end == "reached":
            assert robot.goal([FAILURE] * failures + [SUCCESS]) == SUCCESS, label
        else:
            # Цель отменена по сроку пробы посреди езды: навигационная ветка RUNNING, восстановление не идёт.
            assert robot.goal([FAILURE] * failures + [RUNNING] * 50, cancel_after_ticks=40) == "CANCELED", label
        assert robot.recoveries()[before:] == STAND_RECOVERIES[label], label
    assert robot.recoveries() == ["BackUp", "Spin", "Wait"] * 6


def test_goal_cancelled_in_the_middle_of_a_recovery_restarts_the_cycle():
    """Номер сбрасывает только остановка самого ``RoundRobin`` на ходу — отмена цели посреди действия."""
    robot = Robot()
    assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp"]
    # Следующим идёт Spin. Навигация отказывает на втором такте, Spin стартует на нём же — и тут цель отменяют.
    assert robot.goal([FAILURE], cancel_after_ticks=2) == "CANCELED"
    assert robot.recoveries() == ["BackUp", "Spin"]
    assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "Spin", "BackUp"]


def test_backup_refused_drives_forward_within_the_same_recovery():
    """Отъезд назад отказал (сзади препятствие) — тем же восстановлением ход вперёд; круг идёт дальше к Spin."""
    robot = Robot()
    robot.results["BackUp"] = [FAILURE]
    assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "DriveOnHeading"]
    # Отъезд удался со второй попытки — следующим в круге идёт Spin, как после удачного BackUp.
    assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "DriveOnHeading", "Spin"]


def test_failed_action_passes_the_turn_on_within_the_same_recovery():
    """Заперто с обеих сторон — ``RoundRobin`` тем же заходом берёт Spin; откажут все три ребёнка — отказ цели."""
    robot = Robot()
    robot.results.update({"BackUp": [FAILURE], "DriveOnHeading": [FAILURE]})
    assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "DriveOnHeading", "Spin"]
    # Карты чистятся и тогда, когда отъезд не удался: очистка стоит до него.
    assert robot.clears() == 2
    robot.results.update({"Wait": [FAILURE], "BackUp": [FAILURE], "DriveOnHeading": [FAILURE], "Spin": [FAILURE]})
    assert robot.goal([FAILURE, SUCCESS]) == FAILURE
    assert robot.recoveries() == ["BackUp", "DriveOnHeading", "Spin", "Wait", "BackUp", "DriveOnHeading", "Spin"]


#: Стенд HIL 12.12.2026, вечер, образ ветки #5568, пробы wD2, tD2, wD3, tD3 (8 минут): корпус стоит задним углом у
#: стены, FollowPath срывается каждые 5 с. Журнал behavior_server: «Running backup» 17 раз и 17 «backup failed»
#: («Collision Ahead - Exiting DriveOnHeading» через 0.6 с), Spin 16 раз вышел по сроку и раз по «Collision Ahead»,
#: «Running wait» — после каждого. Корпус не освободился; ход вперёд на 0.4 м руками освободил его за 8 с.
WEDGED_RECOVERIES = 17


def test_wedge_recorded_on_the_stand_never_drove_away_with_the_branch_before():
    """Прежняя ветка на записи стенда: каждое восстановление — отказ BackUp, отказ Spin и ожидание. Отъезда нет."""
    robot = Robot(BRANCH_BEFORE)
    for _ in range(WEDGED_RECOVERIES):
        robot.results.update({"BackUp": [FAILURE], "Spin": [FAILURE]})
        assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "Spin", "Wait"] * WEDGED_RECOVERIES
    assert "DriveOnHeading" not in robot.started


def test_same_wedge_drives_forward_on_the_first_recovery_with_the_branch_in_the_file():
    """Та же поза и те же отказы на ветке из файла: первое же восстановление едет вперёд."""
    robot = Robot()
    robot.results.update({"BackUp": [FAILURE], "Spin": [FAILURE]})
    assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "DriveOnHeading"]
    # Пауза перед отъездом стоит между очисткой карт и BackUp: проверка столкновения видит уже заполненную карту.
    first_recovery = robot.started[robot.started.index("Navigate") + 1 :]
    assert first_recovery[:4] == [
        "ClearLocalCostmap-Subtree",
        "ClearGlobalCostmap-Subtree",
        "CostmapRefills",
        "BackUp",
    ]


def test_wait_before_the_escape_is_not_counted_as_a_recovery():
    """Пауза CostmapRefills — часть отъезда: в круге по-прежнему три восстановления, и Wait из них — третье."""
    robot = Robot()
    for _ in range(3):
        assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "Spin", "Wait"]
    assert robot.started.count("CostmapRefills") == 1


@pytest.mark.parametrize("failures", [6, 7])
def test_goal_is_refused_after_the_retries_written_in_the_tree(failures):
    """Шесть восстановлений на цель (``number_of_retries``), седьмой срыв навигации — отказ цели."""
    robot = Robot()
    outcome = robot.goal([FAILURE] * failures + [SUCCESS])
    assert outcome == (SUCCESS if failures == 6 else FAILURE)
    assert robot.recoveries() == ["BackUp", "Spin", "Wait"] * 2
