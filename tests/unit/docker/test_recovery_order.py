"""В каком порядке дерево навигации исполняет восстановления (#5570).

С 13.12.2026 внешние восстановления NavigateToPose — лестница из трёх вложенных ``RecoveryNode``: навигация и
отъезд; всё это и Spin на 90°; всё это и Wait. На каждой цели порядок один: отъезд, Spin, отъезд, Wait, отъезд,
Spin, отъезд; восьмой срыв навигации — отказ цели. ``RecoveryNode`` обнуляет свой счётчик сам, и на успехе, и на
отказе, поэтому каждая цель начинает с отъезда, чем бы ни кончилась прошлая.

До этого там стоял один ``RecoveryNode`` на шесть повторов с ``RoundRobin`` во втором ребёнке, и исполнялся
круг: отъезд, Spin, Wait, снова отъезд — место в круге переживало цель, отъезд доставался одному восстановлению
из трёх. Ещё раньше, до 12.12.2026, в дереве, руководстве и тестах было записано, что исполняется только первый
ребёнок. ``Fallback`` на месте ``RoundRobin`` (отъезд на каждом восстановлении) пробовали на стенде 13.12.2026 и
не взяли: у стены отъезд проходит, DWB возвращает корпус в ту же точку, и так до срока пробы или отказа цели.

Записи стендов HIL лежат здесь и воспроизводятся на дереве своего дня: круг 12.12.2026 (``BRANCH_BEFORE``,
``BRANCH_ROUND_ROBIN``), проба ``Fallback`` 13.12.2026 (``BRANCH_FALLBACK``), лестница 13.12.2026 — на дереве из
файла.

Здесь копия правил узлов управления, по которым ходят восстановления. Источники правил:

* Записи — Humble: ``nav2_behavior_tree/plugins/control`` Nav2 1.1.20 (``a0970867``), BehaviorTree.CPP 3.8.7.
* На Lyrical (Nav2 1.5.4, ``c98a7dba``, BehaviorTree.CPP 4.11.2) ``RecoveryNode`` читает число повторов
  на каждом такте, а при успехе первого ребёнка явно останавливает второго перед общим сбросом. Для наших
  деревьев (постоянное число повторов, нет SKIPPED) порядок тот же. ``haltChild`` по-прежнему зовёт ``halt``
  только для RUNNING.
* ``RoundRobin`` ниже воспроизводит старый круг, а не Lyrical: в 1.5.4 при ``wrap_around=false`` отказ
  последнего ребёнка завершает круг без перехода к первому. В нынешних деревьях этого узла нет.

Почему круг помнил место: ``RoundRobin`` на успехе ребёнка сам сдвигает номер на следующего и возвращает
SUCCESS; обнуляет номер только его ``halt()``. А ``haltChild`` останавливает ребёнка, только если тот RUNNING:
к моменту, когда ``RecoveryNode`` зовёт его после удачного восстановления, ветка уже SUCCESS, и до
``RoundRobin::halt()`` дело не доходит. Дерево в ``bt_navigator`` одно на все цели. У ``RecoveryNode`` такого
поля, пережившего цель, нет: он зовёт свой ``halt()`` сам перед тем, как вернуть SUCCESS или FAILURE.

Навигационная ветка (план, разворот, FollowPath со своим повтором) здесь подставная: тест про то, что следует
за её отказом. Остальное дерево цели строится из файла — поменяют его устройство, поменяется и прогон.

Дерево NavigateThroughPoses с 15.12.2026 (#5620) восстанавливается так же; что его ветки совпадают с этим деревом и
что модель на нём идёт той же лестницей, проверяет ``test_through_poses_tree.py``.

Исходы действий в прогонах, которых на стенде не было, — допущение модели, а не запись: какой отъезд удался бы
на стенде при другом порядке, знает только стенд.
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
    """``BT::ControlNode`` 3.8.7 и 4.11.2: останавливает только детей в RUNNING, статус сбрасывает всем."""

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
#: Порядок лестницы на одной цели, когда каждое действие проходит, а навигация срывается снова и снова.
LADDER = ["BackUp", "Spin", "BackUp", "Wait", "BackUp", "Spin", "BackUp"]
#: Повторов у единственного ``RecoveryNode`` прежних деревьев (``number_of_retries`` до 13.12.2026).
RETRIES_BEFORE = 6

#: Ветка восстановления до вечера 12.12.2026: круг, отъезд только назад.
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

#: Отъезд от препятствия с паузой перед ним (#5593) — один и тот же во всех деревьях с вечера 12.12.2026.
ESCAPE = """
    <Sequence name="ClearThenEscape">
      <ClearEntireCostmap name="ClearLocalCostmap-Subtree"/>
      <ClearEntireCostmap name="ClearGlobalCostmap-Subtree"/>
      <Wait name="CostmapRefills" wait_duration="1"/>
      <Fallback name="BackUpElseForward">
        <BackUp backup_dist="0.15" backup_speed="0.025"/>
        <DriveOnHeading dist_to_travel="0.15" speed="0.025" time_allowance="10"/>
      </Fallback>
    </Sequence>
"""

#: Ветка восстановления с вечера 12.12.2026 до 13.12.2026 (#5593): круг, отъезд — от препятствия.
BRANCH_ROUND_ROBIN = f"""
<ReactiveFallback name="RecoveryFallback">
  <GoalUpdated/>
  <RoundRobin name="RecoveryActions">
    {ESCAPE}
    <Spin spin_dist="1.57"/>
    <Wait wait_duration="5"/>
  </RoundRobin>
</ReactiveFallback>
"""

#: Проба стенда 13.12.2026, в develop не попадала: ``Fallback`` на месте круга — отъезд на каждом восстановлении.
BRANCH_FALLBACK = f"""
<ReactiveFallback name="RecoveryFallback">
  <GoalUpdated/>
  <Fallback name="RecoveryActions">
    {ESCAPE}
    <Spin spin_dist="1.57"/>
    <Wait wait_duration="5"/>
  </Fallback>
</ReactiveFallback>
"""


def during_navigation(attempt: int):
    """Отмена на ``attempt``-й попытке навигации этой цели: срок пробы вышел посреди езды."""
    return lambda started: started.count("Navigate") == attempt and started[-1] == "Navigate"


def during(action: str, run: int):
    """Отмена посреди ``run``-го запуска действия в этой цели."""
    return lambda started: started.count(action) == run and started[-1] == action


class Robot:
    """Дерево цели с подставной навигацией.

    Без ветки — дерево из файла ``tree`` целиком (по умолчанию NavigateToPose). С веткой — прежнее устройство:
    один ``RecoveryNode`` на ``retries`` повторов и данная ветка восстановления вторым ребёнком.
    """

    def __init__(
        self, recovery_branch: str | None = None, tree: Path = TREE, retries: int = RETRIES_BEFORE
    ) -> None:
        self.started: list[str] = []
        self.results: dict[str, list[str]] = {}
        if recovery_branch is None:
            outer = ET.parse(tree).getroot().find("BehaviorTree/RecoveryNode")
            assert outer is not None and outer.get("name") == "NavigateRecovery"
            self.root = self._build(outer)
        else:
            self.root = RecoveryNode(
                "NavigateRecovery",
                [Action("Navigate", self.started, self.results), self._build(ET.fromstring(recovery_branch))],
                retries=retries,
            )

    def _build(self, element: ET.Element) -> Node:
        if element.tag == "PipelineSequence":
            # Навигационная ветка целиком — одно подставное действие; её собственные RecoveryNode сюда не входят.
            assert element.get("name") == "NavigateWithReplanning"
            return Action("Navigate", self.started, self.results)
        children = [self._build(child) for child in element]
        if element.tag == "RecoveryNode":
            assert len(children) == 2, "у RecoveryNode ровно два ребёнка"
            return RecoveryNode(element.get("name", element.tag), children, retries=int(element.get("number_of_retries")))
        if element.tag in CONTROLS:
            return CONTROLS[element.tag](element.get("name", element.tag), children)
        if element.tag == "GoalUpdated":
            return NoNewGoal("GoalUpdated")
        assert element.tag in ACTIONS, f"узел {element.tag} в ветке восстановления тесту незнаком"
        assert not children
        # Имя из файла отличает паузу перед отъездом (CostmapRefills) от восстановления Wait.
        return Action(element.get("name", element.tag), self.started, self.results)

    def goal(self, navigation: list[str], cancel_when=None) -> str:
        """Одна цель NavigateToPose. ``navigation`` — исходы навигационной ветки по порядку попыток.

        ``cancel_when`` после каждого такта получает список действий, запущенных в этой цели; вернул истину —
        цель отменяют, как ``bt_navigator`` по сроку пробы.
        """
        self.results["Navigate"] = list(navigation)
        first = len(self.started)
        for _ in range(1000):
            status = self.root.execute_tick()
            if status != RUNNING:
                return status
            if cancel_when is not None and cancel_when(self.started[first:]):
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


def _run_session(robot: "Robot", session) -> dict[str, list[str]]:
    """Прогон записи стенда: что исполнено в каждой пробе.

    Строка записи: метка, число срывов навигационной ветки, отказы действий из журнала behavior_server и чем
    проба кончилась — ``reached`` (цель взята), ``refused`` (отказ цели), ``canceled`` (срок вышел посреди езды)
    или пара «действие, номер запуска» (срок вышел посреди него).
    """
    executed = {}
    for label, failures, action_results, end in session:
        before = len(robot.recoveries())
        robot.results.update({name: list(results) for name, results in action_results.items()})
        if end == "reached":
            assert robot.goal([FAILURE] * failures + [SUCCESS]) == SUCCESS, label
        elif end == "refused":
            assert robot.goal([FAILURE] * failures) == FAILURE, label
        elif end == "canceled":
            navigation = [FAILURE] * failures + [RUNNING] * 50
            assert robot.goal(navigation, cancel_when=during_navigation(failures + 1)) == "CANCELED", label
        else:
            action, run = end
            assert robot.goal([FAILURE] * failures, cancel_when=during(action, run)) == "CANCELED", label
        executed[label] = robot.recoveries()[before:]
        # Отказ, записанный за пробой, в следующую не переходит.
        for name in action_results:
            robot.results[name] = []
    return executed


def test_tree_is_the_ladder_this_model_knows():
    """Дерево в файле — лестница, под которую записаны прогоны ниже."""
    root = ET.parse(TREE).getroot()
    # Круга нет нигде в дереве: порядок восстановлений не должен зависеть от прошлой цели (#5570).
    assert root.find(".//RoundRobin") is None
    steps = []
    node = root.find("BehaviorTree/RecoveryNode")
    while node is not None and node.tag == "RecoveryNode":
        work, recovery = list(node)
        assert node.get("number_of_retries") == "1"
        # Новая цель посреди восстановления по-прежнему прерывает его.
        assert recovery.tag == "ReactiveFallback" and [child.tag for child in recovery][0] == "GoalUpdated"
        assert len(recovery) == 2
        steps.append((node.get("name"), recovery[1].tag, recovery[1].get("name")))
        if work.tag != "RecoveryNode":
            assert work.tag == "PipelineSequence" and work.get("name") == "NavigateWithReplanning"
        node = work
    assert steps == [
        ("NavigateRecovery", "Wait", None),
        ("NavigateElseSpin", "Spin", None),
        ("NavigateElseEscape", "Sequence", "ClearThenEscape"),
    ]
    escape = root.find(".//Sequence[@name='ClearThenEscape']")
    assert [child.tag for child in escape] == ["ClearEntireCostmap", "ClearEntireCostmap", "Wait", "Fallback"]
    assert [child.tag for child in escape.find("Fallback")] == ["BackUp", "DriveOnHeading"]
    # Пауза перед отъездом названа: по имени её отличают от восстановления Wait и модель, и журнал теста.
    assert escape.find("Wait").get("name") == "CostmapRefills"
    assert root.find(".//ReactiveFallback[@name='SpinFallback']/Spin").get("spin_dist") == "1.57"
    assert root.find(".//ReactiveFallback[@name='WaitFallback']/Wait").get("wait_duration") == "5"


def test_every_goal_starts_with_the_escape():
    """Девять срывов навигации в девяти целях подряд: девять отъездов, Spin и Wait не запускались."""
    robot = Robot()
    for _ in range(9):
        assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp"] * 9
    # Очистка карт и пауза стоят в том же шаге, что и отъезд: они идут вместе с ним.
    assert robot.clears() == 2 * 9
    assert robot.started.count("CostmapRefills") == 9


def test_round_robin_gave_the_escape_to_every_third_recovery():
    """Ветка с кругом на тех же девяти срывах: отъездов три, а не девять."""
    robot = Robot(BRANCH_ROUND_ROBIN)
    for _ in range(9):
        assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "Spin", "Wait"] * 3
    assert robot.clears() == 2 * 3


@pytest.mark.parametrize("failures", [7, 8])
def test_one_goal_walks_the_ladder_and_is_refused_on_the_eighth_failure(failures):
    """Одна цель, навигация срывается раз за разом: семь восстановлений по лестнице, восьмой срыв — отказ цели.

    Отъездов четыре, по 0.15 м, и между ними всегда другое действие: до 0.6 м заднего хода на цель, если каждый
    проходит.
    """
    robot = Robot()
    outcome = robot.goal([FAILURE] * failures + [SUCCESS])
    assert outcome == (SUCCESS if failures == 7 else FAILURE)
    assert robot.recoveries() == LADDER
    assert LADDER.count("BackUp") == 4
    assert all(first != second for first, second in zip(LADDER, LADDER[1:]))


def test_first_recovery_of_a_goal_is_the_escape_however_the_previous_goal_ended():
    """Цель взята после Spin, отменена посреди езды, посреди Spin, посреди очистки карт, отказана — дальше снова отъезд."""
    robot = Robot()
    assert robot.goal([FAILURE, FAILURE, SUCCESS]) == SUCCESS
    assert robot.goal([FAILURE] + [RUNNING] * 50, cancel_when=during_navigation(2)) == "CANCELED"
    assert robot.goal([FAILURE, FAILURE], cancel_when=during("Spin", 1)) == "CANCELED"
    # Восстановление только началось: идёт очистка карт, до отъезда дело не дошло.
    assert robot.goal([FAILURE], cancel_when=during("ClearLocalCostmap-Subtree", 1)) == "CANCELED"
    assert robot.goal([FAILURE] * 8) == FAILURE
    assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "Spin"] + ["BackUp"] + ["BackUp", "Spin"] + [] + LADDER + ["BackUp"]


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


def test_recoveries_recorded_on_the_stand_followed_the_cycle_across_goals():
    """Запись стенда воспроизводится на ветке того дня: круг продолжается из цели в цель, чем бы она ни кончилась.

    ``w5`` кончилась на Spin — следующая проба с восстановлением, ``w7``, начала с Wait: в ней корпус 42 с стоял
    у стены, а восстановлением оказалось ожидание. ``g8`` начала со Spin, потому что ``g7`` взяла BackUp.
    """
    robot = Robot(BRANCH_BEFORE)
    assert _run_session(robot, STAND_SESSION) == STAND_RECOVERIES
    assert robot.recoveries() == ["BackUp", "Spin", "Wait"] * 6


def test_same_session_on_the_tree_in_the_file_starts_every_probe_with_the_escape():
    """Те же шестнадцать срывов навигации на дереве из файла: каждая проба идёт по лестнице с первой ступени.

    В ``w7`` первым и единственным восстановлением был бы отъезд, а не ожидание. Отказ Spin из записи срабатывает
    только в ``w9``: там до Spin доходит, он отказывает, и тем же заходом идёт Wait.
    """
    robot = Robot()
    assert _run_session(robot, STAND_SESSION) == {
        "g5": ["BackUp"],
        "w3": ["BackUp"],
        "w4": ["BackUp", "Spin", "BackUp"],
        "w5": ["BackUp", "Spin"],
        "w6": [],
        "w7": ["BackUp"],
        "g7": ["BackUp"],
        "g8": ["BackUp", "Spin", "BackUp"],
        "w8": ["BackUp", "Spin"],
        "w9": ["BackUp", "Spin", "Wait"],
    }


def test_round_robin_restarted_the_cycle_only_when_cancelled_in_the_middle_of_a_recovery():
    """На ветке с кругом номер сбрасывала только остановка самого ``RoundRobin`` на ходу."""
    robot = Robot(BRANCH_ROUND_ROBIN)
    assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp"]
    # Следующим идёт Spin; посреди него цель отменяют.
    assert robot.goal([FAILURE], cancel_when=during("Spin", 1)) == "CANCELED"
    assert robot.recoveries() == ["BackUp", "Spin"]
    assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "Spin", "BackUp"]


def test_backup_refused_drives_forward_within_the_same_recovery():
    """Отъезд назад отказал (сзади препятствие) — тем же восстановлением ход вперёд; следующая цель снова пробует назад."""
    robot = Robot()
    robot.results["BackUp"] = [FAILURE]
    assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "DriveOnHeading"]
    assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "DriveOnHeading", "BackUp"]


def test_refused_action_moves_straight_to_the_next_step():
    """Заперто с обеих сторон — сразу Spin; отказал и он — сразу Wait; отказало всё — отказ цели."""
    robot = Robot()
    robot.results.update({"BackUp": [FAILURE], "DriveOnHeading": [FAILURE]})
    assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "DriveOnHeading", "Spin"]
    # Карты чистятся и тогда, когда отъезд не удался: очистка стоит до него.
    assert robot.clears() == 2
    robot.results.update({"BackUp": [FAILURE], "DriveOnHeading": [FAILURE], "Spin": [FAILURE]})
    assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries()[3:] == ["BackUp", "DriveOnHeading", "Spin", "Wait"]
    robot.results.update({"BackUp": [FAILURE], "DriveOnHeading": [FAILURE], "Spin": [FAILURE], "Wait": [FAILURE]})
    assert robot.goal([FAILURE, SUCCESS]) == FAILURE
    assert robot.recoveries()[7:] == ["BackUp", "DriveOnHeading", "Spin", "Wait"]


#: Стенд HIL 12.12.2026, вечер, образ ветки #5568, пробы wD2, tD2, wD3, tD3 (8 минут): корпус стоит задним углом у
#: стены, FollowPath срывается каждые 5 с. Журнал behavior_server: «Running backup» 17 раз и 17 «backup failed»
#: («Collision Ahead - Exiting DriveOnHeading» через 0.6 с), Spin 16 раз вышел по сроку и раз по «Collision Ahead»,
#: «Running wait» — после каждого. Корпус не освободился; ход вперёд на 0.4 м руками освободил его за 8 с.
WEDGED_RECOVERIES = 17


def test_wedge_recorded_on_the_stand_never_drove_away_with_the_branch_before():
    """Ветка того вечера на записи стенда: каждое восстановление — отказ BackUp, отказ Spin и ожидание. Отъезда нет."""
    robot = Robot(BRANCH_BEFORE)
    for _ in range(WEDGED_RECOVERIES):
        robot.results.update({"BackUp": [FAILURE], "Spin": [FAILURE]})
        assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "Spin", "Wait"] * WEDGED_RECOVERIES
    assert "DriveOnHeading" not in robot.started


def test_same_wedge_drives_forward_on_the_first_recovery_with_the_tree_in_the_file():
    """Та же поза и те же отказы на дереве из файла: первое же восстановление едет вперёд, и в следующей цели тоже."""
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
    robot.results.update({"BackUp": [FAILURE], "Spin": [FAILURE]})
    assert robot.goal([FAILURE, SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "DriveOnHeading"] * 2


#: Стенд HIL 12.12.2026, 21:34Z, проба nJ2 (ветка ``BRANCH_ROUND_ROBIN``): цель в 45 м из позы у двери кабинета.
#: Планировщик восемь раз не построил путь («Failed to create a plan from potential…») — четыре срыва навигационной
#: ветки. Журнал behavior_server: пауза и BackUp (успех, −15 см), Spin 1.57 (успех), Wait 5 с, пауза и BackUp
#: (успех, −15 см); после второго отъезда путь построен. От первого отказа до пути — 27 с.
DOOR_START_RECOVERIES = ["BackUp", "Spin", "Wait", "BackUp"]


def test_door_start_recorded_on_the_stand_spent_two_recoveries_between_the_escapes():
    """Запись ``nJ2`` воспроизводится на ветке с кругом: между двумя отъездами — Spin и Wait."""
    robot = Robot(BRANCH_ROUND_ROBIN)
    assert robot.goal([FAILURE] * 4 + [SUCCESS]) == SUCCESS
    assert robot.recoveries() == DOOR_START_RECOVERIES


def test_door_start_reaches_the_second_escape_one_recovery_sooner_with_the_tree_in_the_file():
    """Дерево из файла: если путь не строится и после первого отъезда, между двумя отъездами — только Spin.

    На стенде 13.12.2026 (``nM2``, та же поза) до второго отъезда не дошло: путь построился после первого
    (``LADDER_SESSION``). Сколько отъездов нужно планировщику — запись стенда, а не свойство модели.
    """
    robot = Robot()
    assert robot.goal([FAILURE] * 3 + [SUCCESS]) == SUCCESS
    assert robot.recoveries() == ["BackUp", "Spin", "BackUp"]


#: Стенд HIL 12.12.2026, 21:43Z, проба vJ1 (ветка ``BRANCH_ROUND_ROBIN``, образ #5568): корпус у стены, нос и корма
#: в упреждении проверки столкновения; цель одна, срывов навигационной ветки четыре, потом проба кончилась по сроку.
#: Журнал behavior_server по восстановлениям: [BackUp отказ, DriveOnHeading отказ, Spin отказ по сроку 10 с, Wait],
#: [то же], [BackUp успех, −15 см], [Spin отказ по сроку 10 с, Wait].
BOXED_IN_FAILURES = {"BackUp": [FAILURE] * 2, "DriveOnHeading": [FAILURE] * 2, "Spin": [FAILURE] * 3}
BOXED_IN_RECOVERIES = (
    ["BackUp", "DriveOnHeading", "Spin", "Wait"]
    + ["BackUp", "DriveOnHeading", "Spin", "Wait"]
    + ["BackUp"]
    + ["Spin", "Wait"]
)


def test_boxed_in_recorded_on_the_stand_follows_the_round_robin():
    """Запись ``vJ1`` воспроизводится на ветке с кругом: после удачного отъезда следующим идёт Spin в стену."""
    robot = Robot(BRANCH_ROUND_ROBIN)
    robot.results.update({name: list(results) for name, results in BOXED_IN_FAILURES.items()})
    assert robot.goal([FAILURE] * 4 + [RUNNING] * 50, cancel_when=during_navigation(5)) == "CANCELED"
    assert robot.recoveries() == BOXED_IN_RECOVERIES


def test_boxed_in_is_refused_after_the_second_spin_with_the_tree_in_the_file():
    """Те же отказы на дереве из файла: отъезд и Spin не прошли — Wait и вторая половина лестницы; не прошли
    снова — отказ цели после второго срыва навигации, а не четыре захода до срока пробы."""
    robot = Robot()
    robot.results.update({name: list(results) for name, results in BOXED_IN_FAILURES.items()})
    assert robot.goal([FAILURE] * 2) == FAILURE
    assert robot.recoveries() == ["BackUp", "DriveOnHeading", "Spin", "Wait", "BackUp", "DriveOnHeading", "Spin"]


#: Стенд HIL 13.12.2026, 01:09–01:28Z, серия E (образ nav2-humble-dev-364371a, проба ``BRANCH_FALLBACK``): цель у
#: стены ``w``, та же точка с разворотом на 180° ``t``, повтор ``w`` из тупика ``v``; срок пробы 90 с. Отъезд
#: проходил, DWB возвращал корпус в ту же точку, навигация срывалась снова. Журнал behavior_server: 37 запусков
#: BackUp (32 успеха, 4 отказа — после каждого ход вперёд, 1 отмена по сроку), Spin и Wait 5 с — ни разу.
#: Взята одна проба из девяти, ``wE3``, и та без восстановлений; ``vE2`` — отказ цели после шести отъездов.
FALLBACK_SESSION = (
    ("wE1", 5, {}, "canceled"),
    ("tE1", 5, {}, "canceled"),
    ("vE1", 6, {}, ("BackUp", 6)),
    ("wE2", 4, {}, "canceled"),
    ("tE2", 2, {}, "canceled"),
    ("vE2", 7, {}, "refused"),
    ("wE3", 0, {}, "reached"),
    ("tE3", 3, {"BackUp": [SUCCESS, FAILURE, FAILURE]}, "canceled"),
    ("vE3", 6, {"BackUp": [FAILURE, FAILURE]}, "canceled"),
)
FALLBACK_RECOVERIES = {
    "wE1": ["BackUp"] * 5,
    "tE1": ["BackUp"] * 5,
    "vE1": ["BackUp"] * 6,
    "wE2": ["BackUp"] * 4,
    "tE2": ["BackUp"] * 2,
    "vE2": ["BackUp"] * 6,
    "wE3": [],
    "tE3": ["BackUp", "BackUp", "DriveOnHeading", "BackUp", "DriveOnHeading"],
    "vE3": ["BackUp", "DriveOnHeading", "BackUp", "DriveOnHeading", "BackUp", "BackUp", "BackUp", "BackUp"],
}


def test_fallback_recorded_on_the_stand_only_ever_escaped():
    """Запись серии E воспроизводится на пробной ветке: 37 отъездов, ни одного Spin и Wait — другого она не пробует."""
    robot = Robot(BRANCH_FALLBACK)
    assert _run_session(robot, FALLBACK_SESSION) == FALLBACK_RECOVERIES
    assert robot.recoveries().count("BackUp") == 37
    assert set(robot.recoveries()) == {"BackUp", "DriveOnHeading"}


#: Стенд HIL 13.12.2026, дерево из файла — лестница, тот же образ; срок пробы у стены 90 с. Журнал behavior_server.
#: Серия L, 01:33–01:43Z: ``tL2`` кончилась по сроку посреди Spin, ``vL2`` — отказом цели на 78-й секунде: BackUp
#: отказал и корпус ушёл вперёд, Spin вышел по сроку 10 с, Wait, BackUp прошёл, Spin отказал по «Collision Ahead».
#: Серия M, 02:33–02:57Z (после перезапуска nav2): ``nM2`` — цель в 45 м из позы у двери кабинета, та же поза, что
#: в ``nJ2``: планировщик отказал три раза, после первого же отъезда путь построен (9 с от первого отказа);
#: ``vM1`` — отказ цели на 83-й секунде: BackUp отказал и корпус ушёл вперёд, Spin вышел по сроку, Wait, отъезд не
#: прошёл ни назад, ни вперёд, Spin отказал. Взяты ``wL1`` (32 с), ``wL2`` (28 с), ``vL1`` (85 с), ``wM1`` (8 с).
LADDER_SESSION = (
    ("wL1", 2, {}, "reached"),
    ("tL1", 3, {}, "canceled"),
    ("vL1", 4, {}, "reached"),
    ("wL2", 1, {}, "reached"),
    ("tL2", 2, {}, ("Spin", 1)),
    ("vL2", 4, {"BackUp": [FAILURE], "Spin": [FAILURE, FAILURE]}, "refused"),
    ("nM2", 1, {}, "reached"),
    ("wM1", 0, {}, "reached"),
    ("tM1", 1, {}, "canceled"),
    (
        "vM1",
        3,
        {"BackUp": [FAILURE, FAILURE], "DriveOnHeading": [SUCCESS, FAILURE], "Spin": [FAILURE, FAILURE]},
        "refused",
    ),
)
LADDER_RECOVERIES = {
    "wL1": ["BackUp", "Spin"],
    "tL1": ["BackUp", "Spin", "BackUp"],
    "vL1": ["BackUp", "Spin", "BackUp", "Wait"],
    "wL2": ["BackUp"],
    "tL2": ["BackUp", "Spin"],
    "vL2": ["BackUp", "DriveOnHeading", "Spin", "Wait", "BackUp", "Spin"],
    "nM2": ["BackUp"],
    "wM1": [],
    "tM1": ["BackUp"],
    "vM1": ["BackUp", "DriveOnHeading", "Spin", "Wait", "BackUp", "DriveOnHeading", "Spin"],
}


def test_ladder_recorded_on_the_stand_is_what_the_tree_in_the_file_does():
    """Записи серий L и M воспроизводятся на дереве из файла: каждая проба с восстановлениями начинает с отъезда,
    чем бы ни кончилась прошлая — взятой целью, сроком посреди езды, сроком посреди Spin, отказом цели."""
    robot = Robot()
    executed = _run_session(robot, LADDER_SESSION)
    assert executed == LADDER_RECOVERIES
    assert all(actions[0] == "BackUp" for actions in executed.values() if actions)


def test_wait_before_the_escape_is_not_counted_as_a_recovery():
    """Пауза CostmapRefills — часть отъезда: она идёт перед каждым отъездом и восстановлением не считается."""
    robot = Robot()
    assert robot.goal([FAILURE] * 7 + [SUCCESS]) == SUCCESS
    assert robot.recoveries() == LADDER
    assert robot.started.count("CostmapRefills") == LADDER.count("BackUp")
    assert robot.started.count("Wait") == LADDER.count("Wait")
