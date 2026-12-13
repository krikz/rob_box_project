"""`QuestNode.__init__` не трогает свой атрибут раньше, чем его создал (issue #5660).

Зачем. 13.12.2026 образ `quest dev-8750d46` ушёл на робота и упал на старте:
`AttributeError: 'QuestNode' object has no attribute 'bridge'` — строка в середине `__init__` брала
`self.bridge.publish_frame`, а `self.bridge` создаётся восемьюдесятью строками ниже. Консоль шлема на роботе стояла в
цикле перезапуска, пока не доехала правка.

Почему тесты это пропустили. Конструктор узла без rclpy не вызвать, а там, где rclpy есть, его 13.12 не вызывал ни
один тест. Порядок в `__init__` проверяется по исходнику: так тест идёт на любой машине, без ROS. Там, где rclpy
есть (задание CI с ROS), конструктор целиком исполняет `test_quest_node_constructs.py` (#5665).

Что проверяется. Для каждого атрибута, который `__init__` создаёт присваиванием `self.<имя> = …`: до строки первого
присваивания нет обращений `self.<имя>`. Обращение внутри лямбды или вложенной функции не считается: оно выполнится
позже, при вызове. Так и надо связывать то, что появится ниже, — `lambda …: self.bridge.publish_frame(…)`.
"""

from __future__ import annotations

import ast
from pathlib import Path

import pytest

QUEST_NODE = Path(__file__).resolve().parents[2] / "rob_box_quest" / "quest_node.py"


def _self_attribute(node: ast.AST) -> str | None:
    """Имя атрибута в выражении `self.<имя>`; иначе `None`."""
    if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) and node.value.id == "self":
        return node.attr
    return None


class _EagerAttributeUse(ast.NodeVisitor):
    """Собирает присваивания и немедленные чтения `self.<имя>` в теле функции."""

    def __init__(self) -> None:
        self.first_assignment: dict[str, int] = {}
        self.eager_reads: list[tuple[str, int]] = []

    def visit_Lambda(self, node: ast.Lambda) -> None:  # noqa: N802 — имя задаёт ast
        return  # тело лямбды выполнится позже

    def visit_FunctionDef(self, node: ast.FunctionDef) -> None:  # noqa: N802
        return  # тело вложенной функции выполнится позже

    visit_AsyncFunctionDef = visit_FunctionDef  # noqa: N815

    def visit_Attribute(self, node: ast.Attribute) -> None:  # noqa: N802
        name = _self_attribute(node)
        if name is not None:
            if isinstance(node.ctx, ast.Store):
                self.first_assignment.setdefault(name, node.lineno)
            elif isinstance(node.ctx, ast.Load):
                self.eager_reads.append((name, node.lineno))
        self.generic_visit(node)


def early_reads(source: str, class_name: str = "QuestNode") -> list[str]:
    """Обращения `self.<имя>` в `__init__` класса до первого присваивания этого атрибута."""
    tree = ast.parse(source)
    for node in tree.body:
        if isinstance(node, ast.ClassDef) and node.name == class_name:
            init = next(
                item for item in node.body if isinstance(item, ast.FunctionDef) and item.name == "__init__"
            )
            break
    else:
        raise AssertionError(f"класс {class_name} не найден")
    visitor = _EagerAttributeUse()
    for statement in init.body:
        visitor.visit(statement)
    return [
        f"строка {line}: self.{name} читается, а создаётся в строке {visitor.first_assignment[name]}"
        for name, line in visitor.eager_reads
        if name in visitor.first_assignment and line < visitor.first_assignment[name]
    ]


def test_quest_node_init_reads_no_attribute_before_creating_it() -> None:
    problems = early_reads(QUEST_NODE.read_text(encoding="utf-8"))
    assert problems == [], "\n".join(problems)


BROKEN = """
class QuestNode:
    def __init__(self):
        self._local_nav = Streams(self.bridge.publish_frame)
        self.bridge = Bridge()
"""

LATE_BOUND = """
class QuestNode:
    def __init__(self):
        self._local_nav = Streams(lambda name, payload: self.bridge.publish_frame(name, payload))
        self.bridge = Bridge()
"""

NESTED_FUNCTION = """
class QuestNode:
    def __init__(self):
        def factory():
            return self.bridge.subscribe()
        self._factories = {"a": factory}
        self.bridge = Bridge()
"""

IN_ORDER = """
class QuestNode:
    def __init__(self):
        self.bridge = Bridge()
        self._local_nav = Streams(self.bridge.publish_frame)
        self.get_logger().info("готово")
"""


def test_guard_catches_the_incident() -> None:
    assert early_reads(BROKEN) == ["строка 4: self.bridge читается, а создаётся в строке 5"]


@pytest.mark.parametrize("source", [LATE_BOUND, NESTED_FUNCTION, IN_ORDER])
def test_guard_allows_late_binding_and_proper_order(source: str) -> None:
    assert early_reads(source) == []
