"""Пока копии трёх модулей живут и в ``rob_box_core``, код у них один (#4932).

Модули переехали сюда, но копия ядра в монорепо равна тегу ``rob_box_dialog_core`` и уйдёт выпуском ядра. До тех пор
``rob_box_perception`` берёт ``tf_lookup`` и ``message_gate`` из ядра, а сторожа teleop и тулы навигации — отсюда: правка
одной копии без другой развела бы поведение. Сверяется дерево разбора без строк документации (их тексты разные).
Копии в ядре нет — сверять не с чем, тест пропускается.
"""

import ast
import importlib.util
from pathlib import Path

import pytest

MODULES = ("follow_path_halt", "message_gate", "tf_lookup")
HERE = Path(__file__).resolve().parents[1] / "rob_box_nav_common"


def _code_without_docstrings(path: Path) -> str:
    tree = ast.parse(path.read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            body = node.body
            if body and isinstance(body[0], ast.Expr) and isinstance(getattr(body[0], "value", None), ast.Constant):
                if isinstance(body[0].value.value, str):
                    node.body = body[1:] or [ast.Pass()]
    return ast.dump(tree, include_attributes=False)


def _core_copy(name: str) -> Path:
    try:
        spec = importlib.util.find_spec(f"rob_box_core.{name}")
    except ModuleNotFoundError:
        spec = None
    if spec is None or not spec.origin:
        pytest.skip(f"rob_box_core.{name} нет: копия ядра ушла, сверять не с чем")
    return Path(spec.origin)


@pytest.mark.parametrize("name", MODULES)
def test_core_copy_has_the_same_code(name):
    assert _code_without_docstrings(HERE / f"{name}.py") == _code_without_docstrings(_core_copy(name))
