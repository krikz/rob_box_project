"""ТАРС видит задачи Личности (#5895, часть 2): подписка на доску задач и раздел ``robot_tasks`` снимка хода.

``build_host`` собирает ТАРС на роботе (ему нужен ROS): проводка проверяется по тексту функции.
"""

import ast
from pathlib import Path

SRC = Path(__file__).resolve().parents[2] / "rob_box_supervisor" / "operator_turns.py"


def _build_host():
    tree = ast.parse(SRC.read_text(encoding="utf-8"))
    return next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "build_host")


def test_tars_subscribes_to_the_latched_task_board():
    calls = [n for n in ast.walk(_build_host()) if isinstance(n, ast.Call)
             and getattr(n.func, "attr", "") == "create_subscription"]
    board = [c for c in calls if ast.unparse(c.args[1]) == "task_board.TOPIC"]
    assert len(board) == 1 and ast.unparse(board[0].args[2]) == "robot_tasks.on_message"
    assert ast.unparse(board[0].args[3]) == "latched"


def test_the_tasks_are_a_section_of_the_tars_snapshot_next_to_the_journal():
    engine = next(n for n in ast.walk(_build_host()) if isinstance(n, ast.Call) and getattr(n.func, "id", "") == "TurnEngine")
    sections = next(k.value for k in engine.keywords if k.arg == "sections")
    keys = [ast.literal_eval(key) for key in sections.body.keys]
    assert keys == ["operator_journal", "robot_tasks"]
    assert ast.unparse(sections.body.values[1]) == "robot_tasks.section()"
