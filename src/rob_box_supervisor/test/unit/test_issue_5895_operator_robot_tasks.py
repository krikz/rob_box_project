"""ТАРС видит задачи Личности (#5895, часть 2): подписка на доску задач и раздел ``robot_tasks`` снимка хода.

``build_host`` собирает ТАРС на роботе (ему нужен ROS): проводка проверяется по тексту функций.

#5917, проба на роботе 16.12.2026 00:40Z: подписка жила в ``build_host``, а он идёт на первой команде - и та же
команда сразу становилась ходом, раньше, чем доходило защёлкнутое сообщение доски: «Раздел с задачами в этом ходе не
пришёл». Теперь подписка - при старте ноды (``AvatarSupervisor.__init__`` -> ``watch_robot_tasks``).
"""

import ast
from pathlib import Path

SRC = Path(__file__).resolve().parents[2] / "rob_box_supervisor" / "operator_turns.py"


def _function(name):
    tree = ast.parse(SRC.read_text(encoding="utf-8"))
    return next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)


def _calls(function, name):
    return [n for n in ast.walk(function) if isinstance(n, ast.Call)
            and name in (getattr(n.func, "attr", ""), getattr(n.func, "id", ""))]


def test_the_latched_task_board_is_watched_once_per_node():
    watch = _function("watch_robot_tasks")
    [subscription] = _calls(watch, "create_subscription")
    assert ast.unparse(subscription.args[1]) == "task_board.TOPIC"
    assert ast.unparse(subscription.args[2]) == "latest.on_message"
    assert ast.unparse(subscription.args[3]) == "latched"
    assert "node._robot_tasks = latest" in ast.unparse(watch), "вторая сборка ТАРС не заводит вторую подписку"


def test_the_board_is_watched_when_the_node_starts_not_on_the_first_command():
    node_src = SRC.with_name("supervisor_node.py").read_text(encoding="utf-8")
    init = next(n for n in ast.walk(ast.parse(node_src)) if isinstance(n, ast.FunctionDef) and n.name == "__init__"
                and "agent_path" in ast.unparse(n))
    assert "operator_turns.watch_robot_tasks(self)" in ast.unparse(init)
    assert all(ast.unparse(c.args[1]) != "task_board.TOPIC" for c in _calls(_function("build_host"), "create_subscription"))


def test_the_tasks_are_a_section_of_the_tars_snapshot_next_to_the_journal():
    build_host = _function("build_host")
    assert [ast.unparse(c) for c in _calls(build_host, "watch_robot_tasks")] == ["watch_robot_tasks(node)"]
    engine = next(n for n in ast.walk(build_host) if isinstance(n, ast.Call) and getattr(n.func, "id", "") == "TurnEngine")
    sections = next(k.value for k in engine.keywords if k.arg == "sections")
    told = {key and ast.literal_eval(key): ast.unparse(value) for key, value in zip(sections.body.keys, sections.body.values)}
    assert list(told) == [None, "operator_journal", "robot_tasks"] and told["robot_tasks"] == "robot_tasks.section()"
    assert told[None] == "now_section(text)"  # какой сегодня день — и «вчера» с «завтра» числом, ТАРС знает как и робот
