"""Скрипт, который зовёт ssh или scp, закрывает дочерним процессам stdin или сам передаёт туда данные (#5952).

ssh с унаследованным открытым каналом на Windows виснет уже после ответа платы, если канал делят несколько
процессов: 12 входов из 90 против 0 из 390 с закрытым stdin (23.12.2026, один ПК, одна сеть, одни и те же платы).
"""

from __future__ import annotations

import ast
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
LAUNCHERS = {"run", "Popen", "check_output", "check_call", "call"}


def open_stdin_calls(source: str) -> list[int]:
    """Строки вызовов subprocess без stdin= и input= в скрипте, где есть ssh или scp."""
    nodes = list(ast.walk(ast.parse(source)))
    if not {node.value for node in nodes if isinstance(node, ast.Constant) and isinstance(node.value, str)} & {
        "ssh",
        "scp",
    }:
        return []
    calls = [node for node in nodes if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)]
    launches = [
        call
        for call in calls
        if call.func.attr in LAUNCHERS and isinstance(call.func.value, ast.Name) and call.func.value.id == "subprocess"
    ]
    return sorted(call.lineno for call in launches if not {word.arg for word in call.keywords} & {"stdin", "input"})


def test_scripts_with_ssh_do_not_hand_down_their_stdin():
    scripts = [
        path for folder in ("scripts", "tools") for path in (REPO / folder).rglob("*.py") if "tests" not in path.parts
    ]
    found = {
        path.relative_to(REPO).as_posix(): lines
        for path in scripts
        if (lines := open_stdin_calls(path.read_text(encoding="utf-8")))
    }
    assert not found, f"нет stdin=subprocess.DEVNULL (или input=): {found}"


def test_guard_sees_an_open_stdin():
    assert open_stdin_calls('import subprocess\nsubprocess.run(["ssh", "board", "true"], timeout=5)\n') == [2]
    assert open_stdin_calls('import subprocess\nsubprocess.run(["ssh", "board"], stdin=subprocess.DEVNULL)\n') == []
    assert open_stdin_calls('import subprocess\nsubprocess.run(["git", "status"])\n') == []
