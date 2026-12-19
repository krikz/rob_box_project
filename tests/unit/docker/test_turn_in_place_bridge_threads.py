"""Мост C++ → Python узла WouldSpinOnStall держит GIL на каждый вызов (#6302, Nav2 1.5 / Python 3.14).

Сим 19.12.2026, Lyrical: первая цель NavigateToPose взята за 21.3 с, на второй ``bt_navigator`` упал —
``Segmentation fault (Address not mapped to object [0x10])``, верхние кадры ``PyDict_New`` ←
``rob_box::free_heading_spin_rad`` ← ``WouldSpinOnStall::tick``. Менеджер жизненного цикла снял весь Nav2.

Причина. ``SimpleActionServer`` Nav2 1.5 исполняет каждую цель в новой нити (``handle_accepted`` → ``std::async``).
Мост звал ``Py_Initialize()`` из нити первой цели и дальше C-API без ``PyGILState_Ensure``. В Python 3.10 состояние
нити было общим на процесс, и вторая нить работала на чужом; с 3.12 оно thread-local — у новой нити его нет.

Первый тест держит устройство починки по тексту и идёт везде. Второй собирает мост с интерпретатором, под которым
идёт pytest, и зовёт его из трёх нитей подряд: на Python 3.12+ без починки процесс падает на второй нити.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
import sysconfig
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
BRIDGE = REPO / "docker" / "main" / "nav2" / "turn_in_place_py.hpp"
HARNESS = Path(__file__).with_name("turn_in_place_bridge_threads.cpp")
TELEOP = REPO / "src" / "rob_box_teleop"


def _code(source: str) -> str:
    """Текст без строк-комментариев: слова о починке в шапке файла починкой не считаются."""
    return "\n".join(line for line in source.splitlines() if not line.lstrip().startswith("//"))


def test_bridge_takes_the_gil_for_every_call_and_frees_it_after_start():
    code = _code(BRIDGE.read_text(encoding="utf-8"))
    # Py_Initialize оставляет GIL за позвавшей нитью: не отпустить — вторая нить ждёт вечно.
    after_start = code.split("Py_Initialize();", 1)[1]
    assert after_start.lstrip().startswith("PyEval_SaveThread();")
    assert "state_ = PyGILState_Ensure();" in code
    assert "PyGILState_Release(state_);" in code
    # GIL берётся до первого обращения к C-API в функции и живёт до её конца.
    body = code[code.index("inline bool free_heading_spin_rad(") :]
    guard = body.index("const PythonCall python_call;")
    first_api = re.search(r"\bPy[A-Z]\w*\(", body)
    assert first_api is not None and guard < first_api.start()
    # Интерпретатор поднимает только сторож: второй Py_Initialize мимо него вернул бы гонку.
    assert code.count("Py_Initialize();") == 1


def _embed_flags() -> tuple[list[str], list[str]]:
    include = sysconfig.get_paths()["include"]
    if not (Path(include) / "Python.h").is_file():
        pytest.skip(f"нет заголовков Python ({include}/Python.h): мост собрать нечем")
    library_dir = sysconfig.get_config_var("LIBDIR") or ""
    version = sysconfig.get_config_var("LDVERSION") or sysconfig.get_config_var("VERSION")
    compile_flags = [f"-I{include}", f"-I{BRIDGE.parent}"]
    link_flags = [f"-L{library_dir}", f"-Wl,-rpath,{library_dir}", f"-lpython{version}", "-lpthread", "-ldl", "-lm"]
    return compile_flags, link_flags


@pytest.mark.skipif(os.name == "nt", reason="мост собирается под Linux — как в образе nav2")
def test_bridge_answers_from_a_new_thread_per_goal(tmp_path):
    compiler = shutil.which("c++")
    if compiler is None:
        pytest.skip("нет компилятора c++")
    compile_flags, link_flags = _embed_flags()
    binary = tmp_path / "bridge_threads"
    built = subprocess.run(
        [compiler, "-std=c++17", str(HARNESS), *compile_flags, *link_flags, "-o", str(binary)],
        capture_output=True,
        text=True,
    )
    if built.returncode != 0 and "cannot find -lpython" in built.stderr:
        pytest.skip("интерпретатор без разделяемой libpython: встроить его нельзя")
    assert built.returncode == 0, built.stderr
    environment = dict(os.environ)
    # Встроенный интерпретатор не знает окружения pytest: пути импорта передаём явно.
    environment["PYTHONPATH"] = os.pathsep.join([str(TELEOP), *[entry for entry in sys.path if entry]])
    ran = subprocess.run([str(binary)], capture_output=True, text=True, env=environment, timeout=120)
    assert ran.returncode == 0, (
        f"мост уронил процесс (код {ran.returncode}): вызов из новой нити без GIL\n{ran.stdout}\n{ran.stderr[-2000:]}"
    )
    assert ran.stdout.splitlines() == ["goal 1 answered", "goal 2 answered", "goal 3 answered"]
