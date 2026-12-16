"""Тесты rob_box_music идут в CI своим заданием и ровно один раз (#5628).

До 13.12.2026 они шли внутри задания «Unit Tests (ROS2 Humble)» workflow «G: Run Tests»: 107 с из 253 с шага
тестов, и то задание было самым долгим в PR. Пакет - чистый Python, сборка ему не нужна, поэтому он вынесен в
задание music-unit-tests, которое зовёт scripts/testing/run_music_unit_tests.sh.

Что здесь сверяется:

* задание есть и зовёт скрипт; задание с ROS второй раз пакет не гоняет;
* сводка «Test Summary» ждёт каждое задание workflow и называет результат задания музыки: красное задание,
  которого сводка не ждёт, оставило бы сводку зелёной;
* сам скрипт: зелёный прогон - код 0; красный тест, пустой каталог и превышение срока - код 1.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
WORKFLOW = REPO_ROOT / ".github" / "workflows" / "G-Run Tests.yml"
SCRIPT = REPO_ROOT / "scripts" / "testing" / "run_music_unit_tests.sh"
BASH = shutil.which("bash")
needs_bash = pytest.mark.skipif(
    sys.platform == "win32" or BASH is None, reason="скрипт запускается bash и python3: нужен Linux или macOS"
)


def _jobs() -> dict:
    return yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))["jobs"]


def _commands(job: dict) -> str:
    return "\n".join(step.get("run", "") for step in job["steps"])


def test_music_job_calls_the_script() -> None:
    job = _jobs()["music-unit-tests"]

    assert "bash scripts/testing/run_music_unit_tests.sh" in _commands(job)
    assert SCRIPT.is_file()
    assert job["timeout-minutes"] <= 15, "без срока зависший прогон жёг бы раннер часами"


def test_ros_job_does_not_run_the_music_tests_a_second_time() -> None:
    commands = _commands(_jobs()["unit-tests"])

    assert "pytest: rob_box_music" not in commands and "rob_box_music/test" not in commands
    assert "MUSIC_DIR" not in commands
    assert "--packages-up-to rob_box_voice" in commands, "пакет собирается как зависимость rob_box_voice"


def test_summary_waits_for_every_job_of_the_workflow() -> None:
    jobs = _jobs()

    assert set(jobs["test-summary"]["needs"]) == set(jobs) - {"test-summary"}


def test_summary_reports_the_music_job() -> None:
    commands = _commands(_jobs()["test-summary"])

    assert '--suite "Unit Tests (rob_box_music)=${{ needs.music-unit-tests.result }}"' in commands


def _package(tmp_path: Path, body: str | None) -> Path:
    package = tmp_path / "rob_box_music"
    (package / "test").mkdir(parents=True)
    if body is not None:
        (package / "test" / "test_sample.py").write_text(body, encoding="utf-8")
    return package


def _run(package: Path, *arguments: str, **extra: str) -> subprocess.CompletedProcess:
    env = {**os.environ, "MUSIC_PKG_DIR": str(package), "MUSIC_XDIST_N": "0", **extra}
    env.pop("PYTHONPATH", None)  # пути соседей даёт сам скрипт; унаследованный путь скрыл бы их пропажу
    return subprocess.run(
        [BASH, str(SCRIPT), *arguments], env=env, capture_output=True, text=True, encoding="utf-8", timeout=120
    )


@needs_bash
def test_script_is_green_on_passing_tests_and_names_the_package(tmp_path: Path) -> None:
    done = _run(_package(tmp_path, "def test_ok():\n    assert True\n"))

    assert done.returncode == 0, done.stdout + done.stderr
    assert "=== pytest: rob_box_music (timeout 240s) ===" in done.stdout
    assert "1 passed" in done.stdout and "rob_box_music passed" in done.stdout


@needs_bash
def test_script_does_not_put_the_core_copy_of_the_checkout_on_the_path(tmp_path: Path) -> None:
    """#4932 шаг 1: ядро (rob_box_core, rob_box_music) - пакет по пину, копия src/ чекаута на путь не попадает.

    Где ядра нет вовсе, ``find_spec`` вернёт ``None`` - тоже не копия."""
    body = (
        "import importlib.util\n\n\n"
        "def test_core_is_not_the_checkout_copy():\n"
        "    for name in ('rob_box_core', 'rob_box_music'):\n"
        "        spec = importlib.util.find_spec(name)\n"
        f"        assert spec is None or not str(spec.origin).startswith({str(REPO_ROOT / 'src')!r}), spec\n"
    )
    done = _run(_package(tmp_path, body))

    assert done.returncode == 0, done.stdout + done.stderr
    assert "1 passed" in done.stdout


@needs_bash
def test_script_fails_on_a_red_test(tmp_path: Path) -> None:
    done = _run(_package(tmp_path, "def test_red():\n    assert False\n"))

    assert done.returncode == 1
    assert "1 failed" in done.stdout and "rob_box_music FAILED (exit 1)" in done.stdout


@needs_bash
def test_script_fails_when_no_test_is_collected(tmp_path: Path) -> None:
    done = _run(_package(tmp_path, None))

    assert done.returncode == 1
    assert "ни одного теста не собрано" in done.stdout


@needs_bash
def test_script_fails_when_the_run_exceeds_its_time_limit(tmp_path: Path) -> None:
    done = _run(_package(tmp_path, "import time\n\n\ndef test_slow():\n    time.sleep(30)\n"), MUSIC_TIMEOUT="2")

    assert done.returncode == 1
    assert "timeout 2s" in done.stdout


@needs_bash
def test_script_fails_without_the_package_directory(tmp_path: Path) -> None:
    done = _run(tmp_path / "нет такого каталога")

    assert done.returncode == 1
    assert "нет каталога" in done.stdout


@needs_bash
def test_script_writes_junitxml_where_it_is_told(tmp_path: Path) -> None:
    done = _run(_package(tmp_path, "def test_ok():\n    assert True\n"), str(tmp_path / "junit"))

    assert done.returncode == 0, done.stdout + done.stderr
    assert (tmp_path / "junit" / "pytest.xml").is_file()
