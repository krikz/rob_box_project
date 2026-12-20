"""Замок выкаток на роботе (#6302): ``scripts/deploy/check_deploy_freeze.sh``.

После испытания Lyrical робот живёт на ветке испытания до решения владельца. Файл ``/etc/rob_box/deploy-freeze`` на
Main Pi называет ветки, с которых выкатка разрешена (``allow: <шаблон>``), и причину (``reason: …``). Скрипт читает
файл командой «до Main Pi» и сравнивает ветку запуска на раннере.

Здесь «Main Pi» — тот же bash: команда до платы — ``bash -c``, файл замка — во временном каталоге
(``DEPLOY_FREEZE_FILE``). Выход: 0 — замка нет или ветка разрешена, 1 — отказ замка, 2 — плата не ответила.
"""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT = REPO_ROOT / "scripts" / "deploy" / "check_deploy_freeze.sh"

pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

FREEZE = """# Замок после испытания Lyrical (#6302)
reason: робот на Lyrical до решения владельца
reason: слово координатора 20.12.2026 14:09Z
allow: trial/lyrical-*
allow: rollback/humble-2026-12-20
# allow: develop
"""


def _run(tmp_path: Path, ref: str, freeze: str | None, *board: str) -> subprocess.CompletedProcess[str]:
    path = tmp_path / "deploy-freeze"
    if freeze is not None:
        path.write_text(freeze, encoding="utf-8", newline="")
    command = list(board) or ["bash", "-c"]
    return subprocess.run(
        ["bash", str(SCRIPT), ref, *command],
        env={**os.environ, "DEPLOY_FREEZE_FILE": str(path)},
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=30,
    )


def test_no_freeze_file_lets_any_branch_through(tmp_path: Path) -> None:
    done = _run(tmp_path, "develop", None)
    assert done.returncode == 0, done.stdout + done.stderr
    assert "Замка выкаток нет" in done.stdout


@pytest.mark.parametrize("ref", ["trial/lyrical-f067df2", "trial/lyrical-0f996a7", "rollback/humble-2026-12-20"])
def test_allowed_branches_pass_and_name_the_reason(tmp_path: Path, ref: str) -> None:
    done = _run(tmp_path, ref, FREEZE)
    assert done.returncode == 0, done.stdout + done.stderr
    assert f"ветка '{ref}' разрешена" in done.stdout
    assert "робот на Lyrical до решения владельца; слово координатора" in done.stdout


@pytest.mark.parametrize("ref", ["develop", "feature/lyrical", "rollback/humble-2026-12-21", "trial/humble-1"])
def test_other_branches_are_refused_with_reason_and_allowed_list(tmp_path: Path, ref: str) -> None:
    done = _run(tmp_path, ref, FREEZE)
    assert done.returncode == 1, done.stdout + done.stderr
    assert "::error title=Замок выкаток (#6302)::" in done.stdout
    assert f"Ветка '{ref}' не разрешена" in done.stdout
    assert "Причина: робот на Lyrical до решения владельца" in done.stdout
    assert "Разрешены ветки: trial/lyrical-* rollback/humble-2026-12-20" in done.stdout
    assert "до каких-либо действий на Pi" in done.stdout


def test_commented_allow_line_does_not_open_the_branch(tmp_path: Path) -> None:
    done = _run(tmp_path, "develop", FREEZE)
    assert done.returncode == 1


def test_freeze_without_allow_lines_closes_every_branch(tmp_path: Path) -> None:
    done = _run(tmp_path, "trial/lyrical-f067df2", "reason: стоп всем выкаткам\n")
    assert done.returncode == 1
    assert "Разрешённых веток в замке нет" in done.stdout
    assert "Причина: стоп всем выкаткам" in done.stdout


def test_empty_freeze_file_is_a_freeze(tmp_path: Path) -> None:
    done = _run(tmp_path, "develop", "")
    assert done.returncode == 1
    assert "Разрешённых веток в замке нет" in done.stdout


def test_windows_line_endings_in_the_file_still_work(tmp_path: Path) -> None:
    crlf = FREEZE.replace("\n", "\r\n")
    assert _run(tmp_path, "trial/lyrical-f067df2", crlf).returncode == 0
    assert _run(tmp_path, "develop", crlf).returncode == 1


def test_ssh_warning_in_stdout_before_the_marker_is_ignored(tmp_path: Path) -> None:
    noisy = 'echo "Warning: Permanently added [192.168.2.121]:2220 to the list of known hosts."; exec bash -c "$1"'
    done = _run(tmp_path, "develop", FREEZE, "bash", "-c", noisy, "board")
    assert done.returncode == 1, done.stdout + done.stderr
    done = _run(tmp_path, "trial/lyrical-f067df2", FREEZE, "bash", "-c", noisy, "board")
    assert done.returncode == 0, done.stdout + done.stderr


def test_silent_board_is_a_failure_not_a_pass(tmp_path: Path) -> None:
    done = _run(tmp_path, "develop", None, "false")
    assert done.returncode == 2
    assert "Не удалось прочитать замок выкаток" in done.stdout


def test_board_answer_without_marker_is_a_failure(tmp_path: Path) -> None:
    done = _run(tmp_path, "develop", None, "echo", "connection reset")
    assert done.returncode == 2


def test_the_branch_name_never_goes_to_the_board(tmp_path: Path) -> None:
    """Сравнение идёт на раннере: имя ветки в команду платы не подставляется."""
    seen = tmp_path / "board_command"
    recorder = f'printf "%s" "$1" > {seen}; exec bash -c "$1"'
    done = _run(tmp_path, "evil';touch pwned;'", FREEZE, "bash", "-c", recorder, "board")
    assert done.returncode == 1
    assert "evil" not in seen.read_text(encoding="utf-8")
    assert not (tmp_path / "pwned").exists()


@pytest.mark.parametrize("args", [[], ["develop"], ["", "bash", "-c"]])
def test_wrong_call_stops_the_deploy(args: list[str]) -> None:
    done = subprocess.run(["bash", str(SCRIPT), *args], capture_output=True, text=True, timeout=30)
    assert done.returncode == 2
