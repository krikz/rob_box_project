"""setup_node.sh ставит на новую плату список ключей ssh из репозитория (#5400).

Без шага новая плата знает только ключ, с которым на неё вошли в первый раз: выкатка по ключу на неё не вошла
бы. На работающей плате тот же список держит равным чекауту scripts/deploy/sync_host_files.sh.

setup_node.sh подключается с ROBBOX_SETUP_SOURCE_ONLY=1 (только функции), домашний каталог временный. Сам
установщик здесь подставной - что он принимает и как заменяет файл, проверяет
scripts/deploy/tests/test_install_authorized_keys.py. Без сети, без root.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
SETUP = REPO / "scripts" / "setup" / "setup_node.sh"
INSTALLER = Path("host") / "common" / "ssh" / "install_authorized_keys.sh"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

HARNESS = r"""
set -e
ROBBOX_SETUP_SOURCE_ONLY=1 source "$SETUP"
NODE_TYPE="$ROLE"
setup_authorized_keys
"""


def _run(tmp_path: Path, role: str = "main", installer: str | None = "exit 0") -> subprocess.CompletedProcess:
    if installer is not None:
        fake = tmp_path / "rob_box_project" / INSTALLER
        fake.parent.mkdir(parents=True)
        fake.write_text(f'echo "$*" >> "$HOME/calls.log"\n{installer}\n', encoding="utf-8")
    env = {
        "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
        "HOME": str(tmp_path),
        "SETUP": str(SETUP),
        "ROLE": role,
    }
    return subprocess.run(
        ["bash", "-c", HARNESS], env=env, capture_output=True, text=True, encoding="utf-8", timeout=60
    )


def _calls(tmp_path: Path) -> list[str]:
    log = tmp_path / "calls.log"
    return log.read_text(encoding="utf-8").splitlines() if log.exists() else []


@pytest.mark.parametrize("role", ["main", "vision", "sound"])
def test_every_board_gets_the_list_into_the_home_of_the_current_user(tmp_path, role):
    result = _run(tmp_path, role)

    assert result.returncode == 0, result.stdout + result.stderr
    assert _calls(tmp_path) == [f"--dst {tmp_path}/.ssh/authorized_keys"]
    assert "ключ не из списка сюда больше не войдёт" in result.stdout


@pytest.mark.parametrize("role", ["manipulator", "custom"])
def test_other_nodes_keep_their_own_keys(tmp_path, role):
    """Список - для плат робота: на чужом узле он закрыл бы вход хозяину."""
    result = _run(tmp_path, role)

    assert result.returncode == 0, result.stdout + result.stderr
    assert _calls(tmp_path) == []


def test_refused_list_is_a_warning_and_the_setup_goes_on(tmp_path):
    result = _run(tmp_path, installer="exit 1")

    assert result.returncode == 0, result.stdout + result.stderr
    assert "не установлен — остался прежним" in result.stdout
    assert "больше не войдёт" not in result.stdout


def test_missing_installer_is_a_warning(tmp_path):
    result = _run(tmp_path, installer=None)

    assert result.returncode == 0, result.stdout + result.stderr
    assert "не найден — список ключей ssh остался прежним" in result.stdout


def test_installer_lies_where_the_step_looks_for_it():
    assert (REPO / INSTALLER).is_file()
    assert f"$HOME/rob_box_project/{INSTALLER.as_posix()}" in SETUP.read_text(encoding="utf-8")


def test_setup_calls_the_step():
    text = SETUP.read_text(encoding="utf-8")
    main_body = re.search(r"(?ms)^main\(\) \{\n(.*?)^\}", text).group(1)
    assert re.search(r"(?m)^\s+setup_authorized_keys$", main_body)
