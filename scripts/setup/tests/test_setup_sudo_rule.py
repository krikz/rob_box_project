"""setup_node.sh ставит на новую плату правило sudo для выкатки (#5400).

Пароля sudo у выкатки нет: без правила она останавливается на первой проверке и плату не трогает.

setup_node.sh подключается с ROBBOX_SETUP_SOURCE_ONLY=1 (только функции), sudo и visudo подменены функциями, каталог
/etc/sudoers.d — во временном каталоге (ROBBOX_SUDOERS_DIR). Без сети, без root.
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
SOURCE = REPO / "host" / "common" / "sudo" / "robbox-ros2"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

HARNESS = r"""
set -e
ROBBOX_SETUP_SOURCE_ONLY=1 source "$SETUP"
sudo() { echo "sudo $*" >> "$SUDO_LOG"; "$@"; }
visudo() { [ -z "${VISUDO_REJECTS:-}" ]; }
NODE_TYPE="$ROLE"
setup_sudo_rule
"""


def _run(tmp_path: Path, role: str = "sound", checkout: bool = True, **env_extra: str) -> subprocess.CompletedProcess:
    if checkout:
        target = tmp_path / "rob_box_project" / "host" / "common" / "sudo"
        target.mkdir(parents=True)
        shutil.copy(SOURCE, target / SOURCE.name)
    (tmp_path / "sudoers.d").mkdir()
    env = {
        "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
        "HOME": str(tmp_path),
        "SETUP": str(SETUP),
        "ROLE": role,
        "ROBBOX_SUDOERS_DIR": str(tmp_path / "sudoers.d"),
        "SUDO_LOG": str(tmp_path / "sudo.log"),
        **env_extra,
    }
    return subprocess.run(
        ["bash", "-c", HARNESS], env=env, capture_output=True, text=True, encoding="utf-8", timeout=60
    )


@pytest.mark.parametrize("role", ["main", "vision", "sound"])
def test_rule_is_read_by_visudo_and_installed(tmp_path, role):
    result = _run(tmp_path, role)

    assert result.returncode == 0, result.stdout + result.stderr
    installed = tmp_path / "sudoers.d" / "robbox-ros2"
    assert installed.read_bytes() == SOURCE.read_bytes()
    assert oct(installed.stat().st_mode & 0o777) == "0o440"
    calls = (tmp_path / "sudo.log").read_text(encoding="utf-8").splitlines()
    assert [call.split()[1] for call in calls] == ["visudo", "install"]


def test_rejected_rule_is_not_installed_and_the_warning_says_what_follows(tmp_path):
    result = _run(tmp_path, VISUDO_REJECTS="1")

    assert result.returncode == 0, result.stdout + result.stderr
    assert list((tmp_path / "sudoers.d").iterdir()) == []
    assert "Правило sudo не установлено — выкатка не пройдёт" in result.stdout


def test_missing_source_is_a_warning(tmp_path):
    result = _run(tmp_path, checkout=False)

    assert result.returncode == 0, result.stdout + result.stderr
    assert "не найден" in result.stdout
    assert list((tmp_path / "sudoers.d").iterdir()) == []


def test_node_that_the_deploy_does_not_visit_keeps_its_sudo(tmp_path):
    result = _run(tmp_path, "manipulator")

    assert result.returncode == 0, result.stdout + result.stderr
    assert list((tmp_path / "sudoers.d").iterdir()) == []


def test_setup_calls_the_step():
    main_body = re.search(r"(?ms)^main\(\) \{\n(.*?)^\}", SETUP.read_text(encoding="utf-8")).group(1)
    assert re.search(r"(?m)^\s+setup_sudo_rule$", main_body)
