"""setup_node.sh ставит на новую плату файл needrestart «только список» (#5364).

Без файла Ubuntu после автоматического обновления библиотек сама перезапускает службы. Замер 10.12.2026,
Vision Pi: сеть, время, containerd и служба Hailo перезапущены за две секунды на работающем роботе.

setup_node.sh подключается с ROBBOX_SETUP_SOURCE_ONLY=1 (только функции), sudo подменён функцией, каталог
needrestart — во временном каталоге (ROBBOX_NEEDRESTART_DIR). Без сети, без root.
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
SOURCE = REPO / "host" / "common" / "needrestart" / "50-robbox.conf"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

HARNESS = r"""
set -e
ROBBOX_SETUP_SOURCE_ONLY=1 source "$SETUP"
sudo() { echo "sudo $*" >> "$SUDO_LOG"; if [ -n "${SUDO_FAILS:-}" ]; then return 1; fi; "$@"; }
setup_needrestart
"""


def _run(tmp_path: Path, checkout: bool = True, **env_extra: str) -> subprocess.CompletedProcess:
    if checkout:
        target = tmp_path / "rob_box_project" / "host" / "common" / "needrestart"
        target.mkdir(parents=True, exist_ok=True)
        shutil.copy(SOURCE, target / SOURCE.name)
    env = {
        "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
        "HOME": str(tmp_path),
        "SETUP": str(SETUP),
        "ROBBOX_NEEDRESTART_DIR": str(tmp_path / "conf.d"),
        "SUDO_LOG": str(tmp_path / "sudo.log"),
        **env_extra,
    }
    return subprocess.run(["bash", "-c", HARNESS], env=env, capture_output=True, text=True, encoding="utf-8", timeout=60)


def test_file_is_installed_into_the_needrestart_directory(tmp_path):
    (tmp_path / "conf.d").mkdir()

    result = _run(tmp_path)

    assert result.returncode == 0, result.stdout + result.stderr
    installed = tmp_path / "conf.d" / "50-robbox.conf"
    assert installed.read_bytes() == SOURCE.read_bytes()
    assert oct(installed.stat().st_mode & 0o777) == "0o644"
    assert "службы сами не перезапускаются" in result.stdout


def test_board_without_needrestart_is_left_alone(tmp_path):
    result = _run(tmp_path)

    assert result.returncode == 0, result.stdout + result.stderr
    assert not (tmp_path / "conf.d").exists(), "каталог чужой программы скрипт не создаёт"
    assert not (tmp_path / "sudo.log").exists()
    assert "настраивать нечего" in result.stdout


def test_failed_install_is_a_warning_that_says_what_follows(tmp_path):
    """Настройка узла идёт дальше, но оператор видит, чем это кончится."""
    (tmp_path / "conf.d").mkdir()

    result = _run(tmp_path, SUDO_FAILS="1")

    assert result.returncode == 0, result.stdout + result.stderr
    assert not (tmp_path / "conf.d" / "50-robbox.conf").exists()
    assert "Ubuntu сама перезапустит службы" in result.stdout


def test_missing_source_is_a_warning(tmp_path):
    (tmp_path / "conf.d").mkdir()

    result = _run(tmp_path, checkout=False)

    assert result.returncode == 0, result.stdout + result.stderr
    assert "не найден" in result.stdout
    assert not (tmp_path / "conf.d" / "50-robbox.conf").exists()


def test_setup_calls_the_step_for_every_node():
    """Шаг стоит в main(), а не в ветке одной роли: needrestart есть на всех трёх платах."""
    text = SETUP.read_text(encoding="utf-8")
    main_body = re.search(r"(?ms)^main\(\) \{\n(.*?)^\}", text).group(1)
    assert re.search(r"(?m)^\s+setup_needrestart$", main_body)
