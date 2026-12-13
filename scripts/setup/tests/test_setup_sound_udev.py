"""setup_node.sh ставит на Sound Pi правило udev платы датчиков из чекаута (#5611).

Правило даёт плате постоянное имя /dev/sensor_hub, которое монтирует сервис sensor-bridge. Раньше текст правила
был зашит в setup_node.sh и знал только TTL-USB конвертеры; теперь он один - host/sound/udev/ - и тот же файл
на работающей плате держит равным чекауту scripts/deploy/sync_host_files.sh.

setup_node.sh подключается с ROBBOX_SETUP_SOURCE_ONLY=1 (только функции), sudo и udevadm подменены функциями,
каталог правил - во временном каталоге (ROBBOX_UDEV_RULES_DIR). Без сети, без root.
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
SOURCE = REPO / "host" / "sound" / "udev" / "99-robbox-sensor-hub.rules"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

HARNESS = r"""
set -e
ROBBOX_SETUP_SOURCE_ONLY=1 source "$SETUP"
udevadm() { echo "udevadm $*" >> "$CALL_LOG"; }
sudo() {
    echo "sudo $*" >> "$CALL_LOG"
    if [ -n "${SUDO_FAILS:-}" ] && [ "$1" = install ]; then return 1; fi
    "$@"
}
setup_sound_udev
"""


def _run(tmp_path: Path, checkout: bool = True, **env_extra: str) -> subprocess.CompletedProcess:
    if checkout:
        target = tmp_path / "rob_box_project" / "host" / "sound" / "udev"
        target.mkdir(parents=True, exist_ok=True)
        shutil.copy(SOURCE, target / SOURCE.name)
    rules = tmp_path / "rules.d"
    rules.mkdir(exist_ok=True)
    env = {
        "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
        "HOME": str(tmp_path),
        "SETUP": str(SETUP),
        "ROBBOX_UDEV_RULES_DIR": str(rules),
        "CALL_LOG": str(tmp_path / "calls.log"),
        **env_extra,
    }
    return subprocess.run(["bash", "-c", HARNESS], env=env, capture_output=True, text=True, encoding="utf-8", timeout=60)


def _calls(tmp_path: Path) -> list[str]:
    log = tmp_path / "calls.log"
    return log.read_text(encoding="utf-8").splitlines() if log.exists() else []


def test_rule_from_the_checkout_is_installed_and_udev_rereads_the_rules(tmp_path):
    result = _run(tmp_path)

    assert result.returncode == 0, result.stdout + result.stderr
    installed = tmp_path / "rules.d" / "99-robbox-sensor-hub.rules"
    assert installed.read_bytes() == SOURCE.read_bytes()
    assert oct(installed.stat().st_mode & 0o777) == "0o644"
    assert [call for call in _calls(tmp_path) if call.startswith("udevadm")] == [
        "udevadm control --reload-rules",
        "udevadm trigger",
    ]
    assert "udev-правило установлено/обновлено" in result.stdout


def test_rule_written_by_an_older_setup_is_replaced(tmp_path):
    """Правило до модуля YD-RP2040 знало только конвертеры: «файл есть - пропускаю» оставило бы плату без имени."""
    rules = tmp_path / "rules.d"
    rules.mkdir()
    (rules / "99-robbox-sensor-hub.rules").write_text(
        'SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="sensor_hub", MODE="0666"\n',
        encoding="utf-8",
    )

    result = _run(tmp_path)

    assert result.returncode == 0, result.stdout + result.stderr
    assert (rules / "99-robbox-sensor-hub.rules").read_bytes() == SOURCE.read_bytes()
    assert '"2e8a"' in (rules / "99-robbox-sensor-hub.rules").read_text(encoding="utf-8")


def test_rule_that_matches_is_left_alone(tmp_path):
    rules = tmp_path / "rules.d"
    rules.mkdir()
    shutil.copy(SOURCE, rules / SOURCE.name)

    result = _run(tmp_path)

    assert result.returncode == 0, result.stdout + result.stderr
    assert "уже актуально" in result.stdout
    assert _calls(tmp_path) == [], "ни sudo, ни udevadm не нужны"


def test_missing_source_is_a_warning(tmp_path):
    result = _run(tmp_path, checkout=False)

    assert result.returncode == 0, result.stdout + result.stderr
    assert "не найден" in result.stdout
    assert not (tmp_path / "rules.d" / "99-robbox-sensor-hub.rules").exists()
    assert _calls(tmp_path) == []


def test_failed_install_is_a_warning_that_says_what_follows(tmp_path):
    """Настройка узла идёт дальше, но оператор видит, чем это кончится."""
    result = _run(tmp_path, SUDO_FAILS="1")

    assert result.returncode == 0, result.stdout + result.stderr
    assert not (tmp_path / "rules.d" / "99-robbox-sensor-hub.rules").exists()
    assert "не будет имени /dev/sensor_hub" in result.stdout
    assert not [call for call in _calls(tmp_path) if "udevadm" in call], "правила не перечитываются без файла"


def test_rule_text_lives_in_one_place():
    """Текста правила в setup_node.sh больше нет: USB-номера перечислены только в host/sound/udev."""
    text = SETUP.read_text(encoding="utf-8")
    assert "idVendor" not in text
    assert "host/sound/udev/99-robbox-sensor-hub.rules" in text


def test_sound_node_setup_calls_the_step():
    text = SETUP.read_text(encoding="utf-8")
    body = re.search(r"(?ms)^setup_sound_node\(\) \{\n(.*?)^\}", text).group(1)
    assert re.search(r"(?m)^\s+setup_sound_udev$", body)
