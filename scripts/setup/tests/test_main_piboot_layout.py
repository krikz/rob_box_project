"""Main Pi на Ubuntu 26.04: загрузку ведёт piboot-try, раскладка /boot/firmware другая (#5369).

Что меняет piboot-try (пакет 1.1ubuntu0.1, прочитан 10.12.2026; на плате робота до обновления не запускался):

* ядро, initrd, cmdline.txt, dtb и оверлеи переезжают из /boot/firmware в /boot/firmware/current/;
* config.txt остаётся на месте, в его начало дописаны ``os_prefix=current/`` и ``[tryboot] os_prefix=new/``,
  в конец — ``dtparam=watchdog=on``;
* новое ядро кладётся в /boot/firmware/new/ и один раз загружается на пробу. Годится ли оно, решает
  /etc/flash-kernel/piboot-validate: код не 0 — плата возвращается на прежнее ядро.

Здесь проверяется наша сторона: host/main/piboot-validate принимает ядро только с сетевой картой и двумя
шинами CAN; установщик ставит его только там, где есть piboot-try; оверлеи CAN находятся в config.txt после
переезда. Скрипты идут через sh и bash, ip и sleep — фейки в PATH. Без сети, без root.
"""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest
import test_main_can_overlays as board  # соседний файл тестов: снимки config.txt и запуск установщика

REPO = Path(__file__).resolve().parents[3]
VALIDATE = REPO / "host" / "main" / "piboot-validate"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

#: Что дописывает /usr/share/flash-kernel/migrate-config пакета piboot-try 1.1ubuntu0.1. Снято прогоном этого
#: скрипта на config.txt Main Pi 10.12.2026: начало файла и одна строка в конце, середина не меняется.
MIGRATED_PREFIX = "[all]\nos_prefix=current/\n\n[tryboot]\nos_prefix=new/\n\n"
MIGRATED_SUFFIX = "dtparam=watchdog=on\n"
MIGRATED_MAIN_CONFIG = MIGRATED_PREFIX + board.LIVE_MAIN_CONFIG + MIGRATED_SUFFIX

#: Скрипт из пакета: всегда «ядро годится».
PACKAGE_VALIDATE = "#!/bin/sh\n\nset -e\n\ntrue\n"

# ip: интерфейс «есть», если его имя записано в $PRESENT. sleep не ждёт, а считает секунды и на
# секунде $APPEARS_AT дописывает в $PRESENT имена из $APPEARS (драйвер догрузился).
FAKE_IP = """#!/bin/sh
[ "$1" = link ] && [ "$2" = show ] || exit 2
grep -qx "$3" "$PRESENT"
"""
FAKE_SLEEP = """#!/bin/sh
echo tick >> "$TICKS"
if [ -n "${APPEARS:-}" ] && [ "$(wc -l < "$TICKS")" -ge "${APPEARS_AT:-1}" ]; then
    for name in $APPEARS; do echo "$name" >> "$PRESENT"; done
fi
"""


def run_validate(tmp_path: Path, present: list[str], **env_extra: str) -> tuple[subprocess.CompletedProcess, int]:
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    for name, body in (("ip", FAKE_IP), ("sleep", FAKE_SLEEP)):
        (fake_bin / name).write_text(body, encoding="utf-8")
        (fake_bin / name).chmod(0o755)
    present_file = tmp_path / "present"
    present_file.write_text("".join(f"{name}\n" for name in present), encoding="ascii")
    ticks = tmp_path / "ticks"
    ticks.write_text("", encoding="ascii")
    env = {
        "PATH": f"{fake_bin}:{os.environ.get('PATH', '/usr/bin:/bin')}",
        "PRESENT": str(present_file),
        "TICKS": str(ticks),
        **env_extra,
    }
    result = subprocess.run(
        ["sh", str(VALIDATE)], env=env, capture_output=True, text=True, encoding="utf-8", timeout=60
    )
    return result, len(ticks.read_text(encoding="ascii").splitlines())


# --------------------------------------------------------------------------- host/main/piboot-validate


def test_kernel_with_network_and_both_can_buses_is_accepted(tmp_path):
    result, waited = run_validate(tmp_path, ["eth0", "can0", "can1", "wlan0"])

    assert result.returncode == 0, result.stdout + result.stderr
    assert waited == 0
    assert "eth0 can0 can1" in result.stdout and "принято" in result.stdout


@pytest.mark.parametrize("missing", ["can0", "can1"])
def test_kernel_without_a_can_bus_is_rejected(tmp_path, missing):
    """Ядро без драйвера шилда: can0 или can1 нет — плата должна вернуться на прежнее ядро."""
    present = [name for name in ("eth0", "can0", "can1") if name != missing]

    result, waited = run_validate(tmp_path, present, PIBOOT_VALIDATE_WAIT_S="3")

    assert result.returncode == 1, result.stdout + result.stderr
    assert waited == 3, "ждать надо ровно заданный срок"
    assert f"интерфейса {missing} нет" in result.stderr
    assert "не принято" in result.stderr


def test_kernel_without_a_network_card_is_rejected(tmp_path):
    result, _ = run_validate(tmp_path, ["can0", "can1", "wlan0"], PIBOOT_VALIDATE_WAIT_S="2")

    assert result.returncode == 1
    assert "eth0|end0" in result.stderr


def test_wired_card_named_end0_counts(tmp_path):
    """Имя проводной карты даёт udev, не ядро: end0 вместо eth0 ядро не бракует."""
    result, waited = run_validate(tmp_path, ["end0", "can0", "can1"])

    assert result.returncode == 0, result.stdout + result.stderr
    assert waited == 0
    assert "end0 can0 can1" in result.stdout


def test_bus_that_appears_while_the_driver_loads_is_waited_for(tmp_path):
    """Служба стартует рано: mcp251x ещё грузится. Интерфейс, появившийся на пятой секунде, принят."""
    result, waited = run_validate(tmp_path, ["eth0"], APPEARS="can0 can1", APPEARS_AT="5")

    assert result.returncode == 0, result.stdout + result.stderr
    assert waited == 5


def test_bad_wait_value_is_an_error_not_an_accepted_kernel(tmp_path):
    result, waited = run_validate(tmp_path, ["eth0", "can0", "can1"], PIBOOT_VALIDATE_WAIT_S="thirty")

    assert result.returncode == 2
    assert waited == 0
    assert "PIBOOT_VALIDATE_WAIT_S" in result.stderr


def test_script_is_plain_sh_and_executable():
    """Службу piboot-try-validate запускает /bin/sh пакета; на плате это dash."""
    text = VALIDATE.read_text(encoding="utf-8")

    assert text.startswith("#!/bin/sh\n")
    assert os.access(VALIDATE, os.X_OK) or os.name != "posix"
    for bashism in ("[[", "local ", "function ", "<<<", "${!"):
        assert bashism not in text, f"в скрипте для sh есть «{bashism}»"


# --------------------------------------------------------------------------- установщик


def test_installer_replaces_the_package_script_and_keeps_its_copy(tmp_path):
    """Плата с piboot-try: наш скрипт встаёт на место, скрипт пакета остаётся рядом как .dist."""
    flash_kernel = tmp_path / "flash-kernel"
    flash_kernel.mkdir()
    (flash_kernel / "piboot-validate").write_text(PACKAGE_VALIDATE, encoding="utf-8")

    result, _, _ = board.run_installer(tmp_path, board.LIVE_MAIN_CONFIG)

    assert result.returncode == 0, result.stdout + result.stderr
    installed = flash_kernel / "piboot-validate"
    assert installed.read_bytes() == VALIDATE.read_bytes()
    assert os.access(installed, os.X_OK)
    assert (flash_kernel / "piboot-validate.dist").read_text(encoding="utf-8") == PACKAGE_VALIDATE


def test_installer_second_run_does_not_overwrite_the_package_copy(tmp_path):
    flash_kernel = tmp_path / "flash-kernel"
    flash_kernel.mkdir()
    (flash_kernel / "piboot-validate").write_bytes(VALIDATE.read_bytes())
    (flash_kernel / "piboot-validate.dist").write_text(PACKAGE_VALIDATE, encoding="utf-8")

    result, _, _ = board.run_installer(tmp_path, board.LIVE_MAIN_CONFIG)

    assert result.returncode == 0, result.stdout + result.stderr
    assert (flash_kernel / "piboot-validate.dist").read_text(encoding="utf-8") == PACKAGE_VALIDATE
    assert "piboot-validate уже наш" in result.stdout


def test_installer_on_a_board_without_piboot_try_skips_the_step(tmp_path):
    """Ubuntu 24.04 и 25.04: каталога /etc/flash-kernel с piboot-validate нет — ничего не создаётся."""
    result, _, _ = board.run_installer(tmp_path, board.LIVE_MAIN_CONFIG)

    assert result.returncode == 0, result.stdout + result.stderr
    assert not (tmp_path / "flash-kernel").exists()
    assert "нет piboot-try" in result.stdout
    assert "Installation complete" in result.stdout


# --------------------------------------------------------------------------- config.txt после переезда


def test_can_overlays_are_found_in_the_config_migrated_by_piboot_try(tmp_path):
    """После переезда на piboot-try строки оверлеев CAN на месте: скрипт их находит и файл не трогает."""
    config = tmp_path / "config.txt"
    config.write_text(MIGRATED_MAIN_CONFIG, encoding="utf-8")

    result = subprocess.run(
        ["bash", str(board.SCRIPT), str(config)], capture_output=True, text=True, encoding="utf-8", timeout=60
    )

    assert result.returncode == board.UNCHANGED, result.stdout + result.stderr
    assert config.read_text(encoding="utf-8") == MIGRATED_MAIN_CONFIG


def test_migration_keeps_every_line_that_was_in_effect():
    """os_prefix и watchdog — единственное, что переезд добавляет к действующим строкам платы."""
    before = board.effective_lines(board.LIVE_MAIN_CONFIG)
    after = board.effective_lines(MIGRATED_MAIN_CONFIG)

    assert after == ["os_prefix=current/", *before, "dtparam=watchdog=on"]
