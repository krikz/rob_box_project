"""Оверлеи CAN-шилда Main Pi на чистой карте (#5369).

Main Pi ведёт моторы через CAN-шилд на двух MCP2515. Интерфейсы can0 и can1 создаёт ядро по строкам dtoverlay
в /boot/firmware/config.txt. До #5369 эти строки на новую карту писал человек по документу, а документ называл
не те номера прерываний, что стоят на работающей плате.

host/main/ensure_can_overlays.sh дописывает недостающие строки; host/main/install_host_scripts.sh зовёт его и,
если строки дописаны, ставит сервис без запуска и просит перезагрузку.

Файлы config.txt здесь — снимки с плат робота 10.12.2026: Main Pi (Ubuntu 25.04) и начало файла Vision Pi и
Sound Pi (Ubuntu 24.04; до строки `[all]` в конце оно совпадает с Main Pi). Скрипты идут через bash, systemctl и
ip — фейки в PATH. Без сети, без root.
"""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "host" / "main" / "ensure_can_overlays.sh"
INSTALLER = REPO / "host" / "main" / "install_host_scripts.sh"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

#: config.txt образа Ubuntu Server для Raspberry Pi: файл Main Pi без трёх последних строк.
STOCK_CONFIG = """[all]
arm_64bit=1
kernel=vmlinuz
cmdline=cmdline.txt
initramfs initrd.img followkernel

# Enable the audio output, I2C and SPI interfaces on the GPIO header. As these
# parameters related to the base device-tree they must appear *before* any
# other dtoverlay= specification
dtparam=audio=on
dtparam=i2c_arm=on
dtparam=spi=on

# Comment out the following line if the edges of the desktop appear outside
# the edges of your display
disable_overscan=1

# If you have issues with audio, you may try uncommenting the following line
# which forces the HDMI output into HDMI mode instead of DVI (which doesn't
# support audio output)
#hdmi_drive=2

# Enable the KMS ("full" KMS) graphics overlay, leaving GPU memory as the
# default (the kernel is in control of graphics memory with full KMS)
dtoverlay=vc4-kms-v3d
disable_fw_kms_setup=1

# Enable the serial pins
enable_uart=1

# Autoload overlays for any recognized cameras or displays that are attached
# to the CSI/DSI ports. Please note this is for libcamera support, *not* for
# the legacy camera stack
camera_auto_detect=1
display_auto_detect=1

# Config settings specific to arm64
dtoverlay=dwc2

[pi4]
max_framebuffers=2
arm_boost=1

[pi3+]
# Use a smaller contiguous memory area, specifically on the 3A+ to avoid an
# OOM oops on boot. The 3B+ is also affected by this section, but it shouldn't
# cause any issues on that board
dtoverlay=vc4-kms-v3d,cma-128

[pi02]
# The Zero 2W is another 512MB board which is occasionally affected by the same
# OOM oops on boot.
dtoverlay=vc4-kms-v3d,cma-128

[cm4]
# Enable the USB2 outputs on the IO board (assuming your CM4 is plugged into
# such a board)
dtoverlay=dwc2,dr_mode=host

[all]
"""

#: Три последние строки файла работающего Main Pi, в его порядке.
CAN_OVERLAYS = [
    "dtoverlay=mcp2515-can1,oscillator=16000000,interrupt=25",
    "dtoverlay=mcp2515-can0,oscillator=16000000,interrupt=23",
    "dtoverlay=spi-bcm2835-overlay",
]
LIVE_MAIN_CONFIG = STOCK_CONFIG + "\n".join(CAN_OVERLAYS) + "\n"

UNCHANGED, WRITTEN, STOPPED = 0, 10, 2


def effective_lines(text: str) -> list[str]:
    """Строки config.txt, которые действуют на любой плате: до первого фильтра и под [all]."""
    lines, in_effect = [], True
    for raw in text.splitlines():
        line = raw.strip()
        if line.startswith("["):
            in_effect = line == "[all]"
        elif line and not line.startswith("#") and in_effect:
            lines.append(line)
    return lines


def run_script(config: Path) -> subprocess.CompletedProcess:
    return subprocess.run(
        ["bash", str(SCRIPT), str(config)], capture_output=True, text=True, encoding="utf-8", timeout=60
    )


def write_config(tmp_path: Path, text: str) -> Path:
    config = tmp_path / "config.txt"
    config.write_bytes(text.encode("utf-8"))
    return config


def backup_of(config: Path) -> Path:
    return config.with_name(config.name + ".bak-robbox-can")


# --------------------------------------------------------------------------- ensure_can_overlays.sh


def test_working_main_pi_is_left_alone(tmp_path):
    """Файл работающего Main Pi: все строки на месте, скрипт ничего не пишет."""
    config = write_config(tmp_path, LIVE_MAIN_CONFIG)

    result = run_script(config)

    assert result.returncode == UNCHANGED, result.stdout + result.stderr
    assert config.read_text(encoding="utf-8") == LIVE_MAIN_CONFIG
    assert not backup_of(config).exists()
    assert "уже записаны" in result.stdout


def test_long_file_with_all_lines_is_left_alone(tmp_path):
    """Строки оверлеев в начале, за ними 400 КБ настроек — больше буфера трубы.

    Со связкой `printf … | grep -q` grep выходит на найденной строке, printf получает SIGPIPE, и под pipefail
    строка считается отсутствующей: скрипт дописал бы второй оверлей того же контроллера. На файле обычной длины
    это редкая гонка, на длинном — каждый раз.
    """
    text = LIVE_MAIN_CONFIG + "".join(f"dtparam=robbox_filler_{number:06d}=on\n" for number in range(12500))
    config = write_config(tmp_path, text)

    result = run_script(config)

    assert result.returncode == UNCHANGED, result.stdout + result.stderr
    assert config.read_text(encoding="utf-8") == text
    assert not backup_of(config).exists()


def test_clean_card_gets_the_three_overlay_lines(tmp_path):
    """Чистая карта: dtparam=spi=on уже есть в образе, дописываются три строки оверлеев."""
    config = write_config(tmp_path, STOCK_CONFIG)

    result = run_script(config)

    assert result.returncode == WRITTEN, result.stdout + result.stderr
    written = config.read_text(encoding="utf-8")
    assert written.startswith(STOCK_CONFIG), "прежние строки изменены"
    added = written[len(STOCK_CONFIG) :]
    assert [line for line in added.splitlines() if line and not line.startswith(("#", "["))] == CAN_OVERLAYS
    assert written.count("dtparam=spi=on") == 1
    assert "dtoverlay=\n" not in written, "пустой dtoverlay= нужен только перед дописанным dtparam"
    assert backup_of(config).read_text(encoding="utf-8") == STOCK_CONFIG
    assert "перезагрузите плату" in result.stdout


def test_clean_card_after_the_script_equals_the_working_board(tmp_path):
    """Главная сверка: строки, которые действуют на плате, после скрипта те же, что на работающем Main Pi."""
    config = write_config(tmp_path, STOCK_CONFIG)

    assert run_script(config).returncode == WRITTEN

    assert effective_lines(config.read_text(encoding="utf-8")) == effective_lines(LIVE_MAIN_CONFIG)


def test_second_run_writes_nothing(tmp_path):
    config = write_config(tmp_path, STOCK_CONFIG)
    assert run_script(config).returncode == WRITTEN
    after_first = config.read_bytes()

    second = run_script(config)

    assert second.returncode == UNCHANGED, second.stdout + second.stderr
    assert config.read_bytes() == after_first
    assert backup_of(config).read_text(encoding="utf-8") == STOCK_CONFIG, "копия должна хранить файл до первой записи"


def test_text_written_to_the_boot_file_is_ascii(tmp_path):
    """config.txt читает загрузчик: кириллицу в него не пишем, в том числе в комментариях."""
    config = write_config(tmp_path, STOCK_CONFIG.replace("dtparam=spi=on\n", ""))

    assert run_script(config).returncode == WRITTEN

    assert config.read_bytes().isascii()


def test_other_parameters_of_the_same_controller_stop_the_script(tmp_path):
    """Строка из старого документа (can0 на прерывании 25): две записи одного контроллера не пишем."""
    documented_before = "dtoverlay=mcp2515-can0,oscillator=16000000,interrupt=25\n"
    config = write_config(tmp_path, STOCK_CONFIG + documented_before)

    result = run_script(config)

    assert result.returncode == STOPPED, result.stdout + result.stderr
    assert config.read_text(encoding="utf-8") == STOCK_CONFIG + documented_before
    assert not backup_of(config).exists()
    assert "есть:   dtoverlay=mcp2515-can0,oscillator=16000000,interrupt=25" in result.stderr
    assert "нужна:  dtoverlay=mcp2515-can0,oscillator=16000000,interrupt=23" in result.stderr


@pytest.mark.parametrize("board_filter", ["[pi5]", "[pi4]", "[cm4]", "[none]"])
def test_overlay_under_a_board_filter_stops_the_script(tmp_path, board_filter):
    """Скрипт не знает, действует ли фильтр на этой плате: вторая запись дала бы два описания устройства."""
    text = STOCK_CONFIG + f"{board_filter}\n{CAN_OVERLAYS[0]}\n{CAN_OVERLAYS[1]}\n"
    config = write_config(tmp_path, text)

    result = run_script(config)

    assert result.returncode == STOPPED, result.stdout + result.stderr
    assert config.read_text(encoding="utf-8") == text
    assert f"{board_filter} {CAN_OVERLAYS[0]}" in result.stderr
    assert "Перенесите строку под [all]" in result.stderr


def test_commented_line_is_not_a_line(tmp_path):
    config = write_config(tmp_path, STOCK_CONFIG + "".join(f"#{line}\n" for line in CAN_OVERLAYS))

    result = run_script(config)

    assert result.returncode == WRITTEN, result.stdout + result.stderr
    assert effective_lines(config.read_text(encoding="utf-8")) == effective_lines(LIVE_MAIN_CONFIG)


def test_only_the_missing_line_is_written(tmp_path):
    """Есть can1 и строка spi-bcm2835, нет can0: дописывается одна строка."""
    config = write_config(tmp_path, STOCK_CONFIG + CAN_OVERLAYS[0] + "\n" + CAN_OVERLAYS[2] + "\n")
    before = config.read_text(encoding="utf-8")

    result = run_script(config)

    assert result.returncode == WRITTEN, result.stdout + result.stderr
    added = config.read_text(encoding="utf-8")[len(before) :]
    assert [line for line in added.splitlines() if line and not line.startswith(("#", "["))] == [CAN_OVERLAYS[1]]
    assert "дописано строк: 1" in result.stdout


def test_missing_spi_parameter_goes_first_and_closes_the_previous_overlay(tmp_path):
    """Нет dtparam=spi=on: он пишется перед оверлеями CAN, а перед ним — пустой dtoverlay=.

    Параметр после строки dtoverlay загрузчик сначала ищет в этом оверлее; пустой dtoverlay= возвращает его
    к базовому дереву устройств (документация Raspberry Pi).
    """
    config = write_config(tmp_path, STOCK_CONFIG.replace("dtparam=spi=on\n", ""))
    before = config.read_text(encoding="utf-8")

    result = run_script(config)

    assert result.returncode == WRITTEN, result.stdout + result.stderr
    added = config.read_text(encoding="utf-8")[len(before) :]
    assert [line for line in added.splitlines() if line and not line.startswith(("#", "["))] == [
        "dtoverlay=",
        "dtparam=spi=on",
        *CAN_OVERLAYS,
    ]


def test_lines_start_on_a_new_line_when_the_file_has_no_final_newline(tmp_path):
    config = write_config(tmp_path, STOCK_CONFIG + "usb_max_current_enable=1")

    assert run_script(config).returncode == WRITTEN

    written = config.read_text(encoding="utf-8")
    assert "usb_max_current_enable=1\n" in written
    assert effective_lines(written)[-4:] == ["usb_max_current_enable=1", *CAN_OVERLAYS]


def test_file_with_windows_line_ends_is_read_correctly(tmp_path):
    """Карту могли править на Windows: строки с \\r\\n считаются теми же строками."""
    config = write_config(tmp_path, LIVE_MAIN_CONFIG.replace("\n", "\r\n"))

    result = run_script(config)

    assert result.returncode == UNCHANGED, result.stdout + result.stderr


def test_missing_file_stops_the_script(tmp_path):
    result = run_script(tmp_path / "config.txt")

    assert result.returncode == STOPPED
    assert "нет" in result.stderr
    assert list(tmp_path.iterdir()) == []


@pytest.mark.skipif(hasattr(os, "geteuid") and os.geteuid() == 0, reason="root пишет и в файл без права записи")
def test_file_without_write_permission_stops_the_script(tmp_path):
    config = write_config(tmp_path, STOCK_CONFIG)
    config.chmod(0o444)

    result = run_script(config)

    assert result.returncode == STOPPED, result.stdout + result.stderr
    assert "sudo" in result.stderr
    assert config.read_text(encoding="utf-8") == STOCK_CONFIG
    assert not backup_of(config).exists()


# --------------------------------------------------------------------------- install_host_scripts.sh

FAKE_SYSTEMCTL = """#!/bin/bash
echo "systemctl $*" >> "$COMMAND_LOG"
exit 0
"""
FAKE_IP = """#!/bin/bash
echo "ip $*" >> "$COMMAND_LOG"
exit 1
"""


def run_installer(tmp_path: Path, config_text: str) -> tuple[subprocess.CompletedProcess, Path, list[str]]:
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    for name, body in (("systemctl", FAKE_SYSTEMCTL), ("ip", FAKE_IP)):
        (fake_bin / name).write_text(body, encoding="utf-8")
        (fake_bin / name).chmod(0o755)
    config = write_config(tmp_path, config_text)
    (tmp_path / "systemd").mkdir()
    log = tmp_path / "commands.log"
    env = {
        "PATH": f"{fake_bin}:{os.environ.get('PATH', '/usr/bin:/bin')}",
        "HOME": str(tmp_path),
        "COMMAND_LOG": str(log),
        "ROBBOX_INSTALL_ALLOW_NON_ROOT": "1",
        "ROBBOX_INSTALL_DIR": str(tmp_path / "opt"),
        "ROBBOX_SYSTEMD_DIR": str(tmp_path / "systemd"),
        "ROBBOX_BOOT_CONFIG": str(config),
        # Каталог piboot-try — временный: на машине с Ubuntu 26.04 установщик иначе полез бы в /etc.
        "ROBBOX_FLASH_KERNEL_DIR": str(tmp_path / "flash-kernel"),
    }
    result = subprocess.run(
        ["bash", str(INSTALLER)], env=env, capture_output=True, text=True, encoding="utf-8", timeout=60
    )
    commands = log.read_text(encoding="utf-8").splitlines() if log.exists() else []
    return result, config, commands


def test_installer_on_a_clean_card_enables_the_service_and_asks_for_a_reboot(tmp_path):
    """Чистая карта: оверлеи дописаны, сервис включён, но не запущен — can0 и can1 ещё нет."""
    result, config, commands = run_installer(tmp_path, STOCK_CONFIG)

    assert result.returncode == 0, result.stdout + result.stderr
    assert effective_lines(config.read_text(encoding="utf-8")) == effective_lines(LIVE_MAIN_CONFIG)
    assert (tmp_path / "opt" / "setup_can.sh").is_file()
    assert (tmp_path / "systemd" / "can-setup.service").is_file()
    assert "systemctl enable can-setup.service" in commands
    assert "systemctl start can-setup.service" not in commands, "без интерфейсов запуск сервиса дал бы ошибку"
    assert "ПЕРЕЗАГРУЗИТЕ ПЛАТУ" in result.stdout
    assert "Installation complete" not in result.stdout


def test_installer_on_a_configured_board_starts_the_service(tmp_path):
    """Работающая плата (или карта после перезагрузки): файл не меняется, сервис запускается как раньше."""
    result, config, commands = run_installer(tmp_path, LIVE_MAIN_CONFIG)

    assert result.returncode == 0, result.stdout + result.stderr
    assert config.read_text(encoding="utf-8") == LIVE_MAIN_CONFIG
    assert "systemctl enable can-setup.service" in commands
    assert "systemctl start can-setup.service" in commands
    assert "Installation complete" in result.stdout
    assert "ПЕРЕЗАГРУЗИТЕ" not in result.stdout


def test_installer_stops_before_the_service_when_the_boot_file_needs_a_person(tmp_path):
    documented_before = "dtoverlay=mcp2515-can0,oscillator=16000000,interrupt=25\n"

    result, config, commands = run_installer(tmp_path, STOCK_CONFIG + documented_before)

    assert result.returncode == 1, result.stdout + result.stderr
    assert config.read_text(encoding="utf-8") == STOCK_CONFIG + documented_before
    assert not (tmp_path / "systemd" / "can-setup.service").exists()
    assert not any(command.startswith("systemctl") for command in commands)
    assert "Сервис can-setup не установлен" in result.stdout


def test_installer_without_the_test_switch_still_requires_root():
    """Переключатель для тестов не должен стать умолчанием."""
    text = INSTALLER.read_text(encoding="utf-8")

    assert '[ "$EUID" -ne 0 ] && [ "${ROBBOX_INSTALL_ALLOW_NON_ROOT:-0}" != 1 ]' in text
    assert 'INSTALL_DIR="${ROBBOX_INSTALL_DIR:-/opt/rob_box}"' in text
    assert 'SYSTEMD_DIR="${ROBBOX_SYSTEMD_DIR:-/etc/systemd/system}"' in text


# --------------------------------------------------------------------------- документы


@pytest.mark.parametrize("document", ["host/README.md", "docs/guides/CAN_SETUP.md", "host/main/setup_can.sh"])
def test_documents_name_the_lines_of_the_working_board(document):
    """Документ называл can0 на прерывании 25 и can1 на 24; на работающей плате — 23 и 25."""
    text = (REPO / document).read_text(encoding="utf-8")

    assert "dtoverlay=mcp2515-can0,oscillator=16000000,interrupt=23" in text
    assert "dtoverlay=mcp2515-can1,oscillator=16000000,interrupt=25" in text
    assert "dtoverlay=mcp2515-can0,oscillator=16000000,interrupt=25" not in text
    assert "interrupt=24" not in text
