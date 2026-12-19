"""setup_node.sh включает учёт памяти контейнеров на плате, где загрузчик его запретил (#5352).

Замер 10.12.2026, Main Pi (Ubuntu 25.04, ядро 6.14.0-1019-raspi): в /proc/cmdline стоит cgroup_disable=memory,
контроллера memory нет, `docker stats` и cAdvisor показывают ноль памяти. Параметр cgroup_enable=memory в
/boot/firmware/cmdline.txt отменяет запрет. На Vision Pi и Sound Pi контроллер включён и без параметра.

setup_node.sh подключается с ROBBOX_SETUP_SOURCE_ONLY=1 (только функции), sudo подменён функцией, файлы
ядра — во временном каталоге (ROBBOX_CGROUP_CONTROLLERS, ROBBOX_CMDLINE_FILE). Без сети, без root.

На Ubuntu 26.04 загрузку ведёт piboot-try (#5369): cmdline.txt лежит в /boot/firmware/current/, а новое ядро
ждёт пробной загрузки в /boot/firmware/new/ со своей копией. Эта раскладка проверяется через ROBBOX_BOOT_DIR.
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
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

#: Строки с плат, замер 10.12.2026.
MAIN_CMDLINE = (
    "console=serial0,115200 multipath=off dwc_otg.lpm_enable=0 console=tty1 root=LABEL=writable "
    "rootfstype=ext4 rootwait fixrtc cfg80211.ieee80211_regdom=RU"
)
WITHOUT_MEMORY = "cpuset cpu io hugetlb pids rdma misc dmem\n"
WITH_MEMORY = "cpuset cpu io memory hugetlb pids rdma misc\n"

HARNESS = r"""
set -e
ROBBOX_SETUP_SOURCE_ONLY=1 source "$SETUP"
sudo() { echo "sudo $*" >> "$SUDO_LOG"; if [ -n "${SUDO_FAILS:-}" ]; then return 1; fi; "$@"; }
setup_memory_cgroup
"""


def _run(tmp_path: Path, controllers: str | None, cmdline: bytes | None, **env_extra: str):
    controllers_path = tmp_path / "cgroup.controllers"
    cmdline_path = tmp_path / "cmdline.txt"
    if controllers is not None:
        controllers_path.write_text(controllers, encoding="ascii")
    if cmdline is not None:
        cmdline_path.write_bytes(cmdline)
    env = {
        "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
        "HOME": str(tmp_path),
        "SETUP": str(SETUP),
        "ROBBOX_CGROUP_CONTROLLERS": str(controllers_path),
        "ROBBOX_CMDLINE_FILE": str(cmdline_path),
        "SUDO_LOG": str(tmp_path / "sudo.log"),
        **env_extra,
    }
    result = subprocess.run(
        ["bash", "-c", HARNESS], env=env, capture_output=True, text=True, encoding="utf-8", timeout=60
    )
    return result, cmdline_path


@pytest.mark.parametrize("ending", [b"", b"\n", b"  \n"])
def test_parameter_is_appended_to_the_single_kernel_line(tmp_path, ending):
    """Main Pi 10.12.2026. У Vision и Sound файл без перевода строки в конце, у Main — с переводом."""
    original = MAIN_CMDLINE.encode() + ending

    result, cmdline_path = _run(tmp_path, WITHOUT_MEMORY, original)

    assert result.returncode == 0, result.stdout + result.stderr
    written = cmdline_path.read_bytes()
    assert written.rstrip(b"\n") == MAIN_CMDLINE.encode() + b" cgroup_enable=memory"
    assert written.count(b"\n") == (1 if ending.endswith(b"\n") else 0), "параметр ушёл на вторую строку"
    assert (tmp_path / "cmdline.txt.bak-robbox").read_bytes() == original
    assert "подействует после перезагрузки" in result.stdout


def test_board_with_the_controller_is_left_alone(tmp_path):
    """Vision Pi и Sound Pi: контроллер есть, файл загрузчика не трогается."""
    original = MAIN_CMDLINE.encode()

    result, cmdline_path = _run(tmp_path, WITH_MEMORY, original)

    assert result.returncode == 0, result.stdout + result.stderr
    assert cmdline_path.read_bytes() == original
    assert not (tmp_path / "sudo.log").exists()
    assert "контроллер memory включён" in result.stdout


def test_second_run_before_the_reboot_does_not_append_twice(tmp_path):
    first, cmdline_path = _run(tmp_path, WITHOUT_MEMORY, MAIN_CMDLINE.encode() + b"\n")
    after_first = cmdline_path.read_bytes()

    second, _ = _run(tmp_path, WITHOUT_MEMORY, None)

    assert first.returncode == 0 and second.returncode == 0
    assert cmdline_path.read_bytes() == after_first
    assert after_first.count(b"cgroup_enable=memory") == 1
    assert "уже записан" in second.stdout


def test_similar_word_is_not_taken_for_the_controller(tmp_path):
    """`memory` ищется целым словом: строка контроллеров без него, но с похожим именем."""
    result, cmdline_path = _run(tmp_path, "cpuset cpu io hugetlb pids memory_tiering\n", MAIN_CMDLINE.encode())

    assert result.returncode == 0, result.stdout + result.stderr
    assert cmdline_path.read_bytes().endswith(b" cgroup_enable=memory")


def test_failed_write_is_a_warning_that_says_what_follows(tmp_path):
    original = MAIN_CMDLINE.encode() + b"\n"

    result, cmdline_path = _run(tmp_path, WITHOUT_MEMORY, original, SUDO_FAILS="1")

    assert result.returncode == 0, result.stdout + result.stderr
    assert cmdline_path.read_bytes() == original
    assert "docker память контейнеров не считает" in result.stdout


def test_board_without_the_boot_file_is_a_warning(tmp_path):
    result, cmdline_path = _run(tmp_path, WITHOUT_MEMORY, None)

    assert result.returncode == 0, result.stdout + result.stderr
    assert not cmdline_path.exists()
    assert "не найден" in result.stdout


def test_setup_calls_the_step_for_every_node():
    """Шаг стоит в main(): какое ядро на плате запретит контроллер, роль платы не определяет."""
    text = SETUP.read_text(encoding="utf-8")
    main_body = re.search(r"(?ms)^main\(\) \{\n(.*?)^\}", text).group(1)
    assert re.search(r"(?m)^\s+setup_memory_cgroup$", main_body)


# --------------------------------------------------------------------------- Ubuntu 26.04, piboot-try (#5369)


def _run_boot_dir(tmp_path: Path, files: dict[str, bytes], controllers: str = WITHOUT_MEMORY):
    """Раскладка /boot/firmware во временном каталоге; путь к cmdline.txt функция выбирает сама."""
    boot = tmp_path / "firmware"
    for relative, content in files.items():
        target = boot / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(content)
    boot.mkdir(parents=True, exist_ok=True)
    controllers_path = tmp_path / "cgroup.controllers"
    controllers_path.write_text(controllers, encoding="ascii")
    env = {
        "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
        "HOME": str(tmp_path),
        "SETUP": str(SETUP),
        "ROBBOX_CGROUP_CONTROLLERS": str(controllers_path),
        "ROBBOX_BOOT_DIR": str(boot),
        "SUDO_LOG": str(tmp_path / "sudo.log"),
    }
    result = subprocess.run(
        ["bash", "-c", HARNESS], env=env, capture_output=True, text=True, encoding="utf-8", timeout=60
    )
    return result, boot


def test_piboot_try_layout_gets_the_parameter_in_current(tmp_path):
    """Ubuntu 26.04: cmdline.txt лежит в current/, в корне раздела его нет."""
    original = MAIN_CMDLINE.encode() + b"\n"

    result, boot = _run_boot_dir(tmp_path, {"current/cmdline.txt": original, "current/state": b"good\n"})

    assert result.returncode == 0, result.stdout + result.stderr
    assert (boot / "current" / "cmdline.txt").read_bytes() == MAIN_CMDLINE.encode() + b" cgroup_enable=memory\n"
    assert (boot / "current" / "cmdline.txt.bak-robbox").read_bytes() == original
    assert not (boot / "cmdline.txt").exists(), "файл в корне раздела создавать нельзя: загрузчик его не читает"


def test_kernel_waiting_for_its_trial_boot_gets_the_parameter_too(tmp_path):
    """В new/ лежит ядро, которое загрузится на пробу: его cmdline.txt снят с current/ раньше нашей правки."""
    original = MAIN_CMDLINE.encode() + b"\n"

    result, boot = _run_boot_dir(
        tmp_path,
        {"current/cmdline.txt": original, "new/cmdline.txt": original, "new/state": b"unknown\n"},
    )

    assert result.returncode == 0, result.stdout + result.stderr
    for directory in ("current", "new"):
        written = (boot / directory / "cmdline.txt").read_bytes()
        assert written == MAIN_CMDLINE.encode() + b" cgroup_enable=memory\n", directory
        assert written.count(b"cgroup_enable=memory") == 1


def test_only_the_file_without_the_parameter_is_written(tmp_path):
    """current/ уже с параметром (перенесён со старой раскладки), new/ — без: пишется только new/."""
    with_parameter = MAIN_CMDLINE.encode() + b" cgroup_enable=memory\n"

    result, boot = _run_boot_dir(
        tmp_path,
        {"current/cmdline.txt": with_parameter, "new/cmdline.txt": MAIN_CMDLINE.encode() + b"\n"},
    )

    assert result.returncode == 0, result.stdout + result.stderr
    assert (boot / "current" / "cmdline.txt").read_bytes() == with_parameter
    assert not (boot / "current" / "cmdline.txt.bak-robbox").exists()
    assert (boot / "new" / "cmdline.txt").read_bytes() == with_parameter
    assert "уже записан" in result.stdout


def test_legacy_layout_is_still_found_through_the_boot_directory(tmp_path):
    """Ubuntu 24.04 и 25.04: cmdline.txt в корне раздела — как раньше."""
    result, boot = _run_boot_dir(tmp_path, {"cmdline.txt": MAIN_CMDLINE.encode()})

    assert result.returncode == 0, result.stdout + result.stderr
    assert (boot / "cmdline.txt").read_bytes() == MAIN_CMDLINE.encode() + b" cgroup_enable=memory"


def test_current_wins_over_a_stale_file_in_the_partition_root(tmp_path):
    """После переезда в корне мог остаться чужой cmdline.txt: загрузчик читает current/, правим его."""
    stale = b"console=tty1 root=LABEL=old\n"

    result, boot = _run_boot_dir(tmp_path, {"cmdline.txt": stale, "current/cmdline.txt": MAIN_CMDLINE.encode() + b"\n"})

    assert result.returncode == 0, result.stdout + result.stderr
    assert (boot / "cmdline.txt").read_bytes() == stale
    assert b"cgroup_enable=memory" in (boot / "current" / "cmdline.txt").read_bytes()


def test_empty_boot_directory_is_a_warning(tmp_path):
    result, boot = _run_boot_dir(tmp_path, {})

    assert result.returncode == 0, result.stdout + result.stderr
    assert "не найден" in result.stdout
    assert list(boot.iterdir()) == []
