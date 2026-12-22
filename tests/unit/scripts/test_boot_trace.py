"""Запись первых минут загрузки платы — host/common/boot-trace/robbox-boot-trace.sh (#4533). Без платы.

Скрипт читает /proc и /sys (подменены каталогами) и зовёт vcgencmd (подменён). Проверяется то, ради чего он
есть: в строке за секунду лежат давление по диску, счётчики SD-карты и флаги питания; файл ложится рядом с
журналами под boot_id; запуск не при загрузке пишет одну строку и выходит; старые файлы уходят; отказ любого
источника даёт пустое поле, а не выход.
"""

from __future__ import annotations

import csv
import os
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "host" / "common" / "boot-trace" / "robbox-boot-trace.sh"
UNIT = REPO / "host" / "common" / "boot-trace" / "robbox-boot-trace.service"

BASH = shutil.which("bash")
pytestmark = pytest.mark.skipif(BASH is None or os.name == "nt", reason="нужен bash Linux")

# Ядро Vision Pi 21.12.2026: формат /proc/pressure/io и строка карты в /proc/diskstats.
PRESSURE_IO = "some avg10=12.50 avg60=20.10 avg300=8.00 total=123456789\nfull avg10=3.00 avg60=4.00 avg300=1.00 total=4567890\n"
PRESSURE_CPU = "some avg10=25.61 avg60=25.24 avg300=24.69 total=2654050263\nfull avg10=0.00 avg60=0.00 avg300=0.00 total=0\n"
DISKSTATS = (
    "   7       0 loop0 54 0 2208 31 0 0 0 0 0 52 31 0 0 0 0 0 0\n"
    " 179       0 mmcblk0 81234 12000 4100000 912345 45678 23000 3456789 765432 3 1234567 1700000 0 0 0 0 0 0\n"
    " 179       1 mmcblk0p1 300 0 9000 400 2 0 2 1 0 300 401 0 0 0 0 0 0\n"
)
FAKE_VCGENCMD = """#!/bin/bash
case "$1 $2" in
    "get_throttled ") echo "throttled=0x50000" ;;
    "measure_volts core") echo "volt=0.7200V" ;;
esac
"""


@pytest.fixture()
def board(tmp_path: Path):
    proc = tmp_path / "proc"
    (proc / "pressure").mkdir(parents=True)
    (proc / "sys/kernel/random").mkdir(parents=True)
    (proc / "pressure/io").write_text(PRESSURE_IO, encoding="utf-8")
    (proc / "pressure/cpu").write_text(PRESSURE_CPU, encoding="utf-8")
    (proc / "diskstats").write_text(DISKSTATS, encoding="utf-8")
    (proc / "uptime").write_text("31.42 100.00\n", encoding="utf-8")
    (proc / "sys/kernel/random/boot_id").write_text("2bc9afe5-6b7a-432d-859e-66ffaf09365e\n", encoding="utf-8")
    sys_dir = tmp_path / "sys"
    (sys_dir / "devices/system/cpu/cpu0/cpufreq").mkdir(parents=True)
    (sys_dir / "class/thermal/thermal_zone0").mkdir(parents=True)
    (sys_dir / "devices/system/cpu/cpu0/cpufreq/scaling_cur_freq").write_text("1500000\n", encoding="utf-8")
    (sys_dir / "class/thermal/thermal_zone0/temp").write_text("63100\n", encoding="utf-8")
    vcgencmd = tmp_path / "vcgencmd"
    vcgencmd.write_text(FAKE_VCGENCMD, encoding="utf-8")
    vcgencmd.chmod(0o755)

    def run(seconds: str = "600", **extra: str) -> subprocess.CompletedProcess:
        env = {
            **os.environ,
            "ROBBOX_BOOT_TRACE_SECONDS": seconds,
            "ROBBOX_BOOT_TRACE_PERIOD": "0",
            "ROBBOX_BOOT_TRACE_PROC": str(proc),
            "ROBBOX_BOOT_TRACE_SYS": str(sys_dir),
            "ROBBOX_BOOT_TRACE_RUN": str(tmp_path / "run"),
            "ROBBOX_BOOT_TRACE_DIR": str(tmp_path / "log"),
            "ROBBOX_BOOT_TRACE_VCGENCMD": str(vcgencmd),
            **extra,
        }
        return subprocess.run([BASH, str(SCRIPT)], capture_output=True, text=True, env=env, timeout=60)

    run.proc = proc
    run.log = tmp_path / "log"
    run.run_dir = tmp_path / "run"
    return run


def rows(directory: Path) -> list[dict[str, str]]:
    files = sorted(directory.glob("*.csv"))
    assert len(files) == 1, files
    with files[0].open(encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def test_one_line_holds_disk_pressure_card_counters_and_power_flags(board):
    result = board(seconds="10")  # uptime 31,42 — уже за сроком: одна строка
    assert result.returncode == 0, result.stderr
    [row] = rows(board.log)
    assert row["uptime_s"] == "31.42"
    assert (row["io_some_us"], row["io_full_us"], row["cpu_some_us"]) == ("123456789", "4567890", "2654050263")
    # mmcblk0, а не loop0 и не раздел mmcblk0p1
    assert (row["rd_ios"], row["rd_sectors"], row["rd_ms"]) == ("81234", "4100000", "912345")
    assert (row["wr_ios"], row["wr_sectors"], row["wr_ms"]) == ("45678", "3456789", "765432")
    assert (row["in_flight"], row["io_ms"]) == ("3", "1234567")
    assert (row["cpu_khz"], row["temp_mc"]) == ("1500000", "63100")
    assert (row["throttled"], row["core_volts"]) == ("0x50000", "0.7200V")


def test_file_is_named_by_boot_id_and_the_working_copy_is_gone(board):
    assert board(seconds="10").returncode == 0
    [name] = [path.name for path in board.log.glob("*.csv")]
    assert name.endswith("_2bc9afe5-6b7a-432d-859e-66ffaf09365e.csv")
    assert not (board.run_dir / "robbox-boot-trace.csv").exists()


def test_samples_until_the_kernel_has_run_for_the_given_time(board):
    """Срок — по /proc/uptime: пока ядро работает меньше срока, строки идут."""
    script = f"""
        n=0
        while [ $n -lt 4 ]; do
            sleep 0.05; n=$((n + 1))
            echo "$((30 + n)).00 1.0" > {board.proc}/uptime.new && mv {board.proc}/uptime.new {board.proc}/uptime
        done
    """
    ticker = subprocess.Popen([BASH, "-c", script])
    result = board(seconds="34", ROBBOX_BOOT_TRACE_PERIOD="0.02")
    ticker.wait(timeout=10)
    assert result.returncode == 0, result.stderr
    uptimes = [float(row["uptime_s"]) for row in rows(board.log)]
    assert len(uptimes) >= 2
    assert uptimes[-1] >= 34.0 and all(value < 34.0 for value in uptimes[:-1])


def test_missing_sources_leave_empty_fields_and_do_not_stop_the_trace(board):
    for name in ("pressure/io", "pressure/cpu", "diskstats"):
        (board.proc / name).unlink()
    result = board(seconds="10", ROBBOX_BOOT_TRACE_VCGENCMD="/nonexistent/vcgencmd")
    assert result.returncode == 0, result.stderr
    [row] = rows(board.log)
    assert row["uptime_s"] == "31.42"
    assert row["io_some_us"] == row["rd_ios"] == row["throttled"] == ""
    assert row["cpu_khz"] == "1500000"


def test_only_the_last_files_are_kept(board):
    board.log.mkdir()
    for day in range(1, 6):
        (board.log / f"202612{day:02d}T000000Z_old.csv").write_text("x\n", encoding="utf-8")
    assert board(seconds="10", ROBBOX_BOOT_TRACE_KEEP="3").returncode == 0
    names = sorted(path.name for path in board.log.glob("*.csv"))
    assert len(names) == 3
    assert names[:2] == ["20261204T000000Z_old.csv", "20261205T000000Z_old.csv"]
    assert names[2].endswith("_2bc9afe5-6b7a-432d-859e-66ffaf09365e.csv")


def test_unit_starts_early_does_not_hold_the_boot_and_stays_off_the_disk():
    text = UNIT.read_text(encoding="utf-8")
    settings = [line.strip() for line in text.splitlines() if line.strip() and not line.startswith("#")]
    assert "DefaultDependencies=no" in settings
    assert "Type=simple" in settings, "oneshot держал бы sysinit.target до конца записи"
    assert "WantedBy=sysinit.target" in settings
    assert "IOSchedulingClass=idle" in settings and "Nice=10" in settings
    assert "ExecStart=/usr/local/sbin/robbox-boot-trace" in settings


@pytest.mark.skipif(shutil.which("shellcheck") is None, reason="нет shellcheck")
def test_shellcheck_clean():
    result = subprocess.run(["shellcheck", str(SCRIPT)], capture_output=True, text=True)
    assert result.returncode == 0, result.stdout
