"""host/common/clock: время платы переживает обрыв питания без батарейки RTC (issue #5349).

Скрипт ``robbox-clock-save.sh`` идёт по-настоящему, через bash. Файл времени — в каталоге теста
(``ROBBOX_CLOCK_EPOCH_FILE``), ``chronyc`` подменён в PATH. Юниты проверяются как текст: что запускают,
как часто и куда их кладёт ``sync_host_files.sh``.

Обрыв питания 10.12.2026: Main Pi стартовал с 29.09, Sound Pi и Vision Pi — с 12.10; контейнеры Main Pi и
Sound Pi поднялись до поправки часов. systemd переводит часы вперёд на время файла ``/usr/lib/clock-epoch``;
опыт на Sound Pi (RTC сбит на 1970): после перезагрузки chrony поправил 30 с вместо недель.
"""

from __future__ import annotations

import configparser
import os
import shutil
import subprocess
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
CLOCK = REPO / "host" / "common" / "clock"
SCRIPT = CLOCK / "robbox-clock-save.sh"
SYNC = REPO / "scripts" / "deploy" / "sync_host_files.sh"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

SYNCHRONIZED = "Reference ID    : 0A01010A (10.1.1.10)\nLeap status     : Normal\n"
NOT_SYNCHRONIZED = "Reference ID    : 00000000 ()\nLeap status     : Not synchronised\n"
DAY = 86400
#: Что зовёт скрипт, кроме chronyc; bash и cat нужны подменному chronyc.
TOOLS = ("bash", "cat", "date", "sed", "stat", "touch")


class Clock:
    """Плата: файл времени и chronyc, который отвечает так, как скажет тест."""

    def __init__(self, tmp_path: Path) -> None:
        self.epoch = tmp_path / "usr-lib" / "clock-epoch"
        self.epoch.parent.mkdir()
        self.bin = tmp_path / "bin"
        self.bin.mkdir()
        # Только те программы, что нужны скрипту. Настоящий chronyc машины, где идёт тест, в PATH не попадает:
        # на раннере CI он есть и отвечает «часы сверены».
        self.tools = tmp_path / "tools"
        self.tools.mkdir()
        for name in TOOLS:
            (self.tools / name).symlink_to(shutil.which(name))

    def chrony(self, tracking: str | None) -> None:
        """``tracking`` — ответ ``chronyc tracking``; ``None`` — chronyd не отвечает."""
        body = "exit 1\n" if tracking is None else f"cat <<'OUT'\n{tracking}OUT\n"
        fake = self.bin / "chronyc"
        fake.write_text("#!/usr/bin/env bash\n" + body, encoding="utf-8")
        fake.chmod(0o755)

    def saved(self, moment: float) -> None:
        self.epoch.write_text("", encoding="utf-8")
        os.utime(self.epoch, (moment, moment))

    def run(self, path_has_chronyc: bool = True) -> subprocess.CompletedProcess:
        return subprocess.run(
            [shutil.which("bash"), str(SCRIPT)],
            env={
                "PATH": f"{self.bin}{os.pathsep}{self.tools}" if path_has_chronyc else str(self.tools),
                "ROBBOX_CLOCK_EPOCH_FILE": str(self.epoch),
            },
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=30,
        )

    def age(self) -> float:
        return time.time() - self.epoch.stat().st_mtime


def test_synchronized_clock_is_saved(tmp_path):
    clock = Clock(tmp_path)
    clock.chrony(SYNCHRONIZED)
    clock.saved(time.time() - 71 * DAY)  # как Main Pi 10.12: файл на 71 сутки в прошлом

    result = clock.run()

    assert result.returncode == 0, result.stderr
    assert abs(clock.age()) < 5, "после записи время файла — сейчас"
    assert result.stdout == "" and result.stderr == "", "раз в минуту: без строк в журнале"


def test_first_run_creates_the_file(tmp_path):
    clock = Clock(tmp_path)
    clock.chrony(SYNCHRONIZED)

    result = clock.run()

    assert result.returncode == 0, result.stderr
    assert clock.epoch.exists() and abs(clock.age()) < 5


def test_unsynchronized_clock_moves_the_file_forward_only(tmp_path):
    """Плата без сети после включения: часы идут от записанного времени — его и продолжаем."""
    clock = Clock(tmp_path)
    clock.chrony(NOT_SYNCHRONIZED)
    clock.saved(time.time() - 3600)

    result = clock.run()

    assert result.returncode == 0, result.stderr
    assert abs(clock.age()) < 5


def test_unsynchronized_clock_behind_the_file_does_not_pull_it_back(tmp_path):
    """Sound Pi 10.12: часы шагнули на 12,7 суток назад по неверным часам Main Pi. Файл назад не идёт."""
    clock = Clock(tmp_path)
    clock.chrony(NOT_SYNCHRONIZED)
    future = time.time() + 12.7 * DAY
    clock.saved(future)

    result = clock.run()

    assert result.returncode == 0, result.stderr
    assert abs(clock.epoch.stat().st_mtime - future) < 2, "несверенные часы позади файла — файл не тронут"


def test_synchronized_clock_corrects_a_file_from_the_future(tmp_path):
    """Сверенным часам верим больше, чем файлу: ошибочная запись из будущего исправляется."""
    clock = Clock(tmp_path)
    clock.chrony(SYNCHRONIZED)
    clock.saved(time.time() + 30 * DAY)

    result = clock.run()

    assert result.returncode == 0, result.stderr
    assert abs(clock.age()) < 5


@pytest.mark.parametrize("has_chronyc", [True, False])
def test_silent_or_missing_chrony_counts_as_unsynchronized(tmp_path, has_chronyc):
    clock = Clock(tmp_path)
    clock.chrony(None)
    future = time.time() + DAY
    clock.saved(future)

    result = clock.run(path_has_chronyc=has_chronyc)

    assert result.returncode == 0, result.stderr
    assert abs(clock.epoch.stat().st_mtime - future) < 2

    clock.saved(time.time() - DAY)
    assert clock.run(path_has_chronyc=has_chronyc).returncode == 0
    assert abs(clock.age()) < 5, "без chrony время всё равно пишется вперёд"


def test_failed_write_is_an_error_with_a_message(tmp_path):
    clock = Clock(tmp_path)
    clock.chrony(SYNCHRONIZED)
    clock.epoch = tmp_path / "нет-такого-каталога" / "clock-epoch"

    result = clock.run()

    assert result.returncode == 1
    assert "не удалось записать время" in result.stderr


def _unit(name: str) -> configparser.ConfigParser:
    parser = configparser.ConfigParser(strict=False, interpolation=None)
    parser.optionxform = str
    parser.read(CLOCK / name, encoding="utf-8")
    return parser


def test_service_runs_the_installed_script_and_keeps_the_journal_quiet():
    service = _unit("robbox-clock-save.service")["Service"]
    assert service["Type"] == "oneshot"
    assert service["ExecStart"] == "/usr/local/sbin/robbox-clock-save"
    # Запуск раз в минуту: без этой строки systemd пишет в журнал по две строки на запуск.
    assert service["LogLevelMax"] in ("notice", "warning", "err")
    sync = SYNC.read_text(encoding="utf-8")
    assert 'CLOCK_SCRIPT_DST="$root/usr/local/sbin/robbox-clock-save"' in sync, "служба и установка называют один путь"


def test_timer_saves_the_clock_at_least_every_two_minutes_and_starts_on_boot():
    timer = _unit("robbox-clock-save.timer")
    for key in ("OnBootSec", "OnUnitActiveSec"):
        assert 30 <= int(timer["Timer"][key]) <= 120, f"{key}: ошибка часов после обрыва питания не больше двух минут"
    assert timer["Install"]["WantedBy"] == "timers.target"


def test_script_asks_chrony_not_timedatectl():
    """timedatectl на каждый вызов будит systemd-timedated: две строки в журнал каждую минуту."""
    code = [line for line in SCRIPT.read_text(encoding="utf-8").splitlines() if not line.lstrip().startswith("#")]
    assert not any("timedatectl" in line for line in code)
    assert any("chronyc" in line for line in code)
