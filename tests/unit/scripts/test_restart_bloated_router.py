"""scripts/maintenance/restart_bloated_router.sh: плановый перезапуск роутера zenoh по порогу памяти (#5242).

Настоящий скрипт запускается с подставным ``docker`` в PATH. Подставной читает состояние из каталога и пишет туда
каждый свой вызов: тест видит и ответ скрипта, и то, что скрипт сделал с контейнером.
"""

from __future__ import annotations

import os
import shutil
import stat
import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT = REPO_ROOT / "scripts" / "maintenance" / "restart_bloated_router.sh"
BASH = shutil.which("bash")

pytestmark = pytest.mark.skipif(BASH is None, reason="bash недоступен")

FAKE_DOCKER = r"""#!/usr/bin/env bash
# Подставной docker: состояние в $FAKE_DOCKER_DIR.
state="$FAKE_DOCKER_DIR"
echo "$*" >> "$state/calls"
case "$1" in
    ps) cat "$state/names" ;;
    stats)
        if [ -f "$state/restarted" ] && [ -f "$state/usage_after" ]; then
            cat "$state/usage_after"
        else
            cat "$state/usage"
        fi
        ;;
    restart) touch "$state/restarted" ;;
    inspect)
        case "$3" in
            *State.Pid*) cat "$state/pid" ;;
            *)
                # Очередное состояние здоровья; последнее повторяется.
                line="$(head -n 1 "$state/health")"
                if [ "$(wc -l < "$state/health")" -gt 1 ]; then sed -i '1d' "$state/health"; fi
                echo "$line"
                ;;
        esac
        ;;
    *) echo "подставной docker: неизвестная команда $1" >&2; exit 64 ;;
esac
"""


class Board:
    """Каталог состояния подставного docker и запуск скрипта над ним."""

    def __init__(self, root: Path) -> None:
        self.state = root / "state"
        self.state.mkdir()
        self.bin = root / "bin"
        self.bin.mkdir()
        docker = self.bin / "docker"
        docker.write_text(FAKE_DOCKER, encoding="utf-8", newline="\n")
        docker.chmod(docker.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
        self.proc = root / "proc"
        self.set(
            names="zenoh-router-sound\ntelegram-bot\n", usage="90.5MiB / 128MiB\n", health="healthy\n", pid="4242\n"
        )
        (self.state / "calls").write_text("", encoding="utf-8")

    def set(self, **files: str) -> None:
        for name, content in files.items():
            (self.state / name).write_text(content, encoding="utf-8", newline="\n")

    def rss(self, kib: int, pid: int = 4242) -> None:
        directory = self.proc / str(pid)
        directory.mkdir(parents=True, exist_ok=True)
        (directory / "status").write_text(f"Name:\tzenohd\nVmRSS:\t{kib} kB\n", encoding="utf-8", newline="\n")

    def run(self, *arguments: str, env_extra: dict[str, str] | None = None) -> subprocess.CompletedProcess:
        env = {
            **os.environ,
            "PATH": f"{self.bin}{os.pathsep}{os.environ['PATH']}",
            "FAKE_DOCKER_DIR": str(self.state),
            "RESTART_ROUTER_PROC_ROOT": str(self.proc),
            **(env_extra or {}),
        }
        return subprocess.run(
            [BASH, str(SCRIPT), *arguments],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=60,
            env=env,
        )

    @property
    def calls(self) -> list[str]:
        return (self.state / "calls").read_text(encoding="utf-8").splitlines()

    @property
    def restarts(self) -> list[str]:
        return [call for call in self.calls if call.startswith("restart")]


@pytest.fixture()
def board(tmp_path: Path) -> Board:
    return Board(tmp_path)


def test_router_below_the_threshold_is_left_alone(board: Board) -> None:
    board.set(usage="42.8MiB / 128MiB\n")
    result = board.run()
    assert result.returncode == 0, result.stdout + result.stderr
    assert "занято 42 МиБ, порог 80 МиБ" in result.stdout and "перезапуск не нужен" in result.stdout
    assert board.restarts == []


def test_router_above_the_threshold_is_restarted_once_and_waited_for(board: Board) -> None:
    board.set(usage="90.5MiB / 128MiB\n", usage_after="24.1MiB / 128MiB\n", health="starting\nstarting\nhealthy\n")
    result = board.run()
    assert result.returncode == 0, result.stdout + result.stderr
    assert board.restarts == ["restart -t 10 zenoh-router-sound"]
    assert "занято 90 МиБ" in result.stdout
    assert "healthy через" in result.stdout and "занято 24 МиБ (было 90)" in result.stdout


def test_dry_run_reports_the_decision_and_touches_nothing(board: Board) -> None:
    result = board.run("--dry-run")
    assert result.returncode == 0, result.stdout + result.stderr
    assert "DRY-RUN: перезапустил бы zenoh-router-sound" in result.stdout
    assert board.restarts == []


def test_force_restarts_a_small_router(board: Board) -> None:
    board.set(usage="30MiB / 128MiB\n")
    result = board.run("--force")
    assert result.returncode == 0, result.stdout + result.stderr
    assert board.restarts == ["restart -t 10 zenoh-router-sound"]


def test_threshold_is_the_operators_to_set(board: Board) -> None:
    board.set(usage="61MiB / 128MiB\n")
    assert board.run("--threshold-mib", "60").returncode == 0
    assert len(board.restarts) == 1


def test_router_that_does_not_come_back_is_an_error_with_the_next_step(board: Board) -> None:
    board.set(health="starting\n")
    result = board.run("--health-timeout", "2")
    assert result.returncode == 1, result.stdout + result.stderr
    assert "не стал healthy за 2 с (состояние: starting)" in result.stderr
    assert "docker logs --tail 50 zenoh-router-sound" in result.stderr


def test_container_without_a_healthcheck_is_ready_when_it_runs(board: Board) -> None:
    board.set(health="running\n")
    result = board.run()
    assert result.returncode == 0, result.stdout + result.stderr
    assert "running через" in result.stdout


@pytest.mark.parametrize(
    ("usage", "megabytes"),
    [
        ("512KiB / 128MiB", 0),
        ("1.5GiB / 15.6GiB", 1536),
        ("127.9MiB / 128MiB", 127),
        ("2GiB / 15.6GiB", 2048),
        ("1.07GiB / 15.6GiB", 1095),
        ("08.5MiB / 128MiB", 8),
        ("700000B / 128MiB", 0),
    ],
)
def test_memory_units_of_docker_stats(board: Board, usage: str, megabytes: int) -> None:
    board.set(usage=usage + "\n")
    result = board.run("--dry-run", "--threshold-mib", "100000")
    assert f"занято {megabytes} МиБ" in result.stdout, result.stdout + result.stderr


def test_fraction_does_not_depend_on_the_locale_or_on_awk(board: Board) -> None:
    """11.12.2026, песочница стенда: mawk при русской локали читал «1.5GiB» как 1 ГиБ. Дробь считает сам bash."""
    board.set(usage="1.5GiB / 15.6GiB\n")
    result = board.run("--dry-run", env_extra={"LC_ALL": "ru_RU.UTF-8", "LANG": "ru_RU.UTF-8"})
    assert "занято 1536 МиБ" in result.stdout, result.stdout + result.stderr
    code = SCRIPT.read_text(encoding="utf-8")
    convert = code[code.index("to_kib() {") : code.index("memory_kib() {")]
    assert "awk" not in "\n".join(line for line in convert.splitlines() if not line.lstrip().startswith("#"))


@pytest.mark.parametrize("usage", ["abc / 128MiB", "1.2.3MiB / 128MiB", "12 / 128MiB", "12TiB / 1PiB", ".MiB / 1MiB"])
def test_unreadable_docker_stats_falls_back_to_the_process_memory(board: Board, usage: str) -> None:
    board.set(usage=usage + "\n")
    board.rss(64 * 1024)
    result = board.run("--dry-run")
    assert result.returncode == 0 and "занято 64 МиБ" in result.stdout, result.stdout + result.stderr


def test_board_without_container_memory_accounting_uses_the_process_memory(board: Board) -> None:
    """Main Pi до 10.12.2026: docker stats отдавал 0 для всех контейнеров."""
    board.set(usage="0B / 0B\n")
    board.rss(95 * 1024)
    result = board.run("--dry-run")
    assert result.returncode == 0, result.stdout + result.stderr
    assert "занято 95 МиБ" in result.stdout and "DRY-RUN: перезапустил бы" in result.stdout


def test_unreadable_memory_is_an_error_not_a_silent_zero(board: Board) -> None:
    board.set(usage="0B / 0B\n")
    result = board.run()
    assert result.returncode == 2, result.stdout + result.stderr
    assert "память контейнера zenoh-router-sound прочитать не удалось" in result.stderr
    assert board.restarts == []


def test_no_router_on_the_board_is_an_error(board: Board) -> None:
    board.set(names="telegram-bot\nvoice-assistant\n")
    result = board.run()
    assert result.returncode == 2 and "работающего контейнера zenoh-router* нет" in result.stderr


@pytest.mark.parametrize("name", ["zenoh-router", "zenoh-router-vision", "zenoh-router-sound"])
def test_router_names_of_the_three_boards(board: Board, name: str) -> None:
    board.set(names=f"nav2\n{name}\nzenoh-router-probe-tool-2\n")  # чужое имя с двумя хвостами роутером не считается
    result = board.run("--dry-run")
    assert f"роутер {name}:" in result.stdout, result.stdout + result.stderr


def test_two_routers_need_an_explicit_choice(board: Board) -> None:
    board.set(names="zenoh-router\nzenoh-router-site\n")
    result = board.run()
    assert result.returncode == 2 and "--container" in result.stderr
    chosen = board.run("--container", "zenoh-router-site", "--dry-run")
    assert chosen.returncode == 0 and "роутер zenoh-router-site:" in chosen.stdout


@pytest.mark.parametrize(
    ("arguments", "message"),
    [
        (("--threshold-mib", "много"), "--threshold-mib: нужно целое число МиБ"),
        (("--health-timeout", "1.5"), "--health-timeout: нужно целое число секунд"),
        (("--frobnicate",), "неизвестный аргумент"),
    ],
)
def test_bad_arguments_stop_the_script_before_docker(board: Board, arguments: tuple[str, ...], message: str) -> None:
    result = board.run(*arguments)
    assert result.returncode == 2 and message in result.stderr
    assert board.calls == []


def test_script_is_executable_and_reads_lists_without_a_writer_pipe() -> None:
    """Под pipefail `printf … | grep -q` даёт 141 (#5453): списки читаются через here-string."""
    assert os.access(SCRIPT, os.X_OK) or os.name == "nt"
    code = [line for line in SCRIPT.read_text(encoding="utf-8").splitlines() if not line.lstrip().startswith("#")]
    assert not [line for line in code if "| grep -q" in line or "printf" in line and "|" in line]
