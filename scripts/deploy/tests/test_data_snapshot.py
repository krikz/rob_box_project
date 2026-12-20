"""Снимок данных платы перед сменой дистрибутива ROS и возврат из него (#6302).

Контейнеры пишут в каталоги чекаута платы: карты и база RTAB-Map, галерея лиц, память голоса. Программы нового
дистрибутива могут переписать файл так, что прежние его не откроют, а откат образов данные не возвращает.

``scripts/deploy/data_snapshot.sh`` идёт через bash. ``docker`` подставной (список контейнеров и их томов),
``tar``, ``sha256sum``, ``python3`` и SQLite — настоящие, на файлах во временном каталоге.
"""

from __future__ import annotations

import os
import shutil
import sqlite3
import subprocess
import tarfile
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "scripts" / "deploy" / "data_snapshot.sh"
pytestmark = pytest.mark.skipif(
    os.name != "posix" or shutil.which("bash") is None or shutil.which("tar") is None, reason="нужны bash, tar и POSIX"
)

# Подставной docker: containers.<плата> — ID всех контейнеров стека, running.<плата> — работающих,
# mounts — каталоги, которые контейнеры подключают на запись (вывод шаблона inspect).
FAKE_DOCKER = r"""#!/usr/bin/env bash
echo "docker $*" >> "$FAKE/calls"
case "$1 $2" in
    "ps -aq") cat "$FAKE/containers.${4##*=}" 2>/dev/null ;;
    "ps -q") cat "$FAKE/running.${4##*=}" 2>/dev/null ;;
    "inspect -f") cat "$FAKE/mounts" 2>/dev/null ;;
esac
exit 0
"""


class Board:
    def __init__(self, root: Path):
        self.fake = root / "fake"
        self.fake.mkdir()
        self.project = root / "home" / "rob_box_project"
        self.snapshots = root / "snapshots"
        self.bin = root / "bin"
        self.bin.mkdir()
        (self.bin / "docker").write_text(FAKE_DOCKER, encoding="utf-8", newline="\n")
        (self.bin / "docker").chmod(0o755)

    def role_dir(self, board: str) -> Path:
        return self.project / "docker" / board

    def stack(self, board: str, *mounts: str, running: bool = True) -> None:
        """Стек платы: контейнеры есть, тома на запись — эти пути (абсолютные или относительно каталога платы)."""
        self.role_dir(board).mkdir(parents=True, exist_ok=True)
        (self.fake / f"containers.{board}").write_text("c1\nc2\n", encoding="utf-8")
        (self.fake / f"running.{board}").write_text("c1\nc2\n" if running else "", encoding="utf-8")
        lines = [mount if mount.startswith("/") else str(self.role_dir(board) / mount) for mount in mounts]
        (self.fake / "mounts").write_text("\n\n".join(lines) + "\n", encoding="utf-8")

    def stop(self, board: str) -> None:
        (self.fake / f"running.{board}").write_text("", encoding="utf-8")

    def snapshot(self, name: str, board: str) -> Path:
        return self.snapshots / name / board

    def run(self, *arguments: str, **extra: str) -> subprocess.CompletedProcess:
        env = {
            **os.environ,
            "PATH": f"{self.bin}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
            "FAKE": str(self.fake),
            "ROBBOX_SNAPSHOT_ROOT": str(self.snapshots),
            "ROBBOX_PROJECT_DIR": str(self.project),
            "DATA_SNAPSHOT_NO_SUDO": "1",
            **extra,
        }
        return subprocess.run(
            ["bash", str(SCRIPT), *arguments], env=env, capture_output=True, text=True, encoding="utf-8", timeout=120
        )


@pytest.fixture()
def board(tmp_path):
    return Board(tmp_path)


def _database(path: Path, *rows: str, wal: bool = False) -> sqlite3.Connection:
    path.parent.mkdir(parents=True, exist_ok=True)
    connection = sqlite3.connect(path)
    if wal:
        connection.execute("PRAGMA journal_mode=WAL")
    connection.execute("CREATE TABLE IF NOT EXISTS memory (text TEXT)")
    connection.executemany("INSERT INTO memory VALUES (?)", [(row,) for row in rows])
    connection.commit()
    return connection


def _rows(path: Path) -> list[str]:
    connection = sqlite3.connect(path)
    try:
        return [row[0] for row in connection.execute("SELECT text FROM memory ORDER BY rowid")]
    finally:
        connection.close()


def _main_with_a_map(board: Board) -> Path:
    board.stack("main", "maps")
    maps = board.role_dir("main") / "maps"
    _database(maps / "place.db", "узел 1", "узел 2").close()
    (maps / ".active_db").write_text("place.db\n", encoding="utf-8")
    (maps / ".last_pose.json").write_text('{"x": 1.5}\n', encoding="utf-8")
    return maps


# --- take


def test_take_copies_the_data_directories_and_records_sums(board):
    maps = _main_with_a_map(board)

    done = board.run("take", "before-lyrical", "main")

    assert done.returncode == 0, done.stdout + done.stderr
    snapshot = board.snapshot("before-lyrical", "main")
    with tarfile.open(snapshot / "files.tar") as archive:
        names = sorted(archive.getnames())
    assert names == ["maps", "maps/.active_db", "maps/.last_pose.json", "maps/place.db"]
    assert _rows(snapshot / "sqlite" / "maps" / "place.db") == ["узел 1", "узел 2"]
    manifest = (snapshot / "MANIFEST").read_text(encoding="utf-8").splitlines()
    assert "board=main" in manifest and "complete=yes" in manifest and "dir=maps" in manifest
    sums = (snapshot / "SHA256SUMS").read_text(encoding="utf-8")
    assert "files.tar" in sums and "sqlite/maps/place.db" in sums
    assert "база SQLite: maps/place.db" in done.stdout
    assert (maps / "place.db").exists(), "снимок данные не трогает"


def test_take_asks_the_containers_which_directories_they_write(board):
    """Список каталогов не зашит: тома на запись внутри каталога платы. Чужие пути и вложенные — не повтор."""
    board.stack("sound", "data/voice", "data", "cache/tts", "/opt/rob_box/samples", "/var/lib/docker/volumes/x/_data")
    role = board.role_dir("sound")
    (role / "data" / "voice").mkdir(parents=True)
    (role / "data" / "voice" / "memory.txt").write_text("помню\n", encoding="utf-8")
    (role / "cache" / "tts").mkdir(parents=True)
    (role / "config").mkdir()
    (role / "config" / "voice.yaml").write_text("не данные\n", encoding="utf-8")

    done = board.run("take", "before-lyrical", "sound")

    assert done.returncode == 0, done.stdout + done.stderr
    manifest = (board.snapshot("before-lyrical", "sound") / "MANIFEST").read_text(encoding="utf-8").splitlines()
    assert [line for line in manifest if line.startswith("dir=")] == ["dir=cache/tts", "dir=data"]
    with tarfile.open(board.snapshot("before-lyrical", "sound") / "files.tar") as archive:
        names = archive.getnames()
    assert "data/voice/memory.txt" in names and not [name for name in names if name.startswith("config")]


def test_dirs_names_the_data_directories_and_takes_nothing(board):
    board.stack("sound", "data/voice", "cache/tts", "/opt/rob_box/samples")

    done = board.run("dirs", "sound")

    assert done.returncode == 0, done.stdout + done.stderr
    assert done.stdout.split() == ["cache/tts", "data/voice"]
    assert not board.snapshots.exists()


def test_take_after_the_stack_is_removed_uses_the_directories_named_before(board):
    """Выкатка снимает стек и только потом копирует: контейнеров уже нет, каталоги названы заранее."""
    maps = _main_with_a_map(board)
    named = board.run("dirs", "main").stdout
    (board.fake / "containers.main").write_text("", encoding="utf-8")
    board.stop("main")
    without = board.run("take", "cold-without", "main")

    done = board.run("take", "cold", "main", DATA_SNAPSHOT_DIRS=named)

    assert without.returncode == 1 and "снимок не сделан" in without.stdout
    assert done.returncode == 0, done.stdout + done.stderr
    assert _rows(board.snapshot("cold", "main") / "sqlite" / "maps" / "place.db") == ["узел 1", "узел 2"]
    assert (maps / "place.db").exists()


def test_take_copies_a_database_consistently_under_a_live_writer(board):
    """Стек работает: в базе открыт писатель, последние записи лежат в журнале WAL, а не в файле базы."""
    board.stack("sound", "data/voice")
    database = board.role_dir("sound") / "data" / "voice" / "memory.db"
    writer = _database(database, "первая", wal=True)
    writer.execute("INSERT INTO memory VALUES ('вторая, ещё в журнале')")
    writer.commit()
    assert database.with_name("memory.db-wal").stat().st_size > 0

    done = board.run("take", "before-lyrical", "sound")
    writer.close()

    assert done.returncode == 0, done.stdout + done.stderr
    copy = board.snapshot("before-lyrical", "sound") / "sqlite" / "data" / "voice" / "memory.db"
    assert _rows(copy) == ["первая", "вторая, ещё в журнале"]
    assert not copy.with_name("memory.db-wal").exists()


def test_take_never_overwrites_a_snapshot(board):
    """Снимок «до» нельзя заменить снимком, снятым после того, как новый дистрибутив поработал с данными."""
    maps = _main_with_a_map(board)
    assert board.run("take", "before-lyrical", "main").returncode == 0
    (maps / ".last_pose.json").write_text('{"x": 99}\n', encoding="utf-8")

    done = board.run("take", "before-lyrical", "main")

    assert done.returncode == 1, done.stdout + done.stderr
    assert "уже есть" in done.stdout and "не перезаписываю" in done.stdout
    with tarfile.open(board.snapshot("before-lyrical", "main") / "files.tar") as archive:
        assert archive.extractfile("maps/.last_pose.json").read() == b'{"x": 1.5}\n'


def test_take_without_containers_makes_nothing(board):
    board.role_dir("main").mkdir(parents=True)

    done = board.run("take", "before-lyrical", "main")

    assert done.returncode == 1, done.stdout + done.stderr
    assert "снимок не сделан" in done.stdout
    assert not board.snapshots.exists()


def test_a_database_that_cannot_be_copied_marks_the_snapshot_incomplete(board):
    board.stack("main", "maps")
    broken = board.role_dir("main") / "maps" / "broken.db"
    broken.parent.mkdir(parents=True)
    broken.write_bytes(b"SQLite format 3\x00" + b"\xff" * 300)

    taken = board.run("take", "before-lyrical", "main")
    checked = board.run("verify", "before-lyrical", "main")

    assert taken.returncode == 1, taken.stdout + taken.stderr
    assert "БАЗА НЕ СКОПИРОВАНА: maps/broken.db" in taken.stdout and "СНИМОК НЕПОЛНЫЙ" in taken.stdout
    assert checked.returncode == 1 and "помечен неполным" in checked.stdout


# --- verify


def test_verify_notices_a_changed_file(board):
    _main_with_a_map(board)
    board.run("take", "before-lyrical", "main")
    good = board.run("verify", "before-lyrical", "main")
    with (board.snapshot("before-lyrical", "main") / "files.tar").open("ab") as handle:
        handle.write(b"x")

    bad = board.run("verify", "before-lyrical", "main")

    assert good.returncode == 0 and "суммы сходятся (2 файлов)" in good.stdout
    assert bad.returncode == 1 and "суммы НЕ сходятся" in bad.stdout


def test_verify_of_an_absent_snapshot_fails(board):
    done = board.run("verify", "never-was", "main")

    assert done.returncode == 1 and "снимка never-was/main нет" in done.stdout


# --- restore


def test_restore_refuses_while_the_stack_runs(board):
    maps = _main_with_a_map(board)
    board.run("take", "before-lyrical", "main")
    (maps / ".last_pose.json").write_text('{"x": 99}\n', encoding="utf-8")

    done = board.run("restore", "before-lyrical", "main")

    assert done.returncode == 1, done.stdout + done.stderr
    assert "стек main работает" in done.stdout and "Сначала снимите стек" in done.stdout
    assert (maps / ".last_pose.json").read_text(encoding="utf-8") == '{"x": 99}\n'


def test_restore_returns_the_data_and_keeps_what_it_replaced(board):
    maps = _main_with_a_map(board)
    board.run("take", "before-lyrical", "main")
    # Новый дистрибутив поработал: дописал базу, оставил журнал, сменил позу, добавил файл.
    later = _database(maps / "place.db", "узел от Lyrical", wal=True)
    later.execute("INSERT INTO memory VALUES ('ещё один')")
    later.commit()
    (maps / ".last_pose.json").write_text('{"x": 99}\n', encoding="utf-8")
    (maps / "new-map.db").write_text("карта Lyrical\n", encoding="utf-8")
    board.stop("main")

    done = board.run("restore", "before-lyrical", "main")
    later.close()

    assert done.returncode == 0, done.stdout + done.stderr
    assert _rows(maps / "place.db") == ["узел 1", "узел 2"]
    assert not (maps / "place.db-wal").exists() and not (maps / "place.db-shm").exists()
    assert (maps / ".last_pose.json").read_text(encoding="utf-8") == '{"x": 1.5}\n'
    assert not (maps / "new-map.db").exists(), "каталог возвращён целиком, как в снимке"
    aside = sorted(board.snapshot("before-lyrical", "main").glob("replaced-*"))
    assert len(aside) == 1
    assert (aside[0] / "maps" / "new-map.db").read_text(encoding="utf-8") == "карта Lyrical\n", "прежнее не удалено"
    assert "Прежние данные не удалены" in done.stdout


def test_restore_brings_back_a_directory_that_was_deleted(board):
    maps = _main_with_a_map(board)
    board.run("take", "before-lyrical", "main")
    shutil.rmtree(maps)
    board.stop("main")

    done = board.run("restore", "before-lyrical", "main")

    assert done.returncode == 0, done.stdout + done.stderr
    assert _rows(maps / "place.db") == ["узел 1", "узел 2"]


def test_restore_does_not_start_from_a_damaged_snapshot(board):
    maps = _main_with_a_map(board)
    board.run("take", "before-lyrical", "main")
    with (board.snapshot("before-lyrical", "main") / "files.tar").open("ab") as handle:
        handle.write(b"x")
    (maps / ".last_pose.json").write_text('{"x": 99}\n', encoding="utf-8")
    board.stop("main")

    done = board.run("restore", "before-lyrical", "main")

    assert done.returncode == 1, done.stdout + done.stderr
    assert (maps / ".last_pose.json").read_text(encoding="utf-8") == '{"x": 99}\n', "данные не тронуты"
    assert not list(board.snapshot("before-lyrical", "main").glob("replaced-*"))


# --- list и вызов


def test_list_names_the_snapshots(board):
    _main_with_a_map(board)
    empty = board.run("list")
    board.run("take", "before-lyrical", "main")

    done = board.run("list")

    assert "снимков нет" in empty.stdout
    assert done.returncode == 0
    assert "before-lyrical/main: снят 20" in done.stdout and "полный: yes" in done.stdout
    assert "каталоги: maps" in done.stdout


@pytest.mark.parametrize(
    "arguments",
    [
        [],
        ["snapshot"],
        ["take"],
        ["take", "before-lyrical"],
        ["take", "before-lyrical", "bridge"],
        ["take", "../x", "main"],
        ["restore", "Before", "main"],
        ["verify", "before-lyrical", "main", "extra"],
        ["dirs"],
        ["dirs", "bridge"],
        ["list", "extra"],
    ],
)
def test_wrong_call_changes_nothing(board, arguments):
    done = board.run(*arguments)

    assert done.returncode == 2, done.stdout + done.stderr
    assert "data_snapshot.sh take <имя> <плата>" in done.stderr
    assert not board.snapshots.exists()
