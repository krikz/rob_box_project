"""Активная карта (#6760, #5896): какая база активна, файл раскладки рядом с ней и отпечаток — штамп первого узла."""

import importlib.util
import os
import shutil
import sqlite3
from contextlib import closing
from pathlib import Path

import pytest

from rob_box_perception import active_map

REPO = Path(__file__).resolve().parents[3]
ACTIVE_DB = REPO / "docker" / "main" / "scripts" / "rtabmap" / "active_db.py"


def _active_db_module():
    spec = importlib.util.spec_from_file_location("active_db_for_active_map_test", ACTIVE_DB)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


ORIGINAL = _active_db_module()


@pytest.mark.parametrize(
    "path",
    [
        "/maps/place-a.db",
        "/maps/place-a/rtabmap.db",
        "/maps/a/b/c.db",
        "/maps/../etc.db",
        "/maps/place a.db",
        "/etc/rtabmap.db",
        "/maps/place-a.tags.json",
        "/maps/.hidden.db",
        None,
    ],
)
def test_allowed_db_path_is_the_rtabmap_rule(path):
    assert active_map.is_allowed_db_path(path) == ORIGINAL.is_allowed_db_path(path)


@pytest.mark.parametrize(
    "state, exists",
    [
        (None, False),
        ("", False),
        ("/maps/rtabmap.db", True),
        ("/etc/passwd", True),
        ("/maps/place-a.db", False),
        ("/maps/place-a.db", True),
        ("/maps/place-a/rtabmap.db", True),
    ],
)
def test_active_db_is_resolved_exactly_like_rtabmap_does(tmp_path, monkeypatch, state, exists):
    """Одно правило на два контейнера: ``perception`` повторяет ``active_db.resolve`` один в один."""
    state_file = tmp_path / ".active_db"
    if state is not None:
        state_file.write_text(state + "\n", encoding="utf-8")
    monkeypatch.setattr(os.path, "isfile", lambda path: exists)
    monkeypatch.setattr(os.path, "getsize", lambda path: 4096 if exists else 0)
    ours = active_map.resolve_active_db(str(state_file), "/maps/rtabmap.db")
    theirs = ORIGINAL.resolve(str(state_file), "/maps/rtabmap.db")
    assert ours == theirs


def test_layout_file_sits_next_to_the_database():
    assert active_map.layout_path_for("/maps/place-a.db") == Path("/maps/place-a.tags.json")
    assert active_map.layout_path_for("/maps/place-a/rtabmap.db") == Path("/maps/place-a/rtabmap.tags.json")
    assert active_map.map_name_for("/maps/place-a/rtabmap.db") == "place-a/rtabmap"
    assert active_map.map_name_for("/maps/rtabmap.db") == "rtabmap"


# -- отпечаток: штамп первого узла --------------------------------------------------------------------------------

FIRST = 1797851594.4619715  # «мастерская», 21.12.2026


def _database(path, nodes=()):
    """База rtabmap в том, что спрашивает отпечаток. Схема таблицы — из DatabaseSchema.sql rtabmap 0.23."""
    with closing(sqlite3.connect(path)) as connection:
        connection.execute(
            "CREATE TABLE Node (id INTEGER NOT NULL, map_id INTEGER NOT NULL, weight INTEGER, stamp FLOAT, pose BLOB, "
            "PRIMARY KEY (id))"
        )
        connection.executemany("INSERT INTO Node (id, map_id, stamp) VALUES (?, 0, ?)", nodes)
        connection.commit()
    return path


def _append(path, *nodes):
    with closing(sqlite3.connect(path)) as connection:
        connection.executemany("INSERT INTO Node (id, map_id, stamp) VALUES (?, 1, ?)", nodes)
        connection.commit()


def test_the_first_node_is_the_one_with_the_smallest_id(tmp_path):
    db = _database(tmp_path / "place-a.db", [(3, FIRST + 2.0), (1, FIRST), (2, FIRST + 1.0)])
    assert active_map.first_node_stamp(str(db)) == FIRST


def test_fingerprint_survives_appending_and_a_copy_but_not_a_new_map(tmp_path):
    """Дозапись («продолжи съёмку») и возврат из копии — та же карта; пересъёмка под тем же именем — другая."""
    db = _database(tmp_path / "place-a.db", [(1, FIRST)])
    before = active_map.first_node_stamp(str(db))
    _append(db, *((n, FIRST + n) for n in range(2, 200)))
    backup = Path(shutil.copy(db, tmp_path / "place-a.db.back"))
    assert active_map.same_stamp(before, active_map.first_node_stamp(str(db)))
    assert active_map.same_stamp(before, active_map.first_node_stamp(str(backup)))
    db.unlink()
    _database(db, [(1, FIRST + 86400.0)])
    assert not active_map.same_stamp(before, active_map.first_node_stamp(str(db)))


def test_a_map_without_nodes_has_no_fingerprint(tmp_path):
    db = _database(tmp_path / "place-a.db")
    assert active_map.first_node_stamp(str(db)) is None
    assert not active_map.same_stamp(None, None)


@pytest.mark.parametrize("content", [None, b"", b"not a database, but long enough to be read as a header" * 4])
def test_an_unreadable_database_says_which_one(tmp_path, content):
    db = tmp_path / "place-a.db"
    if content is not None:
        db.write_bytes(content)
    with pytest.raises(sqlite3.Error, match="place-a.db не прочесть"):
        active_map.first_node_stamp(str(db))
    assert (content is not None) == db.exists()  # чтение базу не создаёт


def test_the_database_is_read_while_rtabmap_holds_it(tmp_path):
    """rtabmap держит базу открытой с незакрытой записью: отпечаток блокировок не берёт и не ждёт."""
    db = _database(tmp_path / "place-a.db", [(1, FIRST)])
    with closing(sqlite3.connect(db, isolation_level=None)) as rtabmap:
        rtabmap.execute("PRAGMA journal_mode = MEMORY")
        rtabmap.execute("BEGIN EXCLUSIVE")
        rtabmap.execute("INSERT INTO Node (id, map_id, stamp) VALUES (2, 0, ?)", (FIRST + 1.0,))
        assert active_map.first_node_stamp(str(db)) == FIRST
        rtabmap.execute("COMMIT")
    assert [p.name for p in tmp_path.iterdir()] == ["place-a.db"]  # ни журналов, ни -wal/-shm рядом


def test_stamp_reads_as_a_date():
    assert active_map.stamp_text(FIRST) == "2026-12-21 11:13:14 UTC"
    assert active_map.stamp_text(float("inf")) == "inf"
    assert active_map.stamp_text(-5.0) == "-5.0"


def test_active_map_is_the_database_and_its_first_node(tmp_path):
    root = tmp_path / "maps"
    root.mkdir()
    default = _database(root / "rtabmap.db", [(1, FIRST)])
    other = _database(root / "place-a.db", [(1, FIRST + 7.0)])
    state = root / ".active_db"
    assert active_map.active_map(str(state), str(default), root.as_posix()) == (str(default), FIRST)
    state.write_text(f"{root.as_posix()}/{other.name}\n", encoding="utf-8")
    now = active_map.active_map(str(state), str(default), root.as_posix())
    assert now == (f"{root.as_posix()}/place-a.db", FIRST + 7.0)
