"""Издатель раскладки меток потолка (#6760): файл рядом с активной базой, отпечаток карты, смена карты, стенд HIL."""

import json
import os
import sqlite3
from contextlib import closing

import pytest

from rob_box_perception import ceiling_tags_layout_node as lay
from rob_box_perception.active_map import MAP_STAMP_KEY

#: Первый узел карт стенда: у каждой базы свой.
FIRST = {"rtabmap.db": 1797000000.25, "place-a.db": 1797432067.431056, "place-b.db": 1797851594.4619715}
NEW_MAP = 1797900000.5


def _database(path, *stamps):
    """База rtabmap в том, что спрашивает издатель: номер и штамп узла."""
    path.unlink(missing_ok=True)
    with closing(sqlite3.connect(path)) as connection:
        connection.execute("CREATE TABLE Node (id INTEGER NOT NULL, stamp FLOAT, PRIMARY KEY (id))")
        connection.executemany("INSERT INTO Node VALUES (?, ?)", list(enumerate(stamps, start=1)))
        connection.commit()
    _touch(path)


def _touch(path):
    """Время файла — вперёд: два изменения подряд на крупных часах файловой системы не слились в одно."""
    _touch.later += 1_000_000_000
    os.utime(path, ns=(path.stat().st_atime_ns, path.stat().st_mtime_ns + _touch.later))


_touch.later = 0


def _write_layout(maps, tags, name="place-a", **fields):
    layout = {"version": 1, "frame": "map", "source": "survey", "family": "36h11", "size": 0.119}
    layout[MAP_STAMP_KEY] = FIRST[f"{name}.db"]
    layout.update(fields)
    path = maps / f"{name}.tags.json"
    path.write_text(json.dumps({**layout, "tags": tags}), "utf-8")
    _touch(path)
    return path


@pytest.fixture
def maps(tmp_path):
    root = tmp_path / "maps"
    root.mkdir()
    for name, stamp in FIRST.items():
        _database(root / name, stamp, stamp + 1.0)
    return root


def _activate(maps, name):
    (maps / ".active_db").write_text(f"{maps.as_posix()}/{name}\n", encoding="utf-8")


def _active(maps):
    return lay.ActiveLayout(str(maps / ".active_db"), str(maps / "rtabmap.db"), maps.as_posix())


# -- такты: смена карты и файла -----------------------------------------------------------------------------------


def test_layout_of_the_active_map_goes_out_and_follows_a_map_switch(maps):
    _write_layout(maps, {"79": {"x": 1.5, "y": 0.2, "z": 1.6}})
    _activate(maps, "place-a.db")
    active = _active(maps)
    first = active.tick()
    assert json.loads(first.message)["tags"] == {"79": {"x": 1.5, "y": 0.2, "z": 1.6}}
    assert "place-a.tags.json: 1 меток" in first.note and first.level == "info"
    again = active.tick()
    assert again.message == first.message and again.note is None  # ничего не поменялось — журнал молчит
    _activate(maps, "place-b.db")  # load_database на карту без раскладки
    switched = active.tick()
    assert json.loads(switched.message) == {
        "version": 1,
        "frame": "map",
        "source": "none",
        "map": "place-b",
        "tags": {},
    }
    assert "издаю пустую" in switched.note
    assert active.tick().message == switched.message  # пустая повторяется, пока у карты нет своей


def test_without_any_layout_nothing_is_published(maps):
    active = _active(maps)  # файла состояния нет — база из compose, раскладки у неё нет
    tick = active.tick()
    assert tick.message is None and "не издаю" in tick.note and tick.level == "info"
    assert active.tick().message is None


def test_a_rewritten_file_is_read_again(maps):
    _activate(maps, "place-a.db")
    _write_layout(maps, {"79": {"x": 1.5, "y": 0.2}})
    active = _active(maps)
    active.tick()
    _write_layout(maps, {"79": {"x": 1.5, "y": 0.2}, "80": {"x": 2.0, "y": 0.4}})
    assert set(json.loads(active.tick().message)["tags"]) == {"79", "80"}


@pytest.mark.parametrize("content", ["{not json", "[]", '"map"', "{}"])
def test_a_broken_file_is_not_published(maps, content):
    _activate(maps, "place-a.db")
    (maps / "place-a.tags.json").write_text(content, "utf-8")
    tick = _active(maps).tick()
    assert tick.message is None and "не издаю" in tick.note and tick.level == "warning"


def test_an_explicit_file_ignores_the_active_map(maps, tmp_path):
    explicit = tmp_path / "bench.tags.json"
    explicit.write_text(json.dumps({"frame": "map", "tags": {"5": {"x": 0.0, "y": 0.0}}}), "utf-8")
    active = lay.ActiveLayout(str(maps / ".active_db"), str(maps / "rtabmap.db"), maps.as_posix(), str(explicit))
    assert set(json.loads(active.tick().message)["tags"]) == {"5"}


# -- отпечаток: раскладка снята по этой самой базе ------------------------------------------------------------------


def test_a_map_shot_again_under_the_same_name_drops_the_old_layout(maps):
    """«Начни съёмку» с тем же именем стирает базу, а файл раскладки рядом остаётся — от прежнего кадра ``map``."""
    _write_layout(maps, {"79": {"x": 1.5, "y": 0.2}})
    _activate(maps, "place-a.db")
    active = _active(maps)
    assert json.loads(active.tick().message)["tags"]
    _database(maps / "place-a.db")  # съёмка началась, узлов ещё нет
    started = active.tick()
    assert json.loads(started.message)["tags"] == {} and "ни одного узла" in started.note
    _database(maps / "place-a.db", NEW_MAP)
    shot = active.tick()
    assert json.loads(shot.message) == json.loads(lay.empty_message("place-a"))
    assert shot.level == "warning"
    assert "снята по другой карте — той, что начата 2026-12-16 14:41:07 UTC" in shot.note
    assert "а эта начата 2026-12-22 00:40:00 UTC" in shot.note and lay.RUNBOOK in shot.note
    _write_layout(maps, {"79": {"x": 0.3, "y": 0.1}}, **{MAP_STAMP_KEY: NEW_MAP})  # сняли заново
    assert json.loads(active.tick().message)["tags"] == {"79": {"x": 0.3, "y": 0.1}}


def test_after_a_restart_a_foreign_layout_is_not_published_at_all(maps):
    _write_layout(maps, {"79": {"x": 1.5, "y": 0.2}}, **{MAP_STAMP_KEY: NEW_MAP})
    _activate(maps, "place-a.db")
    tick = _active(maps).tick()
    assert tick.message is None and "снята по другой карте" in tick.note and tick.level == "warning"


def test_nodes_added_to_the_same_map_keep_the_layout_and_the_journal_quiet(maps):
    """«Продолжи съёмку» пишет в ту же базу каждую секунду: раскладка та же, строка в журнале — одна."""
    _write_layout(maps, {"79": {"x": 1.5, "y": 0.2}})
    _activate(maps, "place-a.db")
    active = _active(maps)
    first = active.tick()
    for count in range(2, 6):
        _database(maps / "place-a.db", *(FIRST["place-a.db"] + n for n in range(count)))
        tick = active.tick()
        assert tick.message == first.message and tick.note is None


def test_the_reason_is_told_once_while_a_new_map_grows(maps):
    _write_layout(maps, {"79": {"x": 1.5, "y": 0.2}})
    _activate(maps, "place-a.db")
    active = _active(maps)
    notes = []
    for count in range(1, 6):
        _database(maps / "place-a.db", *(NEW_MAP + n for n in range(count)))
        notes.append(active.tick().note)
    assert notes[0] is not None and notes[1:] == [None] * 4


@pytest.mark.parametrize("stamp", [None, "вчера"])
def test_a_layout_that_does_not_say_its_map_is_not_published(maps, stamp):
    """Файл без отпечатка — снят до этой правки или написан руками: чей он, не узнать."""
    _write_layout(maps, {"79": {"x": 1.5, "y": 0.2}}, **{MAP_STAMP_KEY: stamp})
    _activate(maps, "place-a.db")
    tick = _active(maps).tick()
    assert tick.message is None and MAP_STAMP_KEY in tick.note and tick.level == "warning"


def test_a_database_caught_in_the_middle_of_a_write_is_asked_again(maps, monkeypatch):
    """Ошибка чтения — не приговор: на следующем такте спросить ещё раз, хотя файлы с тех пор не менялись."""
    _write_layout(maps, {"79": {"x": 1.5, "y": 0.2}})
    _activate(maps, "place-a.db")
    active = _active(maps)
    answers = [sqlite3.DatabaseError("базу place-a.db не прочесть (malformed)"), FIRST["place-a.db"]]

    def first_node_stamp(_db):
        answer = answers.pop(0)
        if isinstance(answer, Exception):
            raise answer
        return answer

    monkeypatch.setattr(lay, "first_node_stamp", first_node_stamp)
    caught = active.tick()
    assert caught.message is None and "не прочесть" in caught.note and caught.level == "warning"
    assert json.loads(active.tick().message)["tags"] == {"79": {"x": 1.5, "y": 0.2}}


# -- стенд HIL: тему издаёт сим ------------------------------------------------------------------------------------


def test_node_yields_while_someone_else_publishes_the_layout(maps):
    _write_layout(maps, {"79": {"x": 1.5, "y": 0.2}})
    _activate(maps, "place-a.db")
    active = _active(maps)
    sent, logged = [], []

    def log(level, line):
        logged.append((level, line))

    lay.run_tick(active, 1, sent.append, log)
    lay.run_tick(active, 1, sent.append, log)
    assert sent == []
    assert sum("молчу" in line for _level, line in logged) == 1
    lay.run_tick(active, 0, sent.append, log)
    assert len(sent) == 1 and "издаю раскладку снова" in logged[-1][1]


def test_a_refused_layout_goes_to_the_journal_as_a_warning(maps):
    _write_layout(maps, {"79": {"x": 1.5, "y": 0.2}}, **{MAP_STAMP_KEY: NEW_MAP})
    _activate(maps, "place-a.db")
    logged = []
    lay.run_tick(_active(maps), 0, pytest.fail, lambda level, line: logged.append(level))
    assert logged == ["warning"]
