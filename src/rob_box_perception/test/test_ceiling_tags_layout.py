"""Раскладка меток потолка активной карты (#6760): какая база активна, файл рядом с ней, смена карты, стенд HIL."""

import importlib.util
import json
import os
from pathlib import Path

import pytest

from rob_box_perception import ceiling_tags_layout_node as lay

REPO = Path(__file__).resolve().parents[3]
ACTIVE_DB = REPO / "docker" / "main" / "scripts" / "rtabmap" / "active_db.py"


def _active_db_module():
    spec = importlib.util.spec_from_file_location("active_db_for_layout_test", ACTIVE_DB)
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
    assert lay.is_allowed_db_path(path) == ORIGINAL.is_allowed_db_path(path)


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
    ours = lay.resolve_active_db(str(state_file), "/maps/rtabmap.db")
    theirs = ORIGINAL.resolve(str(state_file), "/maps/rtabmap.db")
    assert ours == theirs


def test_layout_file_sits_next_to_the_database():
    assert lay.layout_path_for("/maps/place-a.db") == Path("/maps/place-a.tags.json")
    assert lay.layout_path_for("/maps/place-a/rtabmap.db") == Path("/maps/place-a/rtabmap.tags.json")
    assert lay.map_name_for("/maps/place-a/rtabmap.db") == "place-a/rtabmap"
    assert lay.map_name_for("/maps/rtabmap.db") == "rtabmap"


# -- такты: смена карты и файла -----------------------------------------------------------------------------------


def _layout(tags):
    return {"version": 1, "frame": "map", "source": "survey", "family": "36h11", "size": 0.119, "tags": tags}


@pytest.fixture
def maps(tmp_path):
    root = tmp_path / "maps"
    root.mkdir()
    for name in ("rtabmap.db", "place-a.db", "place-b.db"):
        (root / name).write_bytes(b"sqlite")
    return root


def _activate(maps, name):
    (maps / ".active_db").write_text(f"{maps / name}\n", encoding="utf-8")


def _active(maps):
    return lay.ActiveLayout(str(maps / ".active_db"), str(maps / "rtabmap.db"), str(maps))


def test_layout_of_the_active_map_goes_out_and_follows_a_map_switch(maps):
    (maps / "place-a.tags.json").write_text(json.dumps(_layout({"79": {"x": 1.5, "y": 0.2, "z": 1.6}})), "utf-8")
    _activate(maps, "place-a.db")
    active = _active(maps)
    first = active.tick()
    assert json.loads(first.message)["tags"] == {"79": {"x": 1.5, "y": 0.2, "z": 1.6}}
    assert "place-a.tags.json: 1 меток" in first.note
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
    assert tick.message is None and "не издаю" in tick.note
    assert active.tick().message is None


def test_a_rewritten_file_is_read_again(maps):
    _activate(maps, "place-a.db")
    path = maps / "place-a.tags.json"
    path.write_text(json.dumps(_layout({"79": {"x": 1.5, "y": 0.2}})), "utf-8")
    active = _active(maps)
    active.tick()
    path.write_text(json.dumps(_layout({"79": {"x": 1.5, "y": 0.2}, "80": {"x": 2.0, "y": 0.4}})), "utf-8")
    os.utime(path, ns=(path.stat().st_atime_ns, path.stat().st_mtime_ns + 1_000_000_000))
    assert set(json.loads(active.tick().message)["tags"]) == {"79", "80"}


def test_a_broken_file_is_not_published(maps):
    _activate(maps, "place-a.db")
    (maps / "place-a.tags.json").write_text("{not json", "utf-8")
    tick = _active(maps).tick()
    assert tick.message is None and "не издаю" in tick.note


def test_an_explicit_file_ignores_the_active_map(maps, tmp_path):
    explicit = tmp_path / "bench.tags.json"
    explicit.write_text(json.dumps(_layout({"5": {"x": 0.0, "y": 0.0}})), "utf-8")
    active = lay.ActiveLayout(str(maps / ".active_db"), str(maps / "rtabmap.db"), str(maps), str(explicit))
    assert set(json.loads(active.tick().message)["tags"]) == {"5"}


# -- стенд HIL: тему издаёт сим ------------------------------------------------------------------------------------


def test_node_yields_while_someone_else_publishes_the_layout(maps):
    (maps / "place-a.tags.json").write_text(json.dumps(_layout({"79": {"x": 1.5, "y": 0.2}})), "utf-8")
    _activate(maps, "place-a.db")
    active = _active(maps)
    sent, logged = [], []
    lay.run_tick(active, 1, sent.append, logged.append)
    lay.run_tick(active, 1, sent.append, logged.append)
    assert sent == []
    assert sum("молчу" in line for line in logged) == 1
    lay.run_tick(active, 0, sent.append, logged.append)
    assert len(sent) == 1 and "издаю раскладку снова" in logged[-1]
