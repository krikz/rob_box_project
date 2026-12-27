"""Файл слоя карты (ADR-0169 §5, #4369)."""

from __future__ import annotations

import json
from dataclasses import replace

import pytest

from rob_box_perception.active_map import MapId
from rob_box_perception.map_layer import GONE, MapItem
from rob_box_perception.map_layer.model import HUMAN, Portrait
from rob_box_perception.map_layer.signs import Sign
from rob_box_perception.map_layer.store import Stored, layer_path, load, save

from .scene import pose

SOFA = MapItem(
    item_id="a1",
    class_name="couch",
    state=GONE,
    x=1.23456789,
    y=-0.5,
    extent_m=1.9,
    hits=41,
    first_seen=1797957123.52,
    last_seen=1797957999.0,
    seen_from=(pose(0.0, 0.0), pose(1.0, 0.0, 90.0)),
    misses=1,
    last_missed=1797958000.0,
)


@pytest.fixture
def journal():
    """Журнал ноды: (важность, строка)."""
    return []


@pytest.fixture
def log(journal):
    return lambda level, line: journal.append((level, line))


def test_layer_survives_a_restart(tmp_path, log, journal):
    path = tmp_path / "place-a.1.json"
    save(path, [SOFA])
    assert load(path, log) == Stored((SOFA,))
    assert journal == []


def test_signs_survive_a_restart(tmp_path, log):
    path = tmp_path / "place-a.1.json"
    sign = Sign("s1", "Осторожно, ступенька", "табличка на стене", 1.5, 2.0, 0.3, 0.4, 0.1, 1.0, 2.0, reads=3)
    save(path, [SOFA], [sign])
    assert load(path, log) == Stored((SOFA,), (sign,))


def test_nickname_survives_a_restart(tmp_path, log):
    path = tmp_path / "place-a.1.json"
    portrait = Portrait(
        ("рыжая обивка", "клетчатый плед"),
        "Барсик",
        HUMAN,
        ("Рыжик", "Плюш"),
        rejections=1,
        tries=2,
        asked_at=1797958000.0,
    )
    named = replace(SOFA, portrait=portrait)
    save(path, [named])
    assert load(path, log) == Stored((named,))


@pytest.mark.parametrize(
    "forget",
    [lambda item: item.pop("portrait"), lambda item: item["portrait"].pop("former")],
    ids=["до кличек", "до прежних кличек"],
)
def test_file_of_an_older_node_is_read(tmp_path, log, journal, forget):
    """До кличек, до прежних кличек, до надписей (#7302): чего не было, того нет."""
    path = tmp_path / "place-a.1.json"
    save(path, [SOFA])
    body = json.loads(path.read_text(encoding="utf-8"))
    del body["signs"]
    for item in body["items"]:
        forget(item)
    path.write_text(json.dumps(body), encoding="utf-8")
    assert load(path, log) == Stored((SOFA,))
    assert journal == []


def test_no_file_is_an_empty_layer(tmp_path, log, journal):
    assert load(tmp_path / "place-a.1.json", log) == Stored()
    assert journal == []


@pytest.mark.parametrize(
    "text",
    ["{", "[]", "{}", json.dumps({"v": 2, "items": []}), json.dumps({"v": 1, "items": [{"item_id": "a1"}]})],
    ids=["обрывок", "не запись", "без версии", "чужая версия", "не те поля"],
)
def test_unreadable_file_is_put_aside(tmp_path, log, journal, text):
    path = tmp_path / "place-a.1.json"
    path.write_text(text, encoding="utf-8")
    assert load(path, log) == Stored()
    assert [level for level, _line in journal] == ["error"]
    assert not path.exists()
    assert (tmp_path / "place-a.1.broken").read_text(encoding="utf-8") == text


def test_every_map_has_its_own_file(tmp_path):
    """Карту пересняли под тем же именем — кадр ``map`` другой, и слой у неё другой."""
    first = MapId("/maps/place-a.db", 1797957123.5207)
    again = MapId("/maps/place-a.db", 1797960000.0)
    in_folder = MapId("/maps/place-a/rtabmap.db", 1797957123.5207)
    assert layer_path(tmp_path, first) == tmp_path / "place-a.1797957123521.json"
    assert layer_path(tmp_path, again) == tmp_path / "place-a.1797960000000.json"
    assert layer_path(tmp_path, in_folder) == tmp_path / "place-a" / "rtabmap.1797957123521.json"
