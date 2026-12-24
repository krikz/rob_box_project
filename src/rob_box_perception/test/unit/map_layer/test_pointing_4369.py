"""«Этот диван» — какой: решают последние кадры камеры (ADR-0169 §3, #4369)."""

from __future__ import annotations

from dataclasses import replace

import pytest

from rob_box_perception.map_layer import CONFIRMED, GONE, MapFrame, MapItem, MapObservation
from rob_box_perception.map_layer.params import MapLayerParams
from rob_box_perception.map_layer.pointing import item_in_front

from .scene import pose, seen

PARAMS = MapLayerParams()
COUCH = MapItem("couch", "couch", CONFIRMED, x=2.8, y=0.0, extent_m=1.8, hits=9, first_seen=1.0, last_seen=2.0)
CHAIR = replace(COUCH, item_id="chair", class_name="chair", x=2.0, y=1.0, extent_m=0.5)
SIDE_COUCH = replace(COUCH, item_id="side couch", x=2.8, y=2.5)

COUCH_SEEN = seen("couch", 2.8, 0.0, 2.8, extent_m=1.8)
CHAIR_SEEN = seen("chair", 2.0, 1.0, 2.2, extent_m=0.5)


def _frame(*observations: MapObservation, yaw_deg: float = 0.0) -> MapFrame:
    return MapFrame(1.0, pose(0.0, 0.0, yaw_deg), observations)


def _ahead(*frames: MapFrame, class_name: str = "", items=(COUCH, CHAIR, SIDE_COUCH)) -> str:
    """Номер Предмета перед камерой, а не нашёлся — почему."""
    item, trouble = item_in_front(frames, items, class_name, PARAMS)
    return trouble or item.item_id


@pytest.mark.parametrize(
    "class_name, yaw_deg, item_id",
    [("", 0.0, "couch"), ("", 30.0, "chair"), ("chair", 0.0, "chair")],
    ids=["диван прямо", "повернулся к стулу", "сказали «этот стул»"],
)
def test_this_is_what_the_camera_looks_at(class_name, yaw_deg, item_id):
    assert _ahead(_frame(CHAIR_SEEN, COUCH_SEEN, yaw_deg=yaw_deg), class_name=class_name) == item_id


def test_of_two_on_the_axis_the_nearest_is_meant():
    """Стул стоит перед диваном: ось камеры проходит через оба."""
    chair = replace(CHAIR, y=0.0)
    chair_seen = replace(CHAIR_SEEN, y=0.0, distance_m=2.0)
    assert _ahead(_frame(COUCH_SEEN, chair_seen), items=(COUCH, chair)) == "chair"


def test_wide_couch_is_ahead_where_its_edge_is():
    """Робот смотрит в край дивана, а середина маленького стула к оси ближе."""
    chair_seen = replace(CHAIR_SEEN, y=0.5)
    assert _ahead(_frame(replace(COUCH_SEEN, y=-0.85), chair_seen), items=(replace(COUCH, y=-0.85), CHAIR)) == "couch"


def test_one_blind_frame_does_not_change_the_answer():
    """Детектор теряет диван на кадр-другой и видит тогда один стул."""
    both = _frame(COUCH_SEEN, CHAIR_SEEN)
    assert _ahead(_frame(CHAIR_SEEN), both, _frame(), both) == "couch"


def test_equal_votes_go_to_the_fresh_frame():
    assert _ahead(_frame(CHAIR_SEEN), _frame(COUCH_SEEN)) == "chair"


@pytest.mark.parametrize(
    "couch",
    [replace(COUCH_SEEN, y=-1.4, extent_m=0.4, cut_off=True), replace(COUCH_SEEN, x=2.2, distance_m=0.5)],
    ids=["виден край", "вплотную"],
)
def test_couch_that_does_not_fit_the_frame_is_known_too(couch):
    """К вещи подходят близко, и она вылезает за кадр: места по ней не уточнить, а узнать — можно."""
    assert _ahead(_frame(couch)) == "couch"


def test_couch_on_the_map_nearest_to_the_seen_one_is_meant():
    twin = replace(COUCH, item_id="twin", x=3.8)
    assert _ahead(_frame(replace(COUCH_SEEN, x=3.4)), items=(COUCH, twin)) == "twin"


@pytest.mark.parametrize(
    "class_name, trouble",
    [
        ("", "Не вижу перед собой ничего из того, что отмечаю на карте"),
        ("bed", "Не вижу перед собой: кровать"),
    ],
)
def test_nothing_to_name(class_name, trouble):
    """Человек, кружка и робот-пылесос — не мебель."""
    assert _ahead(class_name=class_name) == trouble
    assert _ahead(_frame(), _frame(seen("person", 2.0, 0.0)), class_name=class_name) == trouble


@pytest.mark.parametrize("items", [(), (SIDE_COUCH,), (replace(COUCH, state=GONE),)], ids=["пусто", "другой", "пропал"])
def test_seen_but_not_on_the_map_yet(items):
    assert _ahead(_frame(COUCH_SEEN), items=items) == "Вижу, но на карте ещё не отметил: диван"
