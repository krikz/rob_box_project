"""Слой карты: что в него попадает, когда Предмет рождается, где стоит и когда подтверждён (ADR-0169 §2.3, #4369).

Запуск:
    python3 -m pytest src/rob_box_perception/test/unit/map_layer -v --no-cov
"""

from __future__ import annotations

import math

import pytest
from rob_box_core.object_classes import STATIC_INANIMATE_CLASSES

from rob_box_perception.map_layer import CANDIDATE, CONFIRMED, MapFrame, MapLayer, MapLayerParams

from .scene import kinds, pose, seen

HERE = pose(0.0, 0.0)
ASIDE = pose(1.0, 0.0)


def _show(layer: MapLayer, *observations, start: float = 0.0, cameras=(HERE, HERE, HERE, ASIDE, ASIDE)):
    """Одно и то же на нескольких кадрах подряд, с двух мест."""
    events = []
    for index, camera in enumerate(cameras):
        events += layer.ingest(MapFrame(start + index, camera, observations))
    return events


def test_named_class_becomes_confirmed_item():
    layer = MapLayer()
    events = _show(layer, seen("chair", 1.0, 2.0))
    (item,) = layer.items()
    assert (item.class_name, item.state) == ("chair", CONFIRMED)
    assert (item.x, item.y, item.hits, len(item.seen_from)) == (1.0, 2.0, 5, 2)
    assert (item.first_seen, item.last_seen) == (0.0, 4.0)
    assert kinds(events) == ["confirmed"] and events[0].item == item


def test_one_view_is_not_enough():
    """Ошибка одного ракурса повторяется на каждом кадре: сколько ни стой, это одно свидетельство."""
    layer = MapLayer()
    assert _show(layer, seen("chair", 1.0, 2.0), cameras=[HERE] * 100) == []
    assert [item.state for item in layer.items()] == [CANDIDATE]


@pytest.mark.parametrize(
    "camera, is_new",
    [
        (pose(0.45, 0.0), False),
        (pose(0.0, 0.55), True),
        (pose(0.0, 0.0, 19.0), False),
        (pose(0.0, 0.0, -21.0), True),
        (pose(0.0, 0.0, 359.0), False),
    ],
)
def test_new_view_is_another_place_or_angle(camera, is_new):
    assert MapLayerParams().is_new_view(HERE, camera) is is_new


@pytest.mark.parametrize("class_name", ["cup", "person", "wardrobe", "shelf"])
def test_other_classes_never_enter(class_name):
    layer = MapLayer()
    _show(layer, seen(class_name, 1.0, 1.0))
    assert layer.items() == ()


def test_every_named_class_enters():
    layer = MapLayer()
    layer.ingest(MapFrame(0.0, HERE, tuple(seen(name, 0.0, 0.0) for name in STATIC_INANIMATE_CLASSES)))
    assert sorted(item.class_name for item in layer.items()) == sorted(STATIC_INANIMATE_CLASSES)


@pytest.mark.parametrize(
    "fields",
    [
        {"distance_m": 0.3},
        {"distance_m": 5.0},
        {"position_valid": False},
        {"map_status": "no_transform"},
        {"cut_off": True},
    ],
)
def test_unreliable_place_makes_no_item(fields):
    layer = MapLayer()
    _show(layer, seen("tv", 1.0, 1.0, **fields))
    assert layer.items() == ()


def test_not_a_number_makes_no_item():
    layer = MapLayer()
    _show(layer, seen("tv", math.nan, 1.0))
    assert layer.items() == ()


def test_cut_off_box_does_not_move_a_known_item():
    layer = MapLayer()
    _show(layer, seen("couch", 2.0, 0.0, extent_m=2.0))
    before = layer.items()
    _show(layer, seen("couch", 2.9, 0.0, extent_m=0.4, cut_off=True), start=10.0)
    assert layer.items() == before


def test_far_items_of_one_class_stay_two():
    layer = MapLayer()
    _show(layer, seen("chair", 0.0, 0.0), seen("chair", 3.0, 0.0))
    assert [item.state for item in layer.items()] == [CONFIRMED, CONFIRMED]


def test_neighbours_of_different_classes_stay_two():
    layer = MapLayer()
    _show(layer, seen("chair", 1.0, 0.0), seen("dining table", 1.2, 0.0))
    assert sorted(item.class_name for item in layer.items()) == ["chair", "dining table"]


def test_two_boxes_on_one_chair_are_one_item():
    """Замер мастерской: детектор рисует на одном стуле две рамки, точки в 0,11–0,12 м друг от друга."""
    layer = MapLayer()
    _show(layer, seen("chair", 1.0, 0.0), seen("chair", 1.12, 0.0))
    (item,) = layer.items()
    assert item.hits == 5


def test_items_that_came_together_become_one():
    """Диван впервые увидели с двух концов: места уточнились, и это один диван — тот, что известнее."""
    layer = MapLayer(MapLayerParams(place_memory_hits=1))
    _show(layer, seen("couch", 0.0, 0.0, extent_m=2.0))
    _show(layer, seen("couch", 1.6, 0.0, extent_m=2.0), start=10.0)
    old, new = sorted(layer.items(), key=lambda item: item.first_seen)
    events = _show(layer, seen("couch", 0.7, 0.0, extent_m=2.0), start=20.0)
    assert kinds(events) == ["merged"]
    assert (events[0].item.item_id, events[0].other_id) == (old.item_id, new.item_id)
    assert [item.item_id for item in layer.items()] == [old.item_id]


def test_place_follows_a_nudged_chair():
    """Стул сдвинули на полметра после долгой стоянки: место догоняет, а не тянет к тысяче старых кадров."""
    layer = MapLayer()
    _show(layer, seen("chair", 1.0, 0.0), cameras=[HERE] * 500 + [ASIDE] * 500)
    _show(layer, seen("chair", 1.5, 0.0), start=2000.0, cameras=[HERE] * 90)
    (item,) = layer.items()
    assert item.x == pytest.approx(1.5, abs=0.05)


def test_views_are_kept_up_to_the_limit():
    layer = MapLayer(MapLayerParams(max_seen_from=3))
    _show(layer, seen("bed", 2.0, 2.0), cameras=[pose(float(step), 0.0) for step in range(6)])
    (item,) = layer.items()
    assert [camera.x for camera in item.seen_from] == [3.0, 4.0, 5.0]


def test_candidate_is_forgotten_after_the_window():
    layer = MapLayer(MapLayerParams(confirm_window_sec=10.0))
    layer.ingest(MapFrame(0.0, HERE, (seen("bench", 1.0, 1.0),)))
    layer.ingest(MapFrame(9.0, HERE))
    assert len(layer.items()) == 1
    layer.ingest(MapFrame(11.0, HERE))
    assert layer.items() == ()


def test_confirmed_item_is_not_forgotten_by_time():
    layer = MapLayer()
    _show(layer, seen("bed", 1.0, 1.0))
    layer.ingest(MapFrame(1e6, HERE))
    assert [item.state for item in layer.items()] == [CONFIRMED]


def test_known_items_come_back_from_the_store():
    layer = MapLayer()
    _show(layer, seen("bed", 1.0, 1.0))
    restarted = MapLayer(items=layer.items())
    _show(restarted, seen("bed", 1.05, 1.0), start=100.0)
    (item,) = restarted.items()
    assert (item.item_id, item.hits) == (layer.items()[0].item_id, 10)


def test_wrong_thresholds_are_refused():
    with pytest.raises(ValueError, match="same_item_m"):
        MapLayerParams(same_item_m=1.0, match_min_m=0.6)
