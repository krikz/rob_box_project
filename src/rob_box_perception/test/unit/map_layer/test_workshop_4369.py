"""Слой на настоящих детекциях: мастерская, где один стул, на нём человек, и открытый стеллаж (ADR-0169 §2.3, #4369).

``workshop_2026_12_21.json`` — числа записи с робота. По ней выбраны пороги с пометкой «замер» в ``params.py``:
детектор зовёт стеллаж во весь кадр холодильником, рисует на стуле две рамки и пропускает его до 6 кадров подряд.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Iterable, List

import pytest

from rob_box_perception.camera_frame import CameraFrame, Detection, Place
from rob_box_perception.map_layer import CONFIRMED, MapLayer, Pose, ViewParams, map_frame

from .scene import free_grid, kinds

RECORD = json.loads((Path(__file__).parent / "workshop_2026_12_21.json").read_text(encoding="utf-8"))
CHAIR = Pose(-0.12, -1.14, 0.0)


@pytest.fixture(params=[0.2, 0.5], ids=["вся запись", "как у детектора"])
def tick(request) -> float:
    """Секунд на кадр: запись — 5 кадров/с, детектор на роботе отдаёт 2."""
    return request.param


def _watch(layer: MapLayer, part: str, tick: float, without: Iterable[str] = (), start: float = 220.0) -> List[str]:
    """Прогнать кадры записи и вернуть перемены в слое; ``without`` — классы, которых на кадрах как будто нет."""
    events = []
    last_of_tick = {round(row[0] / tick): row for row in RECORD[part]}
    for stamp, x, y, yaw, boxes in last_of_tick.values():
        detections = tuple(Detection(*box[:3], Place(*box[3:])) for box in boxes if box[0] not in without)
        frame = CameraFrame(start + stamp, RECORD["image_width"], (x, y, yaw), "ok", detections)
        events += layer.ingest(map_frame(frame, ViewParams()), free_grid())
    return kinds(events)


@pytest.fixture
def layer(tick) -> MapLayer:
    """Слой после первого оборота робота."""
    layer = MapLayer()
    assert _watch(layer, "turn", tick, start=0.0) == ["confirmed"]
    return layer


def test_one_turn_puts_one_chair_on_the_map(layer):
    """Ни холодильника вместо стеллажа, ни второго стула."""
    (item,) = layer.items()
    assert (item.class_name, item.state) == ("chair", CONFIRMED)
    assert CHAIR.distance_to(item.x, item.y) < 0.1
    assert item.extent_m == pytest.approx(0.65, abs=0.1)


@pytest.mark.parametrize("part", ["turn", "still"])
def test_chair_in_its_place_does_not_age(layer, tick, part):
    """Человека из кадров убрали, иначе за ним спрятались бы пропуски детектора."""
    assert _watch(layer, part, tick, without=["person"]) == []


@pytest.mark.parametrize("part", ["turn", "still"])
def test_missing_chair_becomes_stale(layer, tick, part):
    assert _watch(layer, part, tick, without=["chair", "person"]) == ["stale"]


@pytest.mark.parametrize("part", ["turn", "still"])
def test_chair_under_a_person_does_not_age(layer, tick, part):
    """Детектор потерял стул, но на нём сидят: не видно — не значит нет."""
    assert _watch(layer, part, tick, without=["chair"]) == []
