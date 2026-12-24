"""Тот ли это Предмет: ворота сопоставления, повторная встреча, близнецы (ADR-0169 §2.3, #4369)."""

from __future__ import annotations

import math
from dataclasses import replace
from typing import List, Optional, Sequence, Tuple, Union

from rob_box_core.object_classes import is_static_inanimate

from rob_box_perception.map_layer.model import CANDIDATE, CONFIRMED, MapFrame, MapItem, MapObservation
from rob_box_perception.map_layer.params import MapLayerParams

#: Класс, место и ширина у Предмета и у наблюдения зовутся одинаково.
Thing = Union[MapItem, MapObservation]


def whole_and_partial(
    observations: Sequence[MapObservation], params: MapLayerParams
) -> Tuple[List[MapObservation], List[MapObservation]]:
    """Наблюдения классов профиля: целые — вклад; обрезанные краем и вне дальности — только «предмет тут»."""
    whole: List[MapObservation] = []
    partial: List[MapObservation] = []
    for obs in observations:
        if not is_static_inanimate(obs.class_name):
            continue
        in_range = params.min_distance_m <= obs.distance_m <= params.max_distance_m
        (whole if in_range and not obs.cut_off else partial).append(obs)
    return whole, partial


def distance(item: MapItem, seen: Thing, params: MapLayerParams) -> Optional[float]:
    """Сколько от Предмета до увиденного, м. Другой класс или за воротами — ``None``: это не он."""
    if item.class_name != seen.class_name:
        return None
    apart = math.hypot(item.x - seen.x, item.y - seen.y)
    return apart if apart <= params.gate(item.extent_m) else None


def may_be_part(item: MapItem, seen: Thing, params: MapLayerParams) -> bool:
    """Обрезанная рамка может быть частью этого Предмета."""
    limit = params.gate(item.extent_m) + item.extent_m / 2.0
    return item.class_name == seen.class_name and math.hypot(item.x - seen.x, item.y - seen.y) <= limit


def is_twin(item: MapItem, other: Thing, params: MapLayerParams) -> bool:
    """Два предмета одного класса так близко стоять не могут: это один."""
    limit = max(params.same_item_m, item.extent_m / 2.0, other.extent_m / 2.0)
    return item.class_name == other.class_name and math.hypot(item.x - other.x, item.y - other.y) <= limit


def seen_again(item: MapItem, obs: MapObservation, frame: MapFrame, params: MapLayerParams) -> MapItem:
    """Предмет после ещё одного попадания: место и ширина уточнены, промахи забыты."""
    weight = min(item.hits, params.place_memory_hits)
    seen_from = item.seen_from
    if all(params.is_new_view(pose, frame.camera) for pose in seen_from):
        seen_from = (*seen_from, frame.camera)[-params.max_seen_from :]
    return replace(
        item,
        state=CANDIDATE if item.state == CANDIDATE else CONFIRMED,
        x=(item.x * weight + obs.x) / (weight + 1),
        y=(item.y * weight + obs.y) / (weight + 1),
        extent_m=(item.extent_m * weight + obs.extent_m) / (weight + 1),
        hits=item.hits + 1,
        last_seen=frame.stamp,
        seen_from=seen_from,
        misses=0,
    )
