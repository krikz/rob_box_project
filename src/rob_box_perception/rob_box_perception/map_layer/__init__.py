"""Семантический слой карты — чистое ядро без ROS (ADR-0169, #4369).

Кадр камеры становится кадром слоя (``visibility``) и проходит ворота локализации (``gate``); слой (``layer``) копит из
кадров Предметы карты и старит их по Ожидаемой видимости (``aging``). Файл слоя — ``store``; ``runner`` соединяет всё
это для ноды. Сама нода, клички и стены — следующие PR.
"""

from rob_box_perception.map_layer.gate import LayerFeed, LocalizationGate
from rob_box_perception.map_layer.layer import MapLayer
from rob_box_perception.map_layer.model import (
    CANDIDATE,
    CONFIRMED,
    GONE,
    STALE,
    Blocker,
    LayerEvent,
    MapFrame,
    MapItem,
    MapObservation,
    Pose,
)
from rob_box_perception.map_layer.params import MapLayerParams, ViewParams
from rob_box_perception.map_layer.visibility import GridView, map_frame

__all__ = [
    "Blocker",
    "CANDIDATE",
    "CONFIRMED",
    "GONE",
    "GridView",
    "LayerEvent",
    "LayerFeed",
    "LocalizationGate",
    "MapFrame",
    "MapItem",
    "MapLayer",
    "MapLayerParams",
    "MapObservation",
    "Pose",
    "STALE",
    "ViewParams",
    "map_frame",
]
