"""Семантический слой карты — чистое ядро без ROS (ADR-0169, #4369).

Детекции камеры становятся кадром слоя (``visibility``), кадр проходит ворота локализации (``gate``), слой (``layer``)
копит из кадров Предметы карты и старит их по Ожидаемой видимости (``aging``). Нода, хранилище, клички и стены —
следующие PR.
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
from rob_box_perception.map_layer.visibility import Detection, GridView, frame_from_detections

__all__ = [
    "Blocker",
    "CANDIDATE",
    "CONFIRMED",
    "Detection",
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
    "frame_from_detections",
]
