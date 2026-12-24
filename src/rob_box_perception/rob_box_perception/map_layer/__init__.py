"""Семантический слой карты — чистое ядро без ROS (ADR-0169, #4369).

Кадр камеры становится кадром слоя (``visibility``) и проходит ворота локализации (``gate``); слой (``layer``) копит из
кадров Предметы карты, сопоставляя увиденное с известным (``matching``), и старит их по Ожидаемой видимости (``aging``).
Приметы и кличку Предмету даёт облачная модель: вопрос и ответ — ``portraits``, что из ответа взять — ``naming``. Там же
кличка от человека; чтобы на карте она была у одного Предмета, следит ``nicknames``, а какой предмет назвали
«этим», решает ``pointing``. Файл слоя — ``store``; ``runner`` соединяет всё это для ноды
``rob_box_perception.map_layer_node``. Стены — следующий PR.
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
