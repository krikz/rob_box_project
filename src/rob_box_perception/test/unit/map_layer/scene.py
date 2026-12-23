"""Нарисованная комната для тестов слоя карты: что в ней стоит, камера 5 кадров/с, часы (ADR-0169 §7.2)."""

from __future__ import annotations

import math
from typing import Dict, Iterable, List, Optional, Tuple

from rob_box_perception.map_layer import (
    Blocker,
    GridView,
    LayerEvent,
    MapFrame,
    MapItem,
    MapLayer,
    MapObservation,
    Pose,
)

FRAME_SEC = 0.2
HALF_VIEW = math.radians(69.7) / 2.0


def pose(x: float, y: float, yaw_deg: float = 0.0) -> Pose:
    return Pose(x, y, math.radians(yaw_deg))


def seen(class_name: str, x: float, y: float, distance_m: float = 2.0, **fields) -> MapObservation:
    return MapObservation(class_name=class_name, x=x, y=y, distance_m=distance_m, **fields)


def free_grid(marks: Iterable[Tuple[float, float, int]] = ()) -> GridView:
    """Пустой пол 12 × 12 м с нулём посередине; ``marks`` — клетки (x, y, значение)."""
    side, resolution = 120, 0.1
    cells = [0] * (side * side)
    for x, y, value in marks:
        cells[int((y + 6.0) / resolution) * side + int((x + 6.0) / resolution)] = value
    return GridView(resolution, -6.0, -6.0, side, side, cells)


class Room:
    """Комната и робот в ней: детектор находит всё, что в поле зрения ближе 4 м, и на каждом кадре."""

    def __init__(self, layer: Optional[MapLayer] = None, grid: Optional[GridView] = None) -> None:
        self.layer = layer or MapLayer()
        self.grid = grid or free_grid()
        self.things: Dict[str, Tuple[str, float, float, float]] = {}
        self.now = 0.0
        self.frame_sec = FRAME_SEC

    def put(self, name: str, x: float, y: float, class_name: str = "", extent_m: float = 0.8) -> None:
        """Поставить или переставить предмет; имя — его класс, если класс не назван."""
        self.things[name] = (class_name or name, x, y, extent_m)

    def take(self, *names: str) -> None:
        for name in names:
            del self.things[name]

    def look(
        self, camera: Pose, frames: int = 15, blockers: Tuple[Blocker, ...] = (), blind: bool = False
    ) -> List[LayerEvent]:
        """Постоять и посмотреть; ``blind`` — детектор ничего не находит."""
        events: List[LayerEvent] = []
        for _ in range(frames):
            observations = () if blind else tuple(self._visible(camera))
            events += self.layer.ingest(MapFrame(self.now, camera, observations, blockers), self.grid)
            self.now += self.frame_sec
        return events

    def drive_by(self, *cameras: Pose, **how) -> List[LayerEvent]:
        """Проезд: взгляды с разных мест, перед ним — минута в другой комнате."""
        self.now += 60.0
        return [event for camera in cameras for event in self.look(camera, **how)]

    def item(self, class_name: str) -> MapItem:
        """Единственный Предмет этого класса."""
        (only,) = [item for item in self.layer.items() if item.class_name == class_name]
        return only

    def state(self, class_name: str) -> str:
        return self.item(class_name).state

    def _visible(self, camera: Pose) -> Iterable[MapObservation]:
        for class_name, x, y, extent_m in self.things.values():
            distance = camera.distance_to(x, y)
            bearing = abs(math.remainder(math.atan2(y - camera.y, x - camera.x) - camera.yaw, math.tau))
            half_width = math.atan2(extent_m / 2.0, distance)
            if distance <= 4.0 and bearing - half_width < HALF_VIEW:
                yield seen(class_name, x, y, distance, extent_m=extent_m, cut_off=bearing + half_width > HALF_VIEW)


def kinds(events: Iterable[LayerEvent]) -> List[str]:
    return [event.kind for event in events]
