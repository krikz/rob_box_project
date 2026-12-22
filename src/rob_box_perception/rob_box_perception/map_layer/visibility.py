"""Что камера видит и что обязана видеть (ADR-0169 §2.3, «Ожидаемая видимость»).

Детекции камеры → кадр слоя: ширина предмета, обрезана ли рамка, кто что заслонил; Предмет карты → должен ли он
найтись на этом кадре.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, List, Sequence

from rob_box_perception.map_layer.model import MAP_STATUS_OK, Blocker, MapFrame, MapItem, MapObservation, Pose, wrap
from rob_box_perception.map_layer.params import ViewParams

#: Людей в слое нет: они его заслоняют.
_PERSON = "person"


@dataclass(frozen=True)
class Detection:
    """Детекция кадра — поля ``Observation.msg``, нужные слою."""

    class_name: str
    #: Рамка по горизонтали: середина и ширина, пиксели.
    center_px: float
    width_px: float
    #: Точка в ``map``, дальность от камеры и глубина вдоль её оси, м.
    x: float
    y: float
    distance_m: float
    depth_m: float
    position_valid: bool = True
    map_status: str = MAP_STATUS_OK


@dataclass(frozen=True)
class GridView:
    """Сетка карты: поля ``nav_msgs/OccupancyGrid`` без ROS, клетки построчно."""

    resolution: float
    origin_x: float
    origin_y: float
    width: int
    height: int
    cells: Sequence[int]

    def is_free(self, x: float, y: float, occupied_from: int) -> bool:
        """Клетка точно свободна: занятая, неизвестная и вне карты — нет."""
        column = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        if not (0 <= column < self.width and 0 <= row < self.height):
            return False
        return 0 <= self.cells[row * self.width + column] < occupied_from


def frame_from_detections(
    stamp: float, camera: Pose, detections: Iterable[Detection], image_width: float, params: ViewParams
) -> MapFrame:
    """Кадр слоя из всех детекций кадра камеры: люди — заслоны, остальные — наблюдения."""
    focal = image_width / 2.0 / math.tan(params.camera_hfov_rad / 2.0)
    observations: List[MapObservation] = []
    blockers: List[Blocker] = []
    for one in detections:
        if one.class_name == _PERSON:
            blockers.append(_blocker(one, image_width, focal))
            continue
        observations.append(
            MapObservation(
                class_name=one.class_name,
                x=one.x,
                y=one.y,
                distance_m=one.distance_m,
                extent_m=one.width_px * one.depth_m / focal,
                position_valid=one.position_valid,
                map_status=one.map_status,
                cut_off=_is_cut_off(one, image_width, params),
            )
        )
    return MapFrame(stamp, camera, tuple(observations), tuple(blockers))


def _is_cut_off(one: Detection, image_width: float, params: ViewParams) -> bool:
    """Рамка упёрлась в бок кадра или занимает его почти весь: предмет виден не целиком."""
    margin = params.cut_edge_share * image_width
    left, right = one.center_px - one.width_px / 2.0, one.center_px + one.width_px / 2.0
    return left <= margin or right >= image_width - margin or one.width_px > params.cut_width_share * image_width


def _blocker(one: Detection, image_width: float, focal: float) -> Blocker:
    left = math.atan2(image_width / 2.0 - one.center_px + one.width_px / 2.0, focal)
    right = math.atan2(image_width / 2.0 - one.center_px - one.width_px / 2.0, focal)
    return Blocker((left + right) / 2.0, (left - right) / 2.0, one.distance_m if one.position_valid else 0.0)


def expected_visible(item: MapItem, frame: MapFrame, grid: GridView, params: ViewParams) -> bool:
    """Предмет на месте обязан был найтись на этом кадре: целиком в поле зрения, близко и ничем не заслонён."""
    distance = frame.camera.distance_to(item.x, item.y)
    if not params.min_distance_m <= distance <= params.max_distance_m:
        return False
    bearing = wrap(math.atan2(item.y - frame.camera.y, item.x - frame.camera.x) - frame.camera.yaw)
    half_width = math.atan2(item.extent_m / 2.0, distance)
    if abs(bearing) + half_width > params.camera_hfov_rad / 2.0 - params.edge_margin_rad:
        return False
    if any(_hides(blocker, bearing, half_width, distance, params) for blocker in frame.blockers):
        return False
    return _ray_is_clear(item, frame, grid, distance, params)


def _hides(blocker: Blocker, bearing: float, half_width: float, distance: float, params: ViewParams) -> bool:
    apart = abs(wrap(blocker.bearing - bearing))
    return apart < blocker.half_width + half_width and blocker.distance_m <= distance + params.blocker_slack_m


def _ray_is_clear(item: MapItem, frame: MapFrame, grid: GridView, distance: float, params: ViewParams) -> bool:
    """Луч от камеры до ближней грани: сам Предмет на карте тоже стоит занятыми клетками и себя не заслоняет."""
    reach = max(0.0, distance - max(item.extent_m / 2.0, 0.3))
    steps = max(1, math.ceil(reach / (grid.resolution / 2.0)))
    for step in range(steps + 1):
        share = reach / distance * step / steps
        x = frame.camera.x + (item.x - frame.camera.x) * share
        y = frame.camera.y + (item.y - frame.camera.y) * share
        if not grid.is_free(x, y, params.occupied_from):
            return False
    return True
