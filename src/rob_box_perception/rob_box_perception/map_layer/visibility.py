"""Что камера видит и что обязана видеть (ADR-0169 §2.3, «Ожидаемая видимость»).

Кадр камеры → кадр слоя: ширина предмета, обрезана ли рамка, кто что заслонил; Предмет карты → должен ли он найтись на
этом кадре.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence

from rob_box_perception.camera_frame import CameraFrame, Detection
from rob_box_perception.map_layer.model import Blocker, MapFrame, MapItem, MapObservation, Pose, wrap
from rob_box_perception.map_layer.params import ViewParams

#: Людей в слое нет: они его заслоняют.
_PERSON = "person"
#: Кадры реже этого — о повороте между ними судить нельзя, с. Детектор отдаёт 2 кадра/с, и один может пропасть.
_MAX_FRAME_GAP_SEC = 1.25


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


def map_frame(frame: CameraFrame, params: ViewParams) -> MapFrame:
    """Кадр слоя из кадра камеры, чьё место на карте известно: люди — заслоны, остальные — наблюдения."""
    focal = frame.image_width / 2.0 / math.tan(params.camera_hfov_rad / 2.0)
    observations: List[MapObservation] = []
    blockers: List[Blocker] = []
    for one in frame.detections:
        if one.class_name == _PERSON:
            blockers.append(_blocker(one, frame.image_width, focal))
        elif one.place is not None:
            observations.append(
                MapObservation(
                    class_name=one.class_name,
                    x=one.place.x,
                    y=one.place.y,
                    distance_m=one.place.distance_m,
                    extent_m=one.width_px * one.place.depth_m / focal,
                    cut_off=is_cut_off(one, frame.image_width, params),
                )
            )
    return MapFrame(frame.stamp, Pose(*frame.camera), tuple(observations), tuple(blockers))


def is_turning(before: Optional[MapFrame], frame: MapFrame, params: ViewParams) -> bool:
    """Кадр смазан поворотом; соседнего кадра нет — судить не по чему, считаем, что смазан."""
    gap = frame.stamp - before.stamp if before is not None else 0.0
    if before is None or not 0.0 < gap <= _MAX_FRAME_GAP_SEC:
        return True
    return before.camera.turn_to(frame.camera) / gap > params.max_turn_rate


def is_cut_off(one: Detection, image_width: float, params: ViewParams) -> bool:
    """Рамка упёрлась в бок кадра или занимает его почти весь: предмет виден не целиком."""
    margin = params.cut_edge_share * image_width
    left, right = one.center_px - one.width_px / 2.0, one.center_px + one.width_px / 2.0
    return left <= margin or right >= image_width - margin or one.width_px > params.cut_width_share * image_width


def _blocker(one: Detection, image_width: float, focal: float) -> Blocker:
    left = math.atan2(image_width / 2.0 - one.center_px + one.width_px / 2.0, focal)
    right = math.atan2(image_width / 2.0 - one.center_px - one.width_px / 2.0, focal)
    return Blocker((left + right) / 2.0, (left - right) / 2.0, one.place.distance_m if one.place is not None else 0.0)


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
