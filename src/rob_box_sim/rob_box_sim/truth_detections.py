"""Детектор по правде мира (ADR-0169 §7.1, #4369): что камера робота нашла бы среди коробок сима.

Вместо OAK-D и YOLO — лучи по столбцам кадра до ближайшей коробки. Рамка предмета — его крайние видимые столбцы, точка —
на грани, обращённой к камере, как её даёт глубина (``observation_geometry.estimate_position``). Поверх — шум точки,
пропуски и ложные рамки. Место камеры на карте берётся у робота, а не из правды: ошибка локализации доходит до слоя.

Чего здесь нет: детектор не путает классы, не ставит на предмет две рамки и не дрожит её шириной. Коробки ниже камеры
не видны и никого не заслоняют, коробки выше неё заслоняют целиком.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Mapping, Sequence

import numpy as np
from rob_box_core.object_classes import STATIC_INANIMATE_CLASSES
from rob_box_perception.camera_frame import CameraFrame, Detection, Place

from rob_box_sim.geometry2d import Box, Pose2D, wrap_angle
from rob_box_sim.robot_camera import CAMERA, CAMERA_HFOV, CAMERA_Z

IMAGE_WIDTH = 1280
#: Луч на столько столбцов кадра: на 4 м это 3 см.
COLUMN_PX = 8
FOCAL_PX = IMAGE_WIDTH / 2.0 / math.tan(CAMERA_HFOV / 2.0)
#: Глубина предмета — по середине рамки, как у ``observation_geometry.DEFAULT_CORE_FRACTION``.
_CORE_SHARE = 0.5


@dataclass(frozen=True)
class DetectorParams:
    """Чем детектор хуже правды."""

    #: Шум точки по каждой оси, м (замер ADR-0138).
    noise_m: float = 0.1
    #: Доля пропущенных предметов и ложных рамок на кадр.
    miss_share: float = 0.2
    false_per_frame: float = 0.02
    #: Какую долю предмета надо видеть, чтобы его узнать, и до какой дальности, м.
    min_visible_share: float = 0.3
    range_m: float = 8.0


@dataclass(frozen=True)
class Sight:
    """Предмет, который видно: рамка и глубина обращённой к камере грани."""

    name: str
    class_name: str
    center_px: float
    width_px: float
    depth_m: float
    #: Видимая доля ширины предмета: меньше 1 — заслонён или уходит за край кадра.
    share: float

    @property
    def left_m(self) -> float:
        """Насколько точка левее оси камеры, м."""
        return self.depth_m * (IMAGE_WIDTH / 2.0 - self.center_px) / FOCAL_PX

    @property
    def distance_m(self) -> float:
        return math.hypot(self.depth_m, self.left_m)


@dataclass(frozen=True)
class View:
    """Кадр без ошибок детектора: предметы и глубина по столбцам, м (``inf`` — пусто)."""

    sights: tuple[Sight, ...]
    depth_m: np.ndarray


class TruthCamera:
    """Камера робота в мире из коробок. ``classes`` — класс детектора по имени коробки; без класса её не узнать."""

    def __init__(
        self,
        boxes: Sequence[Box],
        classes: Mapping[str, str],
        params: DetectorParams = DetectorParams(),
        seed: int = 0,
    ) -> None:
        self._boxes = [box for box in boxes if box.height > CAMERA_Z]
        self._classes = classes
        self._known = np.array([box.name in classes for box in self._boxes], dtype=bool)
        self._params = params
        self._rng = np.random.default_rng(seed)
        self._columns_px = np.arange(COLUMN_PX / 2.0, IMAGE_WIDTH, COLUMN_PX)
        self._bearings = _bearing(self._columns_px)
        places = [(box.cx, box.cy, box.yaw, box.sx / 2.0, box.sy / 2.0) for box in self._boxes]
        self._places = np.array(places, dtype=float).reshape(-1, 5)

    def look(self, robot: Pose2D) -> View:
        """Что видно из истинной позы робота."""
        eye = robot.compose(CAMERA)
        near = self._near(eye)
        ranges = self._ranges(eye, self._places[near])
        nearest = np.min(ranges, axis=0, initial=math.inf)
        depth = nearest * np.cos(self._bearings)
        seen = np.isfinite(ranges) & (ranges <= nearest)
        sights = (
            self._sight(self._boxes[near[row]], np.flatnonzero(seen[row]), depth, eye)
            for row in np.flatnonzero(seen.any(axis=1) & self._known[near])
        )
        return View(tuple(sights), depth)

    def frame(self, stamp: float, view: View, robot: Pose2D | None, status: str) -> CameraFrame:
        """Что о кадре рассказал бы детектор. ``robot`` — где робот себя считает; ``None`` — не знает, причина в ``status``."""
        camera = robot.compose(CAMERA) if robot is not None else None
        found = [sight for sight in view.sights if self._is_found(sight)]
        if self._rng.random() < self._params.false_per_frame:
            found.append(self._false_sight(view))
        return CameraFrame(
            stamp=stamp,
            image_width=IMAGE_WIDTH,
            camera=None if camera is None else (camera.x, camera.y, camera.yaw),
            camera_status=status,
            detections=tuple(self._detection(sight, camera) for sight in found),
        )

    def _near(self, eye: Pose2D) -> np.ndarray:
        """Номера коробок не позади камеры и не дальше, чем видит детектор: остальные не нужны даже заслонять."""
        x, y, _, half_x, half_y = self._places.T
        reach = np.hypot(half_x, half_y)
        ahead = (x - eye.x) * math.cos(eye.yaw) + (y - eye.y) * math.sin(eye.yaw)
        return np.flatnonzero((ahead > -reach) & (np.hypot(x - eye.x, y - eye.y) < self._params.range_m + reach))

    def _ranges(self, eye: Pose2D, places: np.ndarray) -> np.ndarray:
        """Дальность до каждой коробки по каждому лучу, м; мимо — ``inf``."""
        x, y, yaw, half_x, half_y = places.T[:, :, None]
        cos, sin = np.cos(yaw), np.sin(yaw)
        ray_x, ray_y = np.cos(eye.yaw + self._bearings), np.sin(eye.yaw + self._bearings)
        from_x, from_y = (eye.x - x) * cos + (eye.y - y) * sin, (eye.y - y) * cos - (eye.x - x) * sin
        along_x, along_y = ray_x * cos + ray_y * sin, ray_y * cos - ray_x * sin
        with np.errstate(divide="ignore", invalid="ignore"):
            sides_x = (-half_x - from_x) / along_x, (half_x - from_x) / along_x
            sides_y = (-half_y - from_y) / along_y, (half_y - from_y) / along_y
        enter = np.fmax(np.fmin(*sides_x), np.fmin(*sides_y))
        leave = np.fmin(np.fmax(*sides_x), np.fmax(*sides_y))
        return np.where((enter <= leave) & (enter > 0.0), enter, math.inf)

    def _sight(self, box: Box, columns: np.ndarray, depth: np.ndarray, eye: Pose2D) -> Sight:
        left_px = self._columns_px[columns[0]] - COLUMN_PX / 2.0
        right_px = self._columns_px[columns[-1]] + COLUMN_PX / 2.0
        center_px, width_px = float(left_px + right_px) / 2.0, float(right_px - left_px)
        core = np.abs(self._columns_px - center_px) <= max(width_px * _CORE_SHARE, COLUMN_PX) / 2.0
        edges = self._columns_px[columns]
        seen_rad = float(np.sum(_bearing(edges - COLUMN_PX / 2.0) - _bearing(edges + COLUMN_PX / 2.0)))
        return Sight(
            name=box.name,
            class_name=self._classes[box.name],
            center_px=center_px,
            width_px=width_px,
            depth_m=float(np.median(depth[core])),
            share=min(1.0, seen_rad / _whole_width_rad(box, eye)),
        )

    def _is_found(self, sight: Sight) -> bool:
        seen = sight.share >= self._params.min_visible_share and sight.distance_m <= self._params.range_m
        return seen and self._rng.random() >= self._params.miss_share

    def _false_sight(self, view: View) -> Sight:
        """Рамка на пустом месте: случайный класс на том, что стоит за случайным столбцом."""
        column = int(self._rng.integers(self._columns_px.size))
        depth = float(view.depth_m[column])
        return Sight(
            name="",
            class_name=str(self._rng.choice(STATIC_INANIMATE_CLASSES)),
            center_px=float(self._columns_px[column]),
            width_px=float(self._rng.uniform(60.0, 300.0)),
            depth_m=depth if math.isfinite(depth) else self._params.range_m,
            share=1.0,
        )

    def _detection(self, sight: Sight, camera: Pose2D | None) -> Detection:
        place = None
        if camera is not None:
            noise_ahead, noise_left = self._rng.normal(0.0, self._params.noise_m, 2)
            ahead, left = sight.depth_m + float(noise_ahead), sight.left_m + float(noise_left)
            point = camera.compose(Pose2D(ahead, left))
            place = Place(point.x, point.y, distance_m=math.hypot(ahead, left), depth_m=ahead)
        return Detection(sight.class_name, sight.center_px, sight.width_px, place)


def _bearing(column_px: np.ndarray) -> np.ndarray:
    """Пеленг столбца от оси камеры, рад; плюс — влево."""
    return np.arctan2(IMAGE_WIDTH / 2.0 - column_px, FOCAL_PX)


def _whole_width_rad(box: Box, eye: Pose2D) -> float:
    """Угол, под которым коробка видна из точки, если её ничто не заслоняет."""
    middle = math.atan2(box.cy - eye.y, box.cx - eye.x)
    corners = [wrap_angle(math.atan2(y - eye.y, x - eye.x) - middle) for x, y in box.corners()]
    return max(corners) - min(corners)
