"""Стенд слоя карты без Gazebo (#4369): слой настоящий, детектор по правде этажа, робот едет ровно по маршруту."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Iterable, Mapping, Sequence

import numpy as np
from rob_box_nav_common import localization_guard_status
from rob_box_nav_common.rtabmap_stats import MapUpdate
from rob_box_perception import camera_frame
from rob_box_perception.active_map import MapId
from rob_box_perception.map_layer.runner import MapLayerRunner
from rob_box_perception.map_layer.visibility import GridView
from rob_box_sim.building_survey import SPAWN, Drive, Leg, route_poses
from rob_box_sim.geometry2d import Box, Pose2D, wrap_angle
from rob_box_sim.map_layer_lap import Lap
from rob_box_sim.truth_detections import TruthCamera

from rob_box_sim import building_floor as bf

#: Детектор на роботе отдаёт 2 кадра в секунду.
FRAME_S = 0.5
TURN_RAD_S = 0.4
CELL_M = 0.05
#: Ошибка позы гуляет вокруг нуля: разброс по осям, м и рад, и за сколько секунд забывается.
POSE_SIGMA = np.array([0.04, 0.04, math.radians(1.0)])
POSE_MEMORY_S = 20.0


def grid_of(boxes: Sequence[Box]) -> GridView:
    """Карта этажа, как её снимает лидар: в стенах и мебели заняты края, что внутри — неизвестно."""
    x0, y0, x1, y1 = bf.VESTIBULE_X0, -bf.Y_OUT, bf.X_EAST, bf.Y_OUT
    columns, rows = round((x1 - x0) / CELL_M), round((y1 - y0) / CELL_M)
    x, y = np.meshgrid(x0 + (np.arange(columns) + 0.5) * CELL_M, y0 + (np.arange(rows) + 0.5) * CELL_M)
    cells = np.zeros((rows, columns), dtype=int)
    for box in boxes:
        along, across = np.abs(x - box.cx) - box.sx / 2, np.abs(y - box.cy) - box.sy / 2
        cells[(along <= 0) & (across <= 0)] = 100
        cells[(along <= -CELL_M) & (across <= -CELL_M)] = -1
    return GridView(CELL_M, x0, y0, columns, rows, cells.ravel().tolist())


class OfflineStand:
    """Робот, rtabmap и слой карты: живут между проездами, как в Gazebo. ``start`` — где робот стоит при запуске."""

    def __init__(self, root: Path, start: Pose2D = SPAWN, seed: int = 0) -> None:
        self._root = root
        self._spawn = start
        self._rng = np.random.default_rng(seed)
        self._grid = grid_of(bf.floor_boxes())
        self._now = 1000.0
        self._told: str | None = None
        self._lap: Lap | None = None
        self._start()

    def restart(self) -> None:
        """Перезапустить rtabmap и слой; робот снова на старте."""
        self._layer.stop()
        self._now += 100.0
        self._start()

    def lap(
        self,
        scenario: str,
        legs: Sequence[Leg],
        *,
        without: Sequence[str] = (),
        moved: Mapping[str, Sequence[float]] | None = None,
        kidnap: Pose2D | None = None,
        still_linked: bool = False,
    ) -> Lap:
        """Проезд по маршруту. ``kidnap`` — потом робота перенесли сюда, и он едет ещё раз; ``still_linked`` — а rtabmap
        этого не заметил."""
        self._lap = Lap(scenario, list(without), dict(moved or {}))
        if self._told is not None:
            self._lap.heard(self._told)
        scene = self._lap.scene()
        self._camera = TruthCamera(scene.boxes, scene.classes, seed=int(self._rng.integers(1 << 31)))
        self._drive(legs)
        if kidnap is not None:
            self._truth, self._linked = kidnap, still_linked
            self._drive([Leg("out", kidnap.x, 0.0), *legs])
        return self._lap

    def _start(self) -> None:
        self._truth = self._odometry = self._spawn
        self._pose_error = np.zeros(3)
        self._path_m = 0.0
        self._linked = True
        self._linked_at: Pose2D | None = None
        self._layer = MapLayerRunner(
            self._root, lambda: MapId("/maps/building.db", 1.0), self._hear, lambda level, line: None
        )
        self._layer.on_mode("localization", self._now)
        self._layer.on_guard(localization_guard_status.payload(False, "", self._now, self._now), self._now)
        self._layer.on_grid(self._grid)

    def _hear(self, text: str) -> None:
        self._told = text
        self._lap.heard(text)

    def _poses(self, legs: Sequence[Leg]) -> Iterable[Pose2D]:
        """Где робот на каждом кадре: со скоростью «оператора», через двери — медленнее."""
        for leg in legs:
            speed = Drive.v_slow if leg.slow else Drive.v_max
            for _, pose in route_poses([leg], self._truth, speed * FRAME_S, TURN_RAD_S * FRAME_S):
                yield pose

    def _drive(self, legs: Sequence[Leg]) -> None:
        for number, truth in enumerate(self._poses(legs)):
            # Колёса считают путь и после переноса: сам перенос они не заметили.
            self._odometry = self._odometry.compose(self._truth.inverse().compose(truth))
            self._path_m += self._truth.distance_to(truth)
            self._truth = truth
            self._now += FRAME_S
            estimate = self._estimate()
            view = self._camera.look(truth)
            self._lap.saw(self._now, truth, estimate, view)
            self._layer.on_frame(camera_frame.payload(self._camera.frame(self._now, view, estimate, "ok")), self._now)
            if number % round(1.0 / FRAME_S) == 0:
                self._layer.on_update(self._map_update(estimate), self._now)
                self._layer.tick(self._now)

    def _estimate(self) -> Pose2D:
        keep = math.exp(-FRAME_S / POSE_MEMORY_S)
        shake = self._rng.normal(0.0, POSE_SIGMA) * math.sqrt(1.0 - keep * keep)
        self._pose_error = self._pose_error * keep + shake
        dx, dy, turn = self._pose_error
        return Pose2D(self._odometry.x + dx, self._odometry.y + dy, wrap_angle(self._odometry.yaw + turn))

    def _map_update(self, estimate: Pose2D) -> MapUpdate:
        """Раз в секунду rtabmap сверяет скан с картой, если робот сдвинулся."""
        last = self._linked_at
        moved = (
            last is None or last.distance_to(self._truth) >= 0.1 or abs(wrap_angle(last.yaw - self._truth.yaw)) >= 0.1
        )
        correction = None
        if self._linked and moved:
            self._linked_at = self._truth
            correction = _planar(estimate.compose(self._odometry.inverse()))
        return MapUpdate(base=_planar(estimate), correction=correction, path_m=self._path_m)


def _planar(pose: Pose2D) -> tuple:
    return pose.x, pose.y, math.degrees(pose.yaw)
