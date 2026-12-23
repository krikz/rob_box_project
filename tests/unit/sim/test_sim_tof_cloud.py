"""Облака дальномеров для Nav2 (#6972), rob_box_sim.tof_cloud без ROS: лучи Gazebo → зоны → препятствия и чистка."""

from __future__ import annotations

import math
import struct
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "src" / "rob_box_sim"))

from rob_box_sim.tof_cloud import RAYS, ZONES, floor_limits, split, zone_directions, zone_distances  # noqa: E402

from rob_box_sim import tof_cloud  # noqa: E402

INF, NAN = math.inf, math.nan
HEIGHT, PITCH, REACH = tof_cloud.DEFAULT_HEIGHT_M, math.radians(tof_cloud.DEFAULT_PITCH_DEG), tof_cloud.DEFAULT_RANGE_M
FLOOR = floor_limits(HEIGHT, PITCH)
NO_FLOOR = np.full(ZONES * ZONES, INF)


def _down(directions: np.ndarray, pitch: float) -> np.ndarray:
    """На сколько опускается каждый метр луча датчика, наклонённого вниз на ``pitch``."""
    return math.sin(pitch) * directions[:, 0] - math.cos(pitch) * directions[:, 2]


def _rays(tilt_deg: float = 0.0, box: tuple[float, float] | None = None) -> np.ndarray:
    """Расстояния лучей датчика до ровного пола и коробки поперёк хода; ``box`` - зазор до неё и её высота, м.

    ``tilt_deg`` - клевок корпуса: ось датчика уходит вниз, а сам он опускается."""
    tilt = math.radians(tilt_deg)
    height, pitch = HEIGHT - tof_cloud.TILT_LEVER_M * math.tan(tilt), PITCH + tilt
    angles = (np.arange(RAYS) - (RAYS - 1) / 2) * tof_cloud.ZONE_RAD / 2
    elevation, azimuth = (grid.ravel() for grid in np.meshgrid(angles, angles, indexing="ij"))
    x, z = np.cos(elevation) * np.cos(azimuth), np.sin(elevation)
    down, ahead = math.sin(pitch) * x - math.cos(pitch) * z, math.cos(pitch) * x + math.sin(pitch) * z
    with np.errstate(divide="ignore"):
        distances = np.where(down > 0, height / down, INF)
        if box is not None:
            gap, top = box
            face, lid = gap / ahead, np.where(down > 0, (height - top) / down, INF)
            face_height = height - down * face
            distances = np.where((face_height >= 0) & (face_height <= top), np.minimum(distances, face), distances)
            distances = np.where((lid > 0) & (ahead * lid >= gap), np.minimum(distances, lid), distances)
    return np.where(distances <= REACH, distances, INF)


def test_zones_go_from_the_bottom_row_up_and_from_the_right_to_the_left():
    directions = zone_directions()
    assert directions.shape == (64, 3)
    assert np.linalg.norm(directions, axis=1) == pytest.approx(np.ones(64))
    elevation = np.arcsin(directions[:, 2]).reshape(8, 8)
    azimuth = np.arctan2(directions[:, 1], directions[:, 0]).reshape(8, 8)
    # поле 45 град из восьми зон: центры через 5.625 град, крайние - на 19.69 град от оси
    assert np.degrees(elevation[:, 0]) == pytest.approx(np.arange(-3.5, 4) * 5.625)
    assert np.degrees(azimuth[0]) == pytest.approx(np.arange(-3.5, 4) * 5.625)


def test_zone_takes_the_nearest_of_its_own_rays():
    rays = np.full((17, 17), INF)
    rays[3, 1] = 0.9  # центр зоны: второй ряд снизу, крайняя справа
    rays[3, 2] = 0.7  # граница с соседней слева - луч обеих
    rays[7, 7] = 0.8  # центр зоны в середине
    rays[14:17, 0:3] = NAN  # вся зона без данных, у соседних - только край
    zones = zone_distances(rays.ravel()).reshape(8, 8)
    assert (zones[1, 0], zones[1, 1], zones[3, 3]) == (0.7, 0.7, 0.8)
    assert np.argwhere(np.isnan(zones)).tolist() == [[7, 0]]
    assert np.isinf(zones).sum() == 60


def test_target_goes_to_both_clouds_and_a_free_ray_only_to_the_clearing_one():
    distances = np.full(64, NAN)
    distances[[0, 1, 2]] = 0.5, INF, 1.31
    obstacles, ray_ends = split(distances, 1.3, NO_FLOOR)
    axes = zone_directions()
    assert obstacles == pytest.approx(axes[:1] * 0.5)
    # цели нет или она дальше предела - луч чистит до предела, а не до бесконечности
    assert ray_ends == pytest.approx(axes[:3] * np.array([[0.5], [1.3], [1.3]]))


def test_a_zone_without_data_neither_marks_nor_clears():
    """Цель ближе минимума датчика: стереть по такой зоне - потерять препятствие у самого корпуса."""
    obstacles, ray_ends = split(np.full(64, NAN), 1.3, NO_FLOOR)
    assert obstacles.shape == (0, 3) and ray_ends.shape == (0, 3)


@pytest.mark.parametrize("tilt_deg,lift", [(0.0, 0.057), (1.0, 0.072), (2.0, 0.084)])
def test_floor_floats_up_in_a_wide_zone(tilt_deg, lift):
    """Зона отдаёт ближний край пола, а точка ставится на её ось: отрезать такой пол порогом высоты нельзя."""
    points, _ = split(zone_distances(_rays(tilt_deg)), REACH, NO_FLOOR)
    # высоту карта считает по TF, а про клевок корпуса TF не знает
    assert (HEIGHT - _down(points, PITCH)).max() == pytest.approx(lift, abs=0.001)


@pytest.mark.parametrize("tilt_deg", [-1.0, 0.0, 1.0, 1.9])
def test_floor_is_no_obstacle_while_the_hull_nods_within_the_tolerance(tilt_deg):
    obstacles, ray_ends = split(zone_distances(_rays(tilt_deg)), REACH, FLOOR)
    assert obstacles.shape == (0, 3)
    # но пол виден, и карта чистится по лучам до него
    assert len(ray_ends) == 64 and np.linalg.norm(ray_ends, axis=1).min() < 0.6


@pytest.mark.parametrize("top,gap", [(0.07, 0.7), (0.10, 0.7), (0.14, 1.2), (0.30, 1.2)])
def test_low_box_is_an_obstacle_above_the_threshold_of_the_maps(top, gap):
    obstacles, _ = split(zone_distances(_rays(box=(gap, top))), REACH, FLOOR)
    heights = HEIGHT - _down(obstacles, PITCH)
    assert (heights >= 0.05).any()
    assert np.linalg.norm(obstacles, axis=1).min() == pytest.approx(gap, abs=0.06)


def test_zone_above_the_horizon_has_no_floor():
    """Верхние зоны пола не видят: любая цель в них - препятствие."""
    assert np.isinf(FLOOR.reshape(8, 8)[-1]).all()
    assert np.isfinite(FLOOR.reshape(8, 8)[0]).all()


def test_gazebo_infinities_are_told_apart_by_the_forward_axis():
    points = np.array(
        [
            [0.3, 0.4, 0.0],
            [INF, -INF, -INF],  # за пределом дальности, луч вправо и вниз
            [INF, NAN, INF],  # то же, луч ровно по оси: 0 * inf
            [-INF, INF, INF],  # ближе минимума
            [NAN, NAN, NAN],
        ]
    )
    distances = tof_cloud.ray_distances(points)
    assert distances[0] == pytest.approx(0.5)
    assert distances[1:3].tolist() == [INF, INF]
    assert np.isnan(distances[3:]).all()


def test_points_are_read_by_the_layout_of_the_message():
    """Точка gpu_lidar - 18 байт без выравнивания: x, y, z, intensity, ring (снято с /tof/raw в Gazebo 22.12.2026)."""
    rows = [(1.0, 2.0, 3.0), (-4.0, 5.5, 6.25)]
    data = b"".join(struct.pack("<ffffH", *row, 0.5, 7) for row in rows)
    offsets = {"x": 0, "y": 4, "z": 8, "intensity": 12, "ring": 16}
    fields = [SimpleNamespace(name=name, offset=offset) for name, offset in offsets.items()]
    cloud = SimpleNamespace(fields=fields, point_step=18, width=2, height=1, data=data)
    assert tof_cloud.read_points(cloud).tolist() == [list(row) for row in rows]
