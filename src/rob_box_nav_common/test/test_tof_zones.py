"""Зоны дальномеров у пола → препятствия и концы лучей (#6972). ROS не нужен: сообщение подменено.

Пол по лучам целой зоны, как его видит Gazebo, — tests/unit/sim/test_sim_tof_cloud.py.
"""

import math
import struct
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from rob_box_nav_common import tof_zones as tz

INF, NAN = math.inf, math.nan
NO_FLOOR = np.full(tz.ZONES * tz.ZONES, INF)
FLOOR = tz.floor_limits(tz.DEFAULT_HEIGHT_M, math.radians(tz.DEFAULT_PITCH_DEG))


@pytest.mark.parametrize("setting,count", [("", 0), ("0", 0), (" 2 ", 2), ("4", 4), ("8", 8)])
def test_the_setting_says_how_many_of_the_first_places_are_taken(setting, count):
    assert tz.sensors_of(setting) == tz.SENSORS[:count]


@pytest.mark.parametrize("setting", ["1", "3", "16", "on", "-2", "none"])
def test_an_unknown_setting_is_an_error_and_not_a_silent_off(setting):
    with pytest.raises(ValueError, match=f"TOF_SENSORS={setting}"):
        tz.sensors_of(setting)


def test_two_sensors_look_ahead_and_four_look_ahead_and_back():
    assert tz.SENSORS[:4] == ("front_left", "front_right", "rear_left", "rear_right")


def test_zones_go_from_the_bottom_row_up_and_from_the_right_to_the_left():
    directions = tz.zone_directions()
    assert directions.shape == (64, 3)
    assert np.linalg.norm(directions, axis=1) == pytest.approx(np.ones(64))
    elevation = np.arcsin(directions[:, 2]).reshape(8, 8)
    azimuth = np.arctan2(directions[:, 1], directions[:, 0]).reshape(8, 8)
    # поле 45 град из восьми зон: центры через 5.625 град, крайние - на 19.69 град от оси
    assert np.degrees(elevation[:, 0]) == pytest.approx(np.arange(-3.5, 4) * 5.625)
    assert np.degrees(azimuth[0]) == pytest.approx(np.arange(-3.5, 4) * 5.625)


def test_target_goes_to_both_clouds_and_a_free_ray_only_to_the_clearing_one():
    distances = np.full(64, NAN)
    distances[[0, 1, 2]] = 0.5, INF, 1.31
    obstacles, ray_ends = tz.split(distances, 1.3, NO_FLOOR)
    axes = tz.zone_directions()
    assert obstacles == pytest.approx(axes[:1] * 0.5)
    # цели нет или она дальше предела - луч чистит до предела, а не до бесконечности
    assert ray_ends == pytest.approx(axes[:3] * np.array([[0.5], [1.3], [1.3]]))


def test_a_zone_without_data_neither_marks_nor_clears():
    """Цель ближе минимума датчика: стереть по такой зоне - потерять препятствие у самого корпуса."""
    obstacles, ray_ends = tz.split(np.full(64, NAN), 1.3, NO_FLOOR)
    assert obstacles.shape == (0, 3) and ray_ends.shape == (0, 3)


def test_a_target_beyond_the_floor_of_its_zone_only_clears():
    distances = np.full(64, NAN)
    limit = FLOOR.reshape(8, 8)[0, 4]  # нижняя строка, у середины
    distances.reshape(8, 8)[0, 4] = limit + 0.001
    obstacles, ray_ends = tz.split(distances, 1.3, FLOOR)
    assert len(obstacles) == 0 and len(ray_ends) == 1
    distances.reshape(8, 8)[0, 4] = limit - 0.001
    obstacles, ray_ends = tz.split(distances, 1.3, FLOOR)
    assert len(obstacles) == len(ray_ends) == 1


def test_zone_above_the_horizon_has_no_floor():
    """Верхние зоны пола не видят: любая цель в них - препятствие."""
    assert np.isinf(FLOOR.reshape(8, 8)[-1]).all()
    assert np.isfinite(FLOOR.reshape(8, 8)[0]).all()


def test_points_are_read_by_the_layout_of_the_message():
    """Точка gpu_lidar - 18 байт без выравнивания: x, y, z, intensity, ring (снято с /tof/raw в Gazebo 22.12.2026)."""
    rows = [(1.0, 2.0, 3.0), (-4.0, 5.5, 6.25)]
    data = b"".join(struct.pack("<ffffH", *row, 0.5, 7) for row in rows)
    offsets = {"x": 0, "y": 4, "z": 8, "intensity": 12, "ring": 16}
    fields = [SimpleNamespace(name=name, offset=offset) for name, offset in offsets.items()]
    cloud = SimpleNamespace(fields=fields, point_step=18, width=2, height=1, data=data)
    assert tz.read_points(cloud).tolist() == [list(row) for row in rows]


@pytest.fixture
def messages(monkeypatch):
    """Подменить ``sensor_msgs.msg``: сообщение - просто набор полей."""
    point_field = type("PointField", (SimpleNamespace,), {"FLOAT32": 7})
    module = SimpleNamespace(PointCloud2=SimpleNamespace, PointField=point_field)
    monkeypatch.setitem(sys.modules, "sensor_msgs", SimpleNamespace(msg=module))
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", module)
    return module


def test_cloud_message_is_read_back_as_the_same_points(messages):
    points = np.array([[0.5, -0.25, 0.125], [1.0, 2.0, -3.0]])
    header = object()
    cloud = tz.cloud_message(header, points)
    assert cloud.header is header
    assert (cloud.width, cloud.height, cloud.point_step, cloud.row_step, len(cloud.data)) == (2, 1, 12, 24, 24)
    fields = [(field.name, field.datatype, field.count) for field in cloud.fields]
    assert fields == [("x", 7, 1), ("y", 7, 1), ("z", 7, 1)]
    assert tz.read_points(cloud).tolist() == points.tolist()


def test_no_obstacles_is_a_message_too(messages):
    cloud = tz.cloud_message(None, np.empty((0, 3)))
    assert (cloud.width, cloud.height, len(cloud.data)) == (0, 1, 0)
    assert tz.read_points(cloud).shape == (0, 3)
