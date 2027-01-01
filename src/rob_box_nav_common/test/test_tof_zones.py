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
PITCH = math.radians(tz.DEFAULT_PITCH_DEG)
#: Высота датчика в расчётах ниже, м: одна на всех, чтобы числа не зависели от мест на корпусе.
HEIGHT = 0.15
FLOOR = tz.floor_limits(HEIGHT, PITCH)


@pytest.mark.parametrize("setting,count", [("", 0), ("0", 0), (" 2 ", 2), ("4", 4), ("8", 8)])
def test_the_setting_says_how_many_of_the_first_places_are_taken(setting, count):
    assert tz.sensors_of(setting) == tz.SENSORS[:count]


@pytest.mark.parametrize("setting", ["1", "3", "16", "on", "-2", "none"])
def test_an_unknown_setting_is_an_error_and_not_a_silent_off(setting):
    with pytest.raises(ValueError, match=f"TOF_SENSORS={setting}"):
        tz.sensors_of(setting)


def test_two_sensors_look_ahead_and_four_look_ahead_and_back():
    assert tz.SENSORS[:4] == ("front_left", "front_right", "rear_left", "rear_right")
    ahead = [math.cos(tz.PLACES[name].yaw) for name in tz.SENSORS[:4]]
    assert ahead[0] > 0.9 and ahead[1] > 0.9 and ahead[2] < -0.9 and ahead[3] < -0.9


@pytest.mark.parametrize("left", ["front_left", "rear_left", "left_front", "left_rear"])
def test_the_right_half_of_the_hull_mirrors_the_left_and_every_sensor_looks_outwards(left):
    """Развёрнутый внутрь датчик оставил бы слепым угол корпуса, а посередине два мерили бы одно и то же."""
    place, twin = tz.PLACES[left], tz.PLACES[left.replace("left", "right")]
    assert twin == place._replace(y=-place.y, yaw=-place.yaw)
    assert place.y > 0 and math.sin(place.yaw) > 0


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


# -- поток кадров: одиночные вспышки и наклон корпуса ----------------------------------------------------


def frame(*targets):
    """Кадр, где цель есть только в зонах ``(строка снизу, столбец справа, расстояние)``."""
    distances = np.full((tz.ZONES, tz.ZONES), INF)
    for row, column, distance in targets:
        distances[row, column] = distance
    return distances.ravel()


@pytest.fixture
def flow():
    """Сколько препятствий в очередном кадре датчика: память у датчиков своя."""
    keeper = tz.FloorFilter(HEIGHT, PITCH)
    return lambda distances, sensor="front_left": len(keeper.split(sensor, 0.0, distances)[0])


def test_a_lone_zone_is_an_obstacle_only_when_the_next_frame_has_it_too(flow):
    """Шум поднимает кромку порога выше 5 см в одной зоне и на один кадр - перед ним робот не встаёт."""
    assert [flow(frame((6, 3, 0.8))) for _ in range(3)] == [0, 1, 1]
    assert flow(frame()) == 0
    assert flow(frame((6, 3, 0.8))) == 0


def test_a_lone_zone_may_move_to_the_neighbour_between_the_frames(flow):
    """Робот едет, и предмет к следующему кадру уходит в соседнюю зону; через зону - это уже другая вспышка."""
    assert (flow(frame((6, 3, 0.8))), flow(frame((5, 4, 0.7)))) == (0, 1)
    assert flow(frame((5, 6, 0.7))) == 0


@pytest.mark.parametrize("neighbour", [(6, 4), (5, 3), (5, 2)])
def test_two_zones_side_by_side_are_an_obstacle_at_once(flow, neighbour):
    assert flow(frame((6, 3, 0.8), (*neighbour, 0.8))) == 2


def test_two_zones_apart_do_not_vouch_for_each_other(flow):
    assert flow(frame((6, 1, 0.8), (6, 3, 0.8))) == 0


def test_sensors_do_not_vouch_for_each_other(flow):
    assert flow(frame((6, 3, 0.8)), "front_left") == 0
    assert flow(frame((6, 3, 0.8)), "front_right") == 0


def test_a_point_below_the_threshold_of_the_maps_neither_counts_nor_vouches(flow):
    """Нижняя строка: 5 см над полом - это 0.215 м по оси зоны."""
    assert flow(frame((0, 3, 0.22), (0, 4, 0.21))) == 0
    assert flow(frame((0, 3, 0.21), (0, 4, 0.21))) == 2


def test_a_lone_zone_still_clears_the_map_up_to_its_target():
    keeper = tz.FloorFilter(HEIGHT, PITCH)
    obstacles, ray_ends = keeper.split("front_left", 0.0, frame((6, 3, 0.8)))
    assert len(obstacles) == 0 and len(ray_ends) == 64
    assert np.linalg.norm(ray_ends, axis=1).min() == pytest.approx(0.8)


def test_the_floor_of_every_sensor_is_counted_from_its_own_height():
    """Задние стоят на 2 см ниже передних. По чужой высоте пол у них был бы препятствием, а низкий ящик - полом."""
    keeper = tz.FloorFilter()
    for name in ("front_left", "rear_left"):
        height = tz.PLACES[name].height
        limit = tz.floor_limits(height, PITCH).reshape(8, 8)[0, 3]
        assert keeper._floor(name, 0.0).reshape(8, 8)[0, 3] == pytest.approx(limit)
        lowest = (height - tz.LOWEST_OBSTACLE_M) / math.sin(PITCH - tz.zone_directions()[3, 2])
        pair = [frame((0, 3, lowest * part), (0, 4, lowest * part)) for part in (0.97, 1.03)]
        assert [len(keeper.split(name, 0.0, one)[0]) for one in pair] == [2, 0]
    assert tz.PLACES["rear_left"].height < tz.PLACES["front_left"].height


def test_one_height_for_all_the_sensors_can_be_given():
    """Так симу задают высоту для опытов: SIM_TOF_HEIGHT."""
    keeper = tz.FloorFilter(0.2)
    for name in ("front_left", "rear_left"):
        assert keeper._floor(name, 0.0) == pytest.approx(tz.floor_limits(0.2, PITCH))


class Leaning:
    """Корпус, наклонённый вниз на ``degrees`` в сторону ``towards_yaw``; помнит, что у него спросили."""

    def __init__(self, degrees, towards_yaw=0.0):
        self.degrees, self.towards_yaw, self.asked = degrees, towards_yaw, None

    def towards(self, azimuths, since):
        self.asked = since
        return None if self.degrees is None else math.radians(self.degrees) * np.cos(azimuths - self.towards_yaw)


def floor_frame(lean_deg):
    """Кадр чистого пола, когда корпус клюнул на ``lean_deg``: у каждой зоны - ближний край пола."""
    lean = math.radians(lean_deg)
    height = HEIGHT - tz.TILT_LEVER_M * math.tan(lean)
    distances = np.full(64, INF)
    for up in (-tz.ZONE_RAD / 2, 0.0, tz.ZONE_RAD / 2):
        for aside in (-tz.ZONE_RAD / 2, 0.0, tz.ZONE_RAD / 2):
            ray = tz.zone_directions(up, aside)
            down = math.sin(PITCH + lean) * ray[:, 0] - math.cos(PITCH + lean) * ray[:, 2]
            distances = np.minimum(distances, np.where(down > 0, height / np.where(down > 0, down, 1.0), INF))
    return np.where(distances > tz.DEFAULT_RANGE_M, INF, distances)


def obstacles_on_the_floor(tilt, sensor="front_left", lean_deg=4.0):
    keeper = tz.FloorFilter(HEIGHT, PITCH, tz.DEFAULT_RANGE_M, tilt)
    return len(keeper.split(sensor, 100.0, floor_frame(lean_deg))[0])


@pytest.mark.parametrize("lean_deg", [2.9, 4.0, 5.3])
def test_floor_on_a_door_sill_is_no_obstacle_when_the_lean_of_the_hull_is_known(lean_deg):
    """Порог 15, 20 и 27 мм под задними колёсами клонит корпус вперёд на столько градусов."""
    assert obstacles_on_the_floor(None, lean_deg=lean_deg) > 0
    assert obstacles_on_the_floor(Leaning(lean_deg), lean_deg=lean_deg) == 0


def test_the_lean_counts_only_for_the_sensors_that_have_sunk():
    """Корпус клюнул назад: пол ближе у задних датчиков, а передним допуск не расширяется."""
    backwards = Leaning(4.0, math.pi)
    assert obstacles_on_the_floor(backwards, "rear_left") == 0
    assert obstacles_on_the_floor(backwards, "front_left") > 0


def test_a_low_box_ahead_is_still_seen_from_the_sill():
    keeper = tz.FloorFilter(HEIGHT, PITCH, tz.DEFAULT_RANGE_M, Leaning(4.0))
    box = floor_frame(4.0).reshape(8, 8)
    box[4:6, 2:6] = 0.355  # 10 см высотой в 0.35 м: две строки зон попадают в переднюю стенку
    assert len(keeper.split("front_left", 100.0, box.ravel())[0]) == 8


@pytest.mark.parametrize("degrees, limit_deg", [(0.9, 2.0), (3.0, 5.0), (8.0, 10.0), (20.0, 10.0)])
def test_a_small_lean_does_not_move_the_floor_and_a_large_one_moves_it_no_further(degrees, limit_deg):
    """Меньше градуса - уклон пола и смещение датчика; больше восьми - робота несут в руках."""
    keeper = tz.FloorFilter(HEIGHT, PITCH, tz.DEFAULT_RANGE_M, Leaning(degrees, tz.PLACES["front_left"].yaw))
    ahead = keeper._floor("front_left", 100.0).reshape(8, 8)[0, 3]
    expected = tz.floor_limits(HEIGHT, PITCH, math.radians(limit_deg)).reshape(8, 8)[0, 3]
    assert ahead == pytest.approx(expected, rel=0.002)


def test_the_lean_is_asked_for_the_time_the_frame_was_gathered_in():
    leaning = Leaning(None)
    keeper = tz.FloorFilter(HEIGHT, PITCH, tz.DEFAULT_RANGE_M, leaning)
    keeper.split("front_left", 100.0, frame())
    assert leaning.asked == pytest.approx(100.0 - tz.FRAME_SPAN_S)
    assert not keeper.tilt_known
    leaning.degrees = 0.0
    keeper.split("front_left", 100.2, frame())
    assert keeper.tilt_known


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
