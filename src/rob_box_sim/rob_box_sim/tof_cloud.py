"""Дальномеры у пола → два облака для Nav2: «здесь препятствие» и «досюда свободно» (#6972).

Датчик 8×8 зон видит то, что ниже плоскости лидара (0.56 м). Точка есть только там, где луч во что-то упёрся, а
стереть с карты ушедшее препятствие может лишь луч, который прошёл насквозь. Одного облака целей поэтому мало, узел
отдаёт два, оба в кадре датчика (``header.frame_id`` = ``tof_<имя>``), все датчики — одной темой:

* ``/tof/points`` — препятствия: по точке на зону, где цель есть и это не пол;
* ``/tof/clear`` — концы лучей: до цели (и до пола тоже), а где цели нет — до предела дальности.

Зона без данных (цель ближе минимума датчика) не идёт ни туда, ни туда: стирать по ней нельзя. Пустое облако целей
публикуется — это «препятствий нет», а не молчание датчика.

Зона — конус 5.6°, а не луч, и расстояние у неё одно. Gazebo считает на зону девять лучей: центр, края и углы (края у
соседних зон общие). Зона берёт ближайший: пол под острым углом датчик видит по ближнему краю, там сигнал сильнее.
Точка ставится на ось зоны, поэтому пол «всплывает» — до 6 см у ровно стоящего робота, до 8 см при клевке на 2°.
Порогом высоты такое не отрезать, не потеряв низкие предметы. Пол вычитается по зонам (``floor_limits``): цель не
ближе, чем зона достала бы до пола при клевке ``FLOOR_TILT_RAD``, — пол.

Расчёт — чистые функции от расстояний зон: у датчика на роботе (``rob_box_perception.sensor_hub``, сообщение ``Tof``)
на входе будут те же расстояния. Порядок зон — как у gpu_lidar Gazebo: строки снизу вверх, в строке — справа налево.
Оси кадра датчика: X — ось датчика, Y — влево, Z — вверх. Тест — tests/unit/sim/test_sim_tof_cloud.py.

  python3 -m rob_box_sim.tof_cloud --range 1.3 --height 0.15 --pitch-deg 8
"""

from __future__ import annotations

import argparse
import array
import math
import sys

import numpy as np

RAW_TOPIC = "/tof/raw"
POINTS_TOPIC = "/tof/points"
CLEAR_TOPIC = "/tof/clear"
#: Зон на сторону и угол одной зоны, рад: поле 45° из восьми.
ZONES = 8
ZONE_RAD = math.radians(45.0 / ZONES)
#: Лучей Gazebo по каждой оси (tof_rays в rob_box.xacro): центры зон и границы между ними.
RAYS = 2 * ZONES + 1
#: Клевок корпуса, при котором пол ещё считается полом, рад, и плечо датчика от оси клевка, м: датчик при нём
#: опускается. Допуск больше — теряются низкие предметы, меньше — порог или торможение рисуют стену перед роботом.
FLOOR_TILT_RAD = math.radians(2.0)
TILT_LEVER_M = 0.46
#: Умолчания SIM_TOF_RANGE, SIM_TOF_HEIGHT (м), SIM_TOF_PITCH_DEG (град) и шум расстояния зоны, м.
DEFAULT_RANGE_M = 1.3
DEFAULT_HEIGHT_M = 0.15
DEFAULT_PITCH_DEG = 8.0
NOISE_M = 0.02


def zone_directions(elevation_shift: float = 0.0, azimuth_shift: float = 0.0) -> np.ndarray:
    """Единичные направления центров зон в кадре датчика, ``(64, 3)``; сдвиг, рад, — к краю зоны."""
    centres = (np.arange(ZONES) - (ZONES - 1) / 2) * ZONE_RAD
    elevation, azimuth = np.meshgrid(centres + elevation_shift, centres + azimuth_shift, indexing="ij")
    axes = (np.cos(elevation) * np.cos(azimuth), np.cos(elevation) * np.sin(azimuth), np.sin(elevation))
    return np.stack(axes, axis=-1).reshape(-1, 3)


def ray_distances(points: np.ndarray) -> np.ndarray:
    """Расстояние каждого луча по точкам gpu_lidar: ``inf`` — цели нет, ``nan`` — данных нет.

    За пределом дальности Gazebo отдаёт +inf, ближе минимума — −inf; вперёд смотрит X, поэтому знак виден по нему
    (Y и Z у бесконечной точки — ±inf или nan)."""
    distance = np.linalg.norm(points, axis=1)
    known = np.isfinite(points).all(axis=1)
    return np.where(known, distance, np.where(points[:, 0] == np.inf, np.inf, np.nan))


def zone_distances(rays: np.ndarray) -> np.ndarray:
    """Расстояние зон ``(64,)`` по лучам Gazebo: ближайший луч зоны; ``nan`` — данных нет ни у одного."""
    zones = np.lib.stride_tricks.sliding_window_view(rays.reshape(RAYS, RAYS), (3, 3))[::2, ::2]
    nearest = np.where(np.isnan(zones), np.inf, zones).min(axis=(2, 3))
    return np.where(np.isnan(zones).all(axis=(2, 3)), np.nan, nearest).reshape(-1)


def floor_limits(height: float, pitch: float, tilt: float = FLOOR_TILT_RAD) -> np.ndarray:
    """С какого расстояния, м, цель зоны может быть полом; ``inf`` — зона пола не видит.

    ``height`` — датчик над полом, м; ``pitch`` — его наклон вниз, рад; ``tilt`` — клевок корпуса, рад."""
    half = ZONE_RAD / 2
    down = []
    for elevation in (-half, 0.0, half):
        for azimuth in (-half, 0.0, half):
            ray = zone_directions(elevation, azimuth)
            down.append(np.arcsin(math.sin(pitch) * ray[:, 0] - math.cos(pitch) * ray[:, 2]))
    steepest = np.max(down, axis=0) + tilt
    lowered = height - TILT_LEVER_M * math.tan(tilt)
    with np.errstate(divide="ignore"):
        return np.where(steepest > 0, lowered / np.sin(np.maximum(steepest, 0.0)), np.inf)


def split(distances: np.ndarray, reach: float, floor: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Препятствия не дальше ``reach`` и концы лучей, м, в кадре датчика; ``floor`` — ``floor_limits``."""
    directions = zone_directions()
    known = ~np.isnan(distances)
    seen = known & (distances <= reach) & (distances < floor)
    ends = np.minimum(distances[known], reach)
    return directions[seen] * distances[seen, None], directions[known] * ends[:, None]


def read_points(cloud) -> np.ndarray:
    """XYZ облака ``PointCloud2`` как ``(n, 3)``; шаг точки и смещения — из самого сообщения."""
    offsets = {field.name: field.offset for field in cloud.fields}
    layout = np.dtype(
        {
            "names": ["x", "y", "z"],
            "formats": ["<f4", "<f4", "<f4"],
            "offsets": [offsets["x"], offsets["y"], offsets["z"]],
            "itemsize": cloud.point_step,
        }
    )
    data = np.frombuffer(cloud.data, dtype=layout, count=cloud.width * cloud.height)
    return np.stack([data["x"], data["y"], data["z"]], axis=1).astype(np.float64)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Облака дальномеров для Nav2: препятствия и свободные лучи")
    ap.add_argument("--range", type=float, default=DEFAULT_RANGE_M, help="предел дальности датчика, м")
    ap.add_argument("--height", type=float, default=DEFAULT_HEIGHT_M, help="высота датчиков над полом, м")
    ap.add_argument("--pitch-deg", type=float, default=DEFAULT_PITCH_DEG, help="наклон датчиков вниз, град")
    ap.add_argument("--noise", type=float, default=NOISE_M, help="шум расстояния зоны, сигма, м")
    args = ap.parse_args(argv)

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rob_box_sim.ros_exit import shutdown_rclpy
    from sensor_msgs.msg import PointCloud2, PointField

    floor = floor_limits(args.height, math.radians(args.pitch_deg))
    noise = np.random.default_rng(0)

    rclpy.init()
    node = rclpy.create_node("tof_cloud")
    publishers = [node.create_publisher(PointCloud2, topic, 10) for topic in (POINTS_TOPIC, CLEAR_TOPIC)]
    fields = [PointField(name=axis, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, axis in enumerate("xyz")]

    def on_cloud(raw: PointCloud2) -> None:
        distances = zone_distances(ray_distances(read_points(raw)))
        distances = distances + noise.normal(0.0, args.noise, distances.shape)
        for publisher, points in zip(publishers, split(distances, args.range, floor)):
            publisher.publish(
                PointCloud2(
                    header=raw.header,
                    height=1,
                    width=len(points),
                    fields=fields,
                    point_step=12,
                    row_step=12 * len(points),
                    data=array.array("B", points.astype("<f4").tobytes()),
                    is_dense=True,
                )
            )

    node.create_subscription(PointCloud2, RAW_TOPIC, on_cloud, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)
    return 0


if __name__ == "__main__":
    sys.exit(main())
