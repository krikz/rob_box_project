"""Дальномеры у пола в Gazebo → два облака для Nav2: «здесь препятствие» и «досюда свободно» (#6972).

Что в облаках и как из зон вычитается пол — ``rob_box_nav_common.tof_zones``: тот же расчёт делает робот по данным
платы датчиков. Здесь только то, что есть лишь в симе: зона получается из лучей gpu_lidar. Gazebo считает на зону
девять лучей: центр, края и углы (края у соседних зон общие). Зона берёт ближайший, шум расстояния добавляется к ней.
Порядок зон — как у gpu_lidar: строки снизу вверх, в строке — справа налево.
Тест — tests/unit/sim/test_sim_tof_cloud.py.

  python3 -m rob_box_sim.tof_cloud --range 1.3 --height 0.15 --pitch-deg 8
"""

from __future__ import annotations

import argparse
import math
import sys

import numpy as np

from rob_box_nav_common.tof_zones import (
    CLEAR_TOPIC,
    DEFAULT_HEIGHT_M,
    DEFAULT_PITCH_DEG,
    DEFAULT_RANGE_M,
    POINTS_TOPIC,
    ZONES,
    cloud_message,
    floor_limits,
    read_points,
    split,
)

RAW_TOPIC = "/tof/raw"
#: Лучей Gazebo по каждой оси (tof_rays в rob_box.xacro): центры зон и границы между ними.
RAYS = 2 * ZONES + 1
#: Шум расстояния зоны, сигма, м.
NOISE_M = 0.02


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
    from sensor_msgs.msg import PointCloud2

    floor = floor_limits(args.height, math.radians(args.pitch_deg))
    noise = np.random.default_rng(0)

    rclpy.init()
    node = rclpy.create_node("tof_cloud")
    publishers = [node.create_publisher(PointCloud2, topic, 10) for topic in (POINTS_TOPIC, CLEAR_TOPIC)]

    def on_cloud(raw: PointCloud2) -> None:
        distances = zone_distances(ray_distances(read_points(raw)))
        distances = distances + noise.normal(0.0, args.noise, distances.shape)
        for publisher, points in zip(publishers, split(distances, args.range, floor)):
            publisher.publish(cloud_message(raw.header, points))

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
