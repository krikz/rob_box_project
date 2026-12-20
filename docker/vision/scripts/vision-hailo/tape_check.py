#!/usr/bin/env python3
"""Глубина OAK-D и метки AprilTag против рулетки — сводка за N секунд одной командой (#6302, «На полу» п. 4).

Человек стоит перед роботом на отмеренном расстоянии, метка — в кадре; скрипт слушает:

* ``/perception/observations`` (``rob_box_perception_msgs/Observation``, публикуют vision-hailo и vision-face):
  ``distance_m`` детекций ``person`` и ``face`` с ``position_valid``, а невалидные — по ``position_status``;
* ``/tf`` (``tf2_msgs/TFMessage``): преобразования «кадр камеры → ``tag36h11:<id>``», которые публикует
  ``apriltag_ros`` в контейнере камеры, — расстояние до центра метки и её координаты в optical frame.

На выходе — медиана, p10/p90 и число замеров по каждому классу и каждой метке; с ``--truth`` — ошибка медианы
против рулетки. Только чтение.

На Vision Pi (скрипт смонтирован в контейнер vision-hailo как ``/scripts``)::

    docker exec vision-hailo /ros_scripts/ros_tool.sh -t 40 python3 /scripts/tape_check.py --seconds 20 --truth 2.0

``distance_m`` — от оптического центра камеры до центра бокса (ADR-0138), не до носа робота: рулетку мерить от
камеры. Метка — расстояние до её центра (``tag36h11`` 0,119 м, ``apriltag_config.yaml``).
"""

from __future__ import annotations

import argparse
import math
import re
import sys
import time
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence

#: Кадр метки у apriltag_ros: ``<семейство>:<id>``.
TAG_FRAME = re.compile(r"^(?P<family>tag\w+):(?P<id>\d+)$")


@dataclass
class Series:
    """Замеры одного класса или одной метки."""

    values: List[float] = field(default_factory=list)
    invalid: Counter = field(default_factory=Counter)
    xyz: List[Sequence[float]] = field(default_factory=list)

    def add(self, value: float, xyz: Optional[Sequence[float]] = None) -> None:
        self.values.append(float(value))
        if xyz is not None:
            self.xyz.append(tuple(float(c) for c in xyz))


def percentile(values: Sequence[float], q: float) -> float:
    """Перцентиль с линейной интерполяцией (как ``numpy.percentile`` по умолчанию), без numpy."""
    if not values:
        return math.nan
    ordered = sorted(values)
    position = (len(ordered) - 1) * q / 100.0
    low = math.floor(position)
    high = math.ceil(position)
    if low == high:
        return ordered[int(position)]
    return ordered[low] + (ordered[high] - ordered[low]) * (position - low)


def tag_key(child_frame_id: str) -> Optional[str]:
    """``tag36h11:21`` → ``tag36h11:21``; чужие кадры (``base_link``, ``camera_link``) → None."""
    match = TAG_FRAME.match(child_frame_id.strip().lstrip("/"))
    return None if match is None else f"{match['family']}:{int(match['id'])}"


def summary_line(name: str, series: Series, truth: Optional[float]) -> str:
    """Строка сводки: n, медиана, p10/p90; ошибка против рулетки; отказы глубины по причинам."""
    parts = [f"{name}:"]
    if series.values:
        median = percentile(series.values, 50)
        parts.append(
            f"n={len(series.values)} медиана {median:.3f} м (p10 {percentile(series.values, 10):.3f}, "
            f"p90 {percentile(series.values, 90):.3f})"
        )
        if series.xyz:
            columns = list(zip(*series.xyz))
            parts.append("xyz " + "/".join(f"{percentile(list(c), 50):+.3f}" for c in columns))
        if truth is not None:
            parts.append(f"ошибка {median - truth:+.3f} м ({100.0 * (median - truth) / truth:+.1f} %)")
    else:
        parts.append("замеров нет")
    if series.invalid:
        total = len(series.values) + sum(series.invalid.values())
        reasons = ", ".join(f"{status} {count}" for status, count in series.invalid.most_common())
        parts.append(f"без глубины {sum(series.invalid.values())} из {total} ({reasons})")
    return " ".join(parts)


def report(observations: Dict[str, Series], tags: Dict[str, Series], truth: Optional[float]) -> List[str]:
    """Сводка целиком: сначала классы детекций, потом метки, по имени."""
    lines = [summary_line(name, observations[name], truth) for name in sorted(observations)]
    lines += [summary_line(name, tags[name], truth) for name in sorted(tags)]
    return lines or ["ни наблюдений, ни меток за время замера"]


def collect(seconds: float, classes: Iterable[str]) -> tuple:  # pragma: no cover - нужен ROS
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rob_box_perception_msgs.msg import Observation
    from tf2_msgs.msg import TFMessage

    wanted = set(classes)
    observations: Dict[str, Series] = defaultdict(Series)
    tags: Dict[str, Series] = defaultdict(Series)

    def on_observation(msg) -> None:
        if msg.class_name not in wanted:
            return
        series = observations[msg.class_name]
        if msg.position_valid:
            series.add(msg.distance_m, (msg.position.x, msg.position.y, msg.position.z))
        else:
            series.invalid[msg.position_status or "?"] += 1

    def on_tf(msg) -> None:
        for transform in msg.transforms:
            key = tag_key(transform.child_frame_id)
            if key is None:
                continue
            t = transform.transform.translation
            tags[key].add(math.sqrt(t.x * t.x + t.y * t.y + t.z * t.z), (t.x, t.y, t.z))

    rclpy.init()
    node = rclpy.create_node("vision_tape_check")
    node.create_subscription(Observation, "/perception/observations", on_observation, qos_profile_sensor_data)
    tf_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
    node.create_subscription(TFMessage, "/tf", on_tf, tf_qos)
    deadline = time.monotonic() + seconds
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except Exception as exc:  # noqa: BLE001 - контекст мог закрыть обработчик сигнала (тот же разбег, что #6050)
            if "rcl_shutdown already called" not in str(exc):
                raise
    return dict(observations), dict(tags)


def main(argv: Optional[List[str]] = None) -> int:  # pragma: no cover - нужен ROS
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seconds", type=float, default=20.0, help="сколько слушать (20 с)")
    parser.add_argument("--truth", type=float, default=None, help="расстояние по рулетке, м — для ошибки медианы")
    parser.add_argument("--classes", default="person,face", help="классы детекций через запятую (person,face)")
    args = parser.parse_args(argv)
    observations, tags = collect(args.seconds, [c for c in args.classes.split(",") if c])
    print(f"tape_check: {args.seconds:.0f} с" + ("" if args.truth is None else f", рулетка {args.truth:.2f} м"))
    for line in report(observations, tags, args.truth):
        print(line)
    return 0


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
