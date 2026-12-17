"""Нода перелокализации по меткам потолка (#5896, вариант 2). ВЫКЛЮЧЕНА ПО УМОЛЧАНИЮ (``enabled: false``).

На роботе её пока никто не поднимает: настоящих меток на потолке и их раскладки нет. Стенд HIL с потолочной камерой
(``HIL_SIM_CEILING_CAMERA=true``) поднимает её руками:
``python3 -m rob_box_perception.ceiling_relocalization_node --ros-args -p enabled:=true -p use_sim_time:=true``.
Правила решения - ``rob_box_perception.ceiling_relocalization`` (чистое ядро).

Вход:
  ``/ceiling_tags/layout``         std_msgs/String, защёлкнутая: раскладка меток (JSON, кадр ``map``);
  ``/ceiling_camera/apriltag/tf``  tf2_msgs/TFMessage: метки в оптическом кадре потолочной камеры (apriltag_node);
  TF ``base_footprint ← камера`` (URDF), ``map ← base_footprint`` и ``odom ← base_footprint`` на штамп кадра.
Выход: ``/rtabmap/initialpose`` (PoseWithCovarianceStamped) по решению ``correct``, перенесённая одометрией со штампа
кадра на последнюю позу одометрии; строка ``RELOC`` в журнал. Согласие (``agree``) - сводкой раз в ``agree_log_s``.
"""

from __future__ import annotations

import math
import sys
from typing import Any, Optional

from rob_box_perception.ceiling_relocalization import (
    CeilingRelocalizer,
    CeilingRelocConfig,
    Pose2,
    compose2d,
    parse_layout,
    relative2d,
    tag_id_from_frame,
)
from rob_box_perception.tag_relocalization import Transform

LAYOUT_TOPIC = "/ceiling_tags/layout"
TAGS_TF_TOPIC = "/ceiling_camera/apriltag/tf"
INITIALPOSE_TOPIC = "/rtabmap/initialpose"
#: Ковариация публикуемой позы: метка на стенде - 1-2 см и десятые градуса; берём с запасом.
POSE_STDDEV_M = 0.05
POSE_STDDEV_DEG = 3.0


def transform_from_msg(transform: Any) -> Transform:
    """``geometry_msgs/Transform`` → :class:`Transform`."""
    t, r = transform.translation, transform.rotation
    return Transform(float(t.x), float(t.y), float(t.z), (float(r.x), float(r.y), float(r.z), float(r.w)))


def pose2(transform: Transform) -> Pose2:
    """Плоская поза ``(x, y, курс)`` трансформа."""
    return transform.x, transform.y, transform.yaw()


def stamp_seconds(stamp: Any) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def main(argv: Optional[list] = None) -> int:  # pragma: no cover - нужен ROS
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformListener

    rclpy.init(args=argv)
    node = Node("ceiling_relocalization")
    declare = node.declare_parameter
    enabled = bool(declare("enabled", False).value)
    log = node.get_logger()
    if not enabled:
        log.info("ceiling_relocalization выключен (enabled=false): ничего не публикую")
        node.destroy_node()
        rclpy.shutdown()
        return 0
    config = CeilingRelocConfig(
        correct_if_m=float(declare("correct_if_m", CeilingRelocConfig.correct_if_m).value),
        correct_if_deg=float(declare("correct_if_deg", CeilingRelocConfig.correct_if_deg).value),
        frames_needed=int(declare("frames_needed", CeilingRelocConfig.frames_needed).value),
        window_s=float(declare("window_s", CeilingRelocConfig.window_s).value),
        spread_m=float(declare("spread_m", CeilingRelocConfig.spread_m).value),
        spread_deg=float(declare("spread_deg", CeilingRelocConfig.spread_deg).value),
        cooldown_s=float(declare("cooldown_s", CeilingRelocConfig.cooldown_s).value),
    )
    frames = {
        "map": str(declare("map_frame", "map").value),
        "odom": str(declare("odom_frame", "odom").value),
        "base": str(declare("base_frame", "base_footprint").value),
    }
    agree_log_s = float(declare("agree_log_s", 30.0).value)
    reloc = CeilingRelocalizer(config)
    buffer = Buffer(cache_time=Duration(seconds=10.0))
    TransformListener(buffer, node)
    publisher = node.create_publisher(PoseWithCovarianceStamped, str(declare("initialpose_topic", INITIALPOSE_TOPIC).value), 1)
    camera_in_base: dict = {}
    agree = {"n": 0, "sum_m": 0.0, "max_m": 0.0, "max_deg": 0.0, "since": None}

    def lookup(parent: str, child: str, when: Any):
        try:
            stamped = buffer.lookup_transform(parent, child, when, timeout=Duration(seconds=0.1))
        except Exception:  # noqa: BLE001 - нет трансформа = нет наблюдения
            return None
        return stamped

    def on_layout(message: Any) -> None:
        tags, frame = parse_layout(message.data)
        if not tags:
            log.warning(f"раскладка меток: кадр {frame!r} или меток нет - сравнивать не с чем")
        elif set(tags) != set(reloc.tags):
            log.info(f"раскладка меток: {len(tags)} в кадре {frame}")
        reloc.tags = tags

    def report_agree(t: float) -> None:
        if agree["since"] is None:
            agree["since"] = t
        if t - agree["since"] < agree_log_s or not agree["n"]:
            return
        log.info(
            f"метки согласны с rtabmap: {agree['n']} кадров за {t - agree['since']:.0f} с, расхождение "
            f"среднее {agree['sum_m'] / agree['n'] * 100:.1f} см, макс {agree['max_m'] * 100:.1f} см / {agree['max_deg']:.1f}°"
        )
        agree.update(n=0, sum_m=0.0, max_m=0.0, max_deg=0.0, since=t)

    def correct(decision: Any, stamp: Any) -> None:
        pose, moved, out_stamp = decision.pose, "", stamp
        at = lookup(frames["odom"], frames["base"], Time.from_msg(stamp))
        now = lookup(frames["odom"], frames["base"], Time())
        if at is not None and now is not None:
            delta = relative2d(pose2(transform_from_msg(at.transform)), pose2(transform_from_msg(now.transform)))
            pose, out_stamp = compose2d(pose, delta), now.header.stamp
            moved = f", перенесена одометрией на {math.hypot(delta[0], delta[1]) * 100:.0f} см / {math.degrees(delta[2]):.1f}°"
        message = PoseWithCovarianceStamped()
        message.header.frame_id = frames["map"]
        message.header.stamp = out_stamp
        message.pose.pose.position.x, message.pose.pose.position.y = pose[0], pose[1]
        message.pose.pose.orientation.z = math.sin(pose[2] / 2.0)
        message.pose.pose.orientation.w = math.cos(pose[2] / 2.0)
        message.pose.covariance[0] = message.pose.covariance[7] = POSE_STDDEV_M ** 2
        message.pose.covariance[35] = math.radians(POSE_STDDEV_DEG) ** 2
        publisher.publish(message)
        log.warning(
            f"RELOC метка {decision.tag_id}: расхождение с rtabmap {decision.error_m * 100:.1f} см / "
            f"{decision.error_deg:.1f}° {config.frames_needed} кадра подряд → initialpose "
            f"({pose[0]:.3f}, {pose[1]:.3f}, {math.degrees(pose[2]):.1f}°){moved}"
        )

    def on_tags(message: Any) -> None:
        for item in message.transforms:
            tag_id = tag_id_from_frame(item.child_frame_id)
            if tag_id is None or tag_id not in reloc.tags:
                continue
            camera = item.header.frame_id
            if camera not in camera_in_base:
                found = lookup(frames["base"], camera, Time())
                if found is None:
                    continue
                camera_in_base[camera] = transform_from_msg(found.transform)
            tag_in_base = camera_in_base[camera].compose(transform_from_msg(item.transform))
            at = lookup(frames["map"], frames["base"], Time.from_msg(item.header.stamp))
            estimate = pose2(transform_from_msg(at.transform)) if at is not None else None
            t = stamp_seconds(item.header.stamp)
            decision = reloc.observe(t, tag_id, tag_in_base, estimate)
            if decision is None:
                continue
            if decision.kind == "agree":
                agree["n"] += 1
                agree["sum_m"] += decision.error_m
                agree["max_m"] = max(agree["max_m"], decision.error_m)
                agree["max_deg"] = max(agree["max_deg"], decision.error_deg)
                report_agree(t)
                continue
            correct(decision, item.header.stamp)

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, str(declare("layout_topic", LAYOUT_TOPIC).value), on_layout, latched)
    node.create_subscription(TFMessage, str(declare("tags_tf_topic", TAGS_TF_TOPIC).value), on_tags, 50)
    log.info(
        f"ceiling_relocalization: порог {config.correct_if_m * 100:.0f} см / {config.correct_if_deg:.0f}°, "
        f"{config.frames_needed} кадра подряд, пауза {config.cooldown_s:.0f} с; жду раскладку"
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
