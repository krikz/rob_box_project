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
from typing import Any, Callable, Iterable, Optional, Tuple

from rob_box_perception.ceiling_relocalization import (
    CeilingRelocalizer,
    CeilingRelocConfig,
    Decision,
    Pose2,
    compose2d,
    parse_layout,
    relative2d,
    tag_id_from_frame,
)
from rob_box_perception.ros_exit import shutdown_rclpy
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


#: ``lookup(родитель, ребёнок, штамп или None - последний)`` → ``(трансформ, его штамп)`` или ``None``.
Lookup = Callable[[str, str, Any], Optional[Tuple[Transform, Any]]]


class RelocRunner:
    """Всё, что делает нода, без ROS: раскладка, кадры меток, поправка и сводка согласия.

    ``lookup`` - TF, ``publish(поза, штамп)`` - в ``/rtabmap/initialpose``, ``log(уровень, строка)`` - журнал узла.
    Кадры: ``frames`` с ключами ``map``, ``odom``, ``base``.
    """

    def __init__(self, reloc: CeilingRelocalizer, frames: dict, lookup: Lookup, publish: Callable[[Pose2, Any], None],
                 log: Callable[[str, str], None], agree_log_s: float = 30.0) -> None:
        self.reloc = reloc
        self.frames = frames
        self.lookup = lookup
        self.publish = publish
        self.log = log
        self.agree_log_s = agree_log_s
        self.camera_in_base: dict = {}
        self.agree = {"n": 0, "sum_m": 0.0, "max_m": 0.0, "max_deg": 0.0, "since": None}

    def on_layout(self, data: str) -> None:
        tags, frame = parse_layout(data)
        if not tags:
            self.log("warning", f"раскладка меток: кадр {frame!r} или меток нет - сравнивать не с чем")
        elif set(tags) != set(self.reloc.tags):
            self.log("info", f"раскладка меток: {len(tags)} в кадре {frame}")
        self.reloc.tags = tags

    def on_tags(self, detections: Iterable[Tuple[str, str, Any, Transform]]) -> None:
        """Кадры меток: ``(кадр метки, кадр камеры, штамп, метка в кадре камеры)``."""
        for child, camera, stamp, tag_in_camera in detections:
            tag_id = tag_id_from_frame(child)
            if tag_id is None or tag_id not in self.reloc.tags:
                continue
            camera_in_base = self._camera_in_base(camera)
            if camera_in_base is None:
                continue
            found = self.lookup(self.frames["map"], self.frames["base"], stamp)
            estimate = pose2(found[0]) if found is not None else None
            decision = self.reloc.observe(stamp_seconds(stamp), tag_id, camera_in_base.compose(tag_in_camera), estimate)
            if decision is not None and decision.kind == "agree":
                self._count_agree(decision)
            elif decision is not None:
                self._correct(decision, stamp)

    def _camera_in_base(self, camera: str) -> Optional[Transform]:
        """Камера в корпусе - из URDF, не меняется: спрашивается один раз."""
        if camera not in self.camera_in_base:
            found = self.lookup(self.frames["base"], camera, None)
            if found is None:
                return None
            self.camera_in_base[camera] = found[0]
        return self.camera_in_base[camera]

    def _count_agree(self, decision: Decision) -> None:
        agree = self.agree
        agree["n"] += 1
        agree["sum_m"] += decision.error_m
        agree["max_m"] = max(agree["max_m"], decision.error_m)
        agree["max_deg"] = max(agree["max_deg"], decision.error_deg)
        if agree["since"] is None:
            agree["since"] = decision.t
        if decision.t - agree["since"] < self.agree_log_s:
            return
        self.log(
            "info",
            f"метки согласны с rtabmap: {agree['n']} кадров за {decision.t - agree['since']:.0f} с, "
            f"расхождение среднее {agree['sum_m'] / agree['n'] * 100:.1f} см, "
            f"макс {agree['max_m'] * 100:.1f} см / {agree['max_deg']:.1f}°",
        )
        agree.update(n=0, sum_m=0.0, max_m=0.0, max_deg=0.0, since=decision.t)

    def _correct(self, decision: Decision, stamp: Any) -> None:
        """Поза по метке на штамп кадра → на последнюю позу одометрии → ``publish``."""
        pose, out_stamp, moved = decision.pose, stamp, ""
        at = self.lookup(self.frames["odom"], self.frames["base"], stamp)
        now = self.lookup(self.frames["odom"], self.frames["base"], None)
        if at is not None and now is not None:
            delta = relative2d(pose2(at[0]), pose2(now[0]))
            pose, out_stamp = compose2d(pose, delta), now[1]
            shift_cm, turn_deg = math.hypot(delta[0], delta[1]) * 100, math.degrees(delta[2])
            moved = f", перенесена одометрией на {shift_cm:.0f} см / {turn_deg:.1f}°"
        self.publish(pose, out_stamp)
        self.log(
            "warning",
            f"RELOC метка {decision.tag_id}: расхождение с rtabmap {decision.error_m * 100:.1f} см / "
            f"{decision.error_deg:.1f}° {self.reloc.config.frames_needed} кадра подряд → initialpose "
            f"({pose[0]:.3f}, {pose[1]:.3f}, {math.degrees(pose[2]):.1f}°){moved}",
        )


def _config(declare: Callable[[str, Any], Any]) -> CeilingRelocConfig:
    defaults = CeilingRelocConfig()
    return CeilingRelocConfig(
        correct_if_m=float(declare("correct_if_m", defaults.correct_if_m).value),
        correct_if_deg=float(declare("correct_if_deg", defaults.correct_if_deg).value),
        frames_needed=int(declare("frames_needed", defaults.frames_needed).value),
        window_s=float(declare("window_s", defaults.window_s).value),
        spread_m=float(declare("spread_m", defaults.spread_m).value),
        spread_deg=float(declare("spread_deg", defaults.spread_deg).value),
        cooldown_s=float(declare("cooldown_s", defaults.cooldown_s).value),
    )


def main(argv: Optional[list] = None) -> int:  # pragma: no cover - нужен ROS
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.duration import Duration
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformListener

    rclpy.init(args=argv)
    node = Node("ceiling_relocalization")
    declare = node.declare_parameter
    if not bool(declare("enabled", False).value):
        node.get_logger().info("ceiling_relocalization выключен (enabled=false): ничего не публикую")
        node.destroy_node()
        shutdown_rclpy(rclpy)
        return 0
    buffer = Buffer(cache_time=Duration(seconds=10.0))
    TransformListener(buffer, node)
    publisher = node.create_publisher(
        PoseWithCovarianceStamped, str(declare("initialpose_topic", INITIALPOSE_TOPIC).value), 1
    )

    def lookup(parent: str, child: str, stamp: Any):
        when = Time() if stamp is None else Time.from_msg(stamp)
        try:
            found = buffer.lookup_transform(parent, child, when, timeout=Duration(seconds=0.1))
        except Exception:  # noqa: BLE001 - нет трансформа = нет наблюдения
            return None
        return transform_from_msg(found.transform), found.header.stamp

    def publish(pose: Pose2, stamp: Any) -> None:
        publisher.publish(initialpose_message(PoseWithCovarianceStamped(), runner.frames["map"], pose, stamp))

    def log(level: str, line: str) -> None:
        # rclpy держит важность за строкой вызова и на другую бросает ValueError: у каждой важности свой вызов.
        if level == "error":
            node.get_logger().error(line)
        elif level == "warning":
            node.get_logger().warning(line)
        else:
            node.get_logger().info(line)

    frames = {
        "map": str(declare("map_frame", "map").value),
        "odom": str(declare("odom_frame", "odom").value),
        "base": str(declare("base_frame", "base_footprint").value),
    }
    runner = RelocRunner(CeilingRelocalizer(_config(declare)), frames, lookup, publish, log,
                         float(declare("agree_log_s", 30.0).value))
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, str(declare("layout_topic", LAYOUT_TOPIC).value),
                             lambda message: runner.on_layout(message.data), latched)
    node.create_subscription(
        TFMessage, str(declare("tags_tf_topic", TAGS_TF_TOPIC).value),
        lambda message: runner.on_tags(
            (t.child_frame_id, t.header.frame_id, t.header.stamp, transform_from_msg(t.transform))
            for t in message.transforms
        ),
        50,
    )
    config = runner.reloc.config
    log("info", f"ceiling_relocalization: порог {config.correct_if_m * 100:.0f} см / {config.correct_if_deg:.0f}°, "
                f"{config.frames_needed} кадра подряд, пауза {config.cooldown_s:.0f} с; жду раскладку")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)
    return 0


def initialpose_message(message: Any, frame_id: str, pose: Pose2, stamp: Any) -> Any:
    """Заполнить ``PoseWithCovarianceStamped``: поза в ``frame_id`` на ``stamp``, ковариация по точности метки."""
    message.header.frame_id = frame_id
    message.header.stamp = stamp
    message.pose.pose.position.x, message.pose.pose.position.y = pose[0], pose[1]
    message.pose.pose.orientation.z = math.sin(pose[2] / 2.0)
    message.pose.pose.orientation.w = math.cos(pose[2] / 2.0)
    message.pose.covariance[0] = message.pose.covariance[7] = POSE_STDDEV_M ** 2
    message.pose.covariance[35] = math.radians(POSE_STDDEV_DEG) ** 2
    return message


if __name__ == "__main__":
    sys.exit(main())
