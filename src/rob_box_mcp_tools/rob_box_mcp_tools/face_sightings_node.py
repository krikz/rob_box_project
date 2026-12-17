#!/usr/bin/env python3
"""face_sightings_node - журнал встреч: кого, где и когда робот видел (слово владельца 17.12, «найди человека»).

Вход:
  ``/perception/observations`` (``rob_box_perception_msgs/Observation``) - лица с ``candidate_id`` (запись галереи)
  передней камеры; ``position_map`` - точка человека, когда глубина и TF дали её честно (``map_status == "ok"``);
  ``/rtabmap/localization_pose`` (``PoseWithCovarianceStamped``, ~1 Гц) - где стоит робот. TF узел не слушает:
  постоянный слушатель ``/tf`` в питоне на плате стоит дорого (``map_pose.py``), поза rtabmap - редкая тема.
Выход: строки журнала в базе реестра карт и точек (:class:`rob_box_mcp_tools.sightings_store.SightingsStore`,
``map_id`` активной карты) и строка ``📍 встреча`` в журнал узла. Правила - :mod:`rob_box_mcp_tools.core.sightings`.

Время встречи - время прихода кадра на часах платы (не штамп кадра): на стенде HIL штампы - время сима, а давность и
«то же время дня» мест считаются по настоящим часам.
"""

from __future__ import annotations

import math
import sys
import time
from typing import Any, Callable, Iterable, Optional, Tuple

from rob_box_mcp_tools.core.sightings import (
    CAMERA_HFOV_DEG,
    VISIT_GAP_S,
    VISIT_MAX_S,
    VISIT_MIN_SAMPLES,
    Sample,
    Visit,
    VisitTracker,
    person_point,
)

OBSERVATIONS_TOPIC = "/perception/observations"
POSE_TOPIC = "/rtabmap/localization_pose"
#: Поза робота старше этого, с, - встреча без позы (точка только из глубины).
POSE_MAX_AGE_S = 3.0
FACE_CLASS = "face"
FRONT_SOURCES: Tuple[str, ...] = ("oak_d",)


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class SightingsRunner:
    """Всё, что делает узел, без ROS: поза, кадры лиц, встречи, запись. ``store`` - :class:`SightingsStore`."""

    def __init__(self, store: Any, log: Callable[[str, str], None], clock: Callable[[], float] = time.time,
                 tracker: Optional[VisitTracker] = None, pose_max_age_s: float = POSE_MAX_AGE_S,
                 hfov_deg: float = CAMERA_HFOV_DEG, sources: Iterable[str] = FRONT_SOURCES) -> None:
        self.store = store
        self.log = log
        self.clock = clock
        self.tracker = tracker or VisitTracker()
        self.pose_max_age_s = float(pose_max_age_s)
        self.hfov_deg = float(hfov_deg)
        self.sources = tuple(sources)
        self.pose: Optional[Tuple[float, float, float]] = None
        self.pose_t: float = -1.0
        self.no_map_warned = False
        self.written = 0

    def on_pose(self, x: float, y: float, yaw: float) -> None:
        self.pose = (float(x), float(y), float(yaw))
        self.pose_t = self.clock()

    def robot_pose(self, now: float) -> Optional[Tuple[float, float, float]]:
        if self.pose is None or now - self.pose_t > self.pose_max_age_s:
            return None
        return self.pose

    def on_face(self, source: str, candidate_id: str, similarity: float, bbox_cx_px: float, bbox_w_px: float,
                image_width: int, map_point: Optional[Tuple[float, float]]) -> None:
        """Кадр лица. Не наша камера или лицо без записи галереи - мимо."""
        if source not in self.sources or not candidate_id:
            return
        now = self.clock()
        robot = self.robot_pose(now)
        point, kind = person_point(robot, map_point, bbox_cx_px, image_width, bbox_w_px, hfov_deg=self.hfov_deg)
        sample = Sample(t=now, person_id=candidate_id, robot=robot, person=point, source=kind,
                        face_px=float(bbox_w_px), similarity=float(similarity))
        for visit in self.tracker.feed(sample):
            self.write(visit)

    def tick(self) -> None:
        for visit in self.tracker.tick(self.clock()):
            self.write(visit)

    def flush(self) -> None:
        for visit in self.tracker.flush():
            self.write(visit)

    def write(self, visit: Visit) -> None:
        row = visit.summary()
        map_id = self.store.active_map_id()
        if not map_id:
            if not self.no_map_warned:
                self.log("warning", "📍 нет активной карты в реестре: встречи не записываю (место без карты бессмысленно)")
                self.no_map_warned = True
            return
        self.no_map_warned = False
        self.store.add(map_id, row)
        self.written += 1
        where = "место ?"
        if row["person_x"] is not None:
            where = f"место ({row['person_x']:.1f}, {row['person_y']:.1f}) [{row['person_source']}]"
        robot = "" if row["robot_x"] is None else f", робот ({row['robot_x']:.1f}, {row['robot_y']:.1f})"
        self.log(
            "info",
            f"📍 встреча {str(row['person_id'])[:8]}: {visit.duration_s:.0f} с, кадров {row['samples']}, {where}{robot}",
        )


def main(argv: Optional[list] = None) -> int:  # pragma: no cover - нужен ROS
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rob_box_perception_msgs.msg import Observation

    from rob_box_mcp_tools.sightings_store import SightingsStore

    rclpy.init(args=argv)
    node = Node("face_sightings")
    declare = node.declare_parameter
    if not bool(declare("enabled", True).value):
        node.get_logger().info("face_sightings выключен (enabled=false): журнал встреч не веду")
        node.destroy_node()
        rclpy.shutdown()
        return 0
    db_path = str(declare("db_path", "").value) or None
    store = SightingsStore(db_path)
    tracker = VisitTracker(
        gap_s=float(declare("visit_gap_s", VISIT_GAP_S).value),
        max_s=float(declare("visit_max_s", VISIT_MAX_S).value),
        min_samples=int(declare("visit_min_samples", VISIT_MIN_SAMPLES).value),
    )

    def log(level: str, line: str) -> None:
        getattr(node.get_logger(), "warning" if level == "warning" else "info")(line)

    runner = SightingsRunner(
        store, log, tracker=tracker,
        pose_max_age_s=float(declare("pose_max_age_s", POSE_MAX_AGE_S).value),
        hfov_deg=float(declare("camera_hfov_deg", CAMERA_HFOV_DEG).value),
        sources=list(declare("sources", list(FRONT_SOURCES)).value),
    )

    def on_pose(message: Any) -> None:
        pose = message.pose.pose
        q = pose.orientation
        runner.on_pose(pose.position.x, pose.position.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))

    def on_observation(message: Any) -> None:
        if message.class_name != FACE_CLASS or not message.candidate_id:
            return
        map_point = None
        if getattr(message, "map_status", "") == "ok":
            map_point = (message.position_map.x, message.position_map.y)
        runner.on_face(message.source, message.candidate_id, message.candidate_similarity, message.bbox_cx_px,
                       message.bbox_w_px, int(message.image_width), map_point)

    node.create_subscription(PoseWithCovarianceStamped, POSE_TOPIC, on_pose, 5)
    node.create_subscription(Observation, OBSERVATIONS_TOPIC, on_observation, qos_profile_sensor_data)
    node.create_timer(1.0, runner.tick)
    node.get_logger().info(f"📍 журнал встреч: база {store.db_path}, встреча закрывается паузой {tracker.gap_s:.0f} с")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # SIGTERM контейнера (docker stop) - штатная остановка: открытые встречи дописываем ниже.
        pass
    finally:
        runner.flush()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
