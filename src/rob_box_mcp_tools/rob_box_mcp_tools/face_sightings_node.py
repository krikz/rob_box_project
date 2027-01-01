#!/usr/bin/env python3
"""face_sightings_node - журнал встреч: кого, где и когда робот видел (слово владельца 17.12, «найди человека»), - и
журнал звуков: где, когда и насколько громко было вокруг (31.12, «карта шума», #7608).

Вход:
  ``/perception/observations`` (``rob_box_perception_msgs/Observation``) - лица с ``candidate_id`` (запись галереи)
  передней камеры; ``position_map`` - точка человека, когда глубина и TF дали её честно (``map_status == "ok"``);
  ``/rtabmap/localization_pose`` (``PoseWithCovarianceStamped``, ~1 Гц) - где стоит робот. TF узел не слушает:
  постоянный слушатель ``/tf`` в питоне на плате стоит дорого (``map_pose.py``), поза rtabmap - редкая тема;
  ``/audio/heard`` (``std_msgs/String``) - угол и громкость числами от ``ear_node``; ухо выключено - журнал звуков пуст;
  ``/audio/voice`` (``std_msgs/String``) - с какой стороны только что говорили, от него же;
  ``/audio/vad`` (``std_msgs/Bool``) - человек заговорил и замолчал.
Выход: строки журнала в базе реестра карт и точек (:class:`rob_box_mcp_tools.sightings_store.SightingsStore`,
``map_id`` активной карты) и строка ``📍 встреча`` в журнал узла. Правила - :mod:`rob_box_mcp_tools.core.sightings`,
работа без ROS - :mod:`rob_box_mcp_tools.sightings_runner`. База открывается при первой записи: узел создаётся и там,
где её нет (CI, #5665). Звуки - минутами в свою базу рядом: :mod:`rob_box_mcp_tools.sounds_runner`, ``sounds_store``.

Лицо и звук вместе говорят ещё одно: как плата микрофонов повёрнута на роботе (:mod:`rob_box_mcp_tools.core.board_turn`).
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Optional

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rob_box_nav_common import heard_status
from rob_box_perception_msgs.msg import Observation
from std_msgs.msg import Bool, String

from rob_box_mcp_tools.core import board_turn
from rob_box_mcp_tools.core.sightings import (
    CAMERA_HFOV_DEG,
    VISIT_GAP_S,
    VISIT_MAX_S,
    VISIT_MIN_SAMPLES,
    VisitTracker,
    bearing_of,
)
from rob_box_mcp_tools.ros_exit import shutdown_rclpy
from rob_box_mcp_tools.sightings_runner import (
    FACE_CLASS,
    FRONT_SOURCES,
    POSE_MAX_AGE_S,
    LazyStore,
    SightingsRunner,
    yaw_from_quaternion,
)
from rob_box_mcp_tools.sightings_store import SightingsStore
from rob_box_mcp_tools.sounds_runner import SoundsRunner
from rob_box_mcp_tools.sounds_store import SoundsStore

OBSERVATIONS_TOPIC = "/perception/observations"
POSE_TOPIC = "/rtabmap/localization_pose"


class FaceSightingsNode(Node):
    """Узел журнала встреч. ``enabled: false`` - ничего не слушает и не пишет."""

    def __init__(self) -> None:
        super().__init__("face_sightings")
        declare = self.declare_parameter
        self.enabled = bool(declare("enabled", True).value)
        db_path = str(declare("db_path", "").value) or None
        tracker = VisitTracker(
            gap_s=float(declare("visit_gap_s", VISIT_GAP_S).value),
            max_s=float(declare("visit_max_s", VISIT_MAX_S).value),
            min_samples=int(declare("visit_min_samples", VISIT_MIN_SAMPLES).value),
        )
        store = LazyStore(lambda: SightingsStore(db_path), self._log)
        self.runner = SightingsRunner(
            store, self._log, tracker=tracker,
            pose_max_age_s=float(declare("pose_max_age_s", POSE_MAX_AGE_S).value),
            hfov_deg=float(declare("camera_hfov_deg", CAMERA_HFOV_DEG).value),
            sources=list(declare("sources", list(FRONT_SOURCES)).value),
        )
        self.sounds = SoundsRunner(LazyStore(lambda: SoundsStore(db_path), self._log, "звуков"), self._log)
        self.talks = board_turn.Talks(Path(str(declare("board_turn_path", board_turn.PATH).value)), self._log)
        if not self.enabled:
            self.get_logger().info("face_sightings выключен (enabled=false): журнал встреч не веду")
            return
        self.create_subscription(PoseWithCovarianceStamped, POSE_TOPIC, self._on_pose, 5)
        self.create_subscription(Observation, OBSERVATIONS_TOPIC, self._on_observation, qos_profile_sensor_data)
        self.create_subscription(String, heard_status.TOPIC, lambda message: self.sounds.on_heard(message.data), 5)
        self.create_subscription(String, heard_status.VOICE_TOPIC, lambda message: self._on_voice(message.data), 5)
        self.create_subscription(Bool, "/audio/vad", lambda message: self.talks.on_vad(bool(message.data)), 10)
        self.create_timer(1.0, self.runner.tick)
        self.get_logger().info(
            f"📍 журнал встреч: база {db_path or 'реестра карт и точек'}, встреча закрывается паузой {tracker.gap_s:.0f} с"
        )

    def _log(self, level: str, line: str) -> None:
        # rclpy держит важность за строкой вызова и на другую бросает ValueError: у каждой важности свой вызов.
        if level == "warning":
            self.get_logger().warning(line)
        else:
            self.get_logger().info(line)

    def _on_pose(self, message: Any) -> None:
        pose = message.pose.pose
        q = pose.orientation
        where = (pose.position.x, pose.position.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
        self.runner.on_pose(*where)
        self.sounds.on_pose(*where)

    def _on_voice(self, text: str) -> None:
        status = heard_status.parse(text)
        if status is not None:
            self.talks.on_heard(status)

    def _on_observation(self, message: Any) -> None:
        if message.class_name != FACE_CLASS or message.source not in self.runner.sources:
            return
        if message.image_width:
            self.talks.on_face(bearing_of(message.bbox_cx_px, int(message.image_width), self.runner.hfov_deg))
        if not message.candidate_id:
            return
        map_point = None
        if getattr(message, "map_status", "") == "ok":
            map_point = (message.position_map.x, message.position_map.y)
        self.runner.on_face(message.source, message.candidate_id, message.candidate_similarity, message.bbox_cx_px,
                            message.bbox_w_px, int(message.image_width), map_point)

    def destroy_node(self) -> None:
        # Остановка - открытые встречи и начатую минуту дописываем.
        if self.enabled:
            self.runner.flush()
            self.sounds.flush()
        super().destroy_node()


def main(argv: Optional[list] = None) -> int:  # pragma: no cover - нужен ROS
    rclpy.init(args=argv)
    node = FaceSightingsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # SIGTERM контейнера (docker stop) - штатная остановка.
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)
    return 0


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
