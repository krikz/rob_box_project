#!/usr/bin/env python3
"""Какие метки потолка камера видит сейчас — строкой для консоли площадки и шлема (#5888).

Консоли не нужен ``apriltag_msgs``: узел читает выдачу детектора ``ceiling_apriltag``
(``/ceiling_camera/apriltag/detections``, apriltag_msgs/AprilTagDetectionArray) и публикует
``/ceiling_tags/seen`` (std_msgs/String, JSON ``{"t": <время робота, с>, "ids": [100, 107]}``):
сразу при смене набора и не реже раза в ``repeat_s`` (2 с), но не чаще ``max_hz`` (5 Гц) —
событие, а не поток. Детектор молчит дольше ``stale_s`` (3 с) — набор пустеет: метки уже не видно.
Раскладку меток (где какая) публикует отдельно ``/ceiling_tags/layout`` (в HIL — сим,
``rob_box_sim.ceiling_tags_layout``).

Запускается из ``ceiling_apriltag.launch.py`` рядом с детектором: на роботе — с
``CEILING_APRILTAG_ENABLED=true``, на стенде — в оверлее ``compose.hil-ceiling.yaml``.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from typing import Iterable, Optional

SEEN_TOPIC = "/ceiling_tags/seen"
DETECTIONS_TOPIC = "/ceiling_camera/apriltag/detections"


@dataclass
class SeenGate:
    """Когда публиковать набор: смена набора, повтор раз в ``repeat_s``, не чаще ``max_hz``."""

    repeat_s: float = 2.0
    max_hz: float = 5.0
    stale_s: float = 3.0
    ids: tuple = ()
    last_sent: Optional[float] = None
    sent_ids: Optional[tuple] = None
    last_detection: Optional[float] = None
    _pending: bool = field(default=False, repr=False)

    def on_detections(self, now: float, ids: Iterable[int]) -> None:
        self.ids = tuple(sorted(set(int(i) for i in ids)))
        self.last_detection = now

    def due(self, now: float) -> Optional[tuple]:
        """Набор к публикации сейчас или None."""
        if self.last_detection is not None and now - self.last_detection > self.stale_s:
            self.ids = ()
        if self.last_sent is not None and now - self.last_sent < 1.0 / self.max_hz:
            return None
        changed = self.ids != self.sent_ids
        if changed or self.last_sent is None or now - self.last_sent >= self.repeat_s:
            self.last_sent = now
            self.sent_ids = self.ids
            return self.ids
        return None


def payload(now: float, ids: tuple) -> str:
    return json.dumps({"t": round(now, 3), "ids": list(ids)}, separators=(",", ":"))


#: Причина отказа rcl, когда контекст уже закрыл обработчик SIGINT (``RCL_RET_ALREADY_SHUTDOWN``).
ALREADY_SHUT_DOWN = "rcl_shutdown already called"


def shutdown_rclpy(ros) -> None:
    """Закрыть контекст rclpy, если его ещё не закрыл обработчик SIGINT (остановка контейнера ceiling-camera).

    ``if rclpy.ok(): rclpy.shutdown()`` и ``try_shutdown`` гонку не закрывают: на ``ok()`` контекст жив, к
    ``shutdown()`` его закрыл поток обработчика (rmw_zenoh закрывает сессию не мгновенно) - журнал робота
    16-17.12.2026, последний раз
    01:13:10Z: ``RCLError: failed to shutdown: rcl_shutdown already called`` трассой на каждой остановке (тот же разбег,
    что у узлов голоса, #6050; пакета инструментов в образе нет). Отказ ровно с этой причиной - штатная остановка.
    """
    try:
        ros.try_shutdown()
    except Exception as exc:  # noqa: BLE001 - тип RCLError лежит в приватном rclpy._rclpy_pybind11
        if ALREADY_SHUT_DOWN not in str(exc):
            raise


def stop_node(node, ros) -> None:
    """Остановка узла: ``destroy_node`` и :func:`shutdown_rclpy`; второй SIGINT на закрытии - тоже штатная остановка.

    tini шлёт SIGINT всей группе процессов (``TINI_KILL_PROCESS_GROUP``, ceiling-camera в
    ``docker/vision/docker-compose.yaml``), а ``ros2 launch`` - ещё раз своим узлам: второй сигнал приходит, пока узел
    закрывается, и поднимает ``KeyboardInterrupt`` - журнал робота 17-18.12.2026, последний раз 04:42:39Z: трасса из
    ``try_shutdown`` и «process has died … exit code -2» на каждой остановке.
    """
    try:
        node.destroy_node()
        shutdown_rclpy(ros)
    except KeyboardInterrupt:
        pass


def main(argv: Optional[list] = None) -> int:  # pragma: no cover — нужен ROS
    import time

    import rclpy
    from apriltag_msgs.msg import AprilTagDetectionArray
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_msgs.msg import String

    class CeilingTagsSeen(Node):
        def __init__(self) -> None:
            super().__init__("ceiling_tags_seen")
            self._gate = SeenGate(
                repeat_s=float(self.declare_parameter("repeat_s", 2.0).value),
                max_hz=float(self.declare_parameter("max_hz", 5.0).value),
                stale_s=float(self.declare_parameter("stale_s", 3.0).value),
            )
            self._pub = self.create_publisher(String, SEEN_TOPIC, 10)
            self.create_subscription(AprilTagDetectionArray, DETECTIONS_TOPIC, self._on_detections, 10)
            self.create_timer(0.2, self._tick)
            self.get_logger().info(f"{DETECTIONS_TOPIC} → {SEEN_TOPIC} (смена набора, повтор раз в 2 с)")

        def _on_detections(self, msg) -> None:
            self._gate.on_detections(time.time(), (d.id for d in msg.detections))
            self._tick()

        def _tick(self) -> None:
            now = time.time()
            ids = self._gate.due(now)
            if ids is not None:
                self._pub.publish(String(data=payload(now, ids)))

    rclpy.init(args=argv)
    node = CeilingTagsSeen()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stop_node(node, rclpy)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
