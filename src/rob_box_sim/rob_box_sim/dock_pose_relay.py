"""Поза метки докстанции для ``opennav_docking`` в симе (#6302, опыт 20.12.2026).

``apriltag_ros`` кладёт позу метки только в TF ``<кадр камеры> → tag36h11:<id>``. Буфер TF на Python в графе сима
не успевает за всем ``/tf`` (поиск на время детекции давал «extrapolation into the future», TF метки отставал от
``/detections`` на ~1 с), поэтому мост читает ``/tf`` сам и берёт преобразование, чей ребёнок — кадр метки: его
родитель — сам кадр камеры, цепочка не нужна. Выход — ``geometry_msgs/PoseStamped`` в ``/detected_dock_pose``
(``SimpleChargingDock`` с ``use_external_detection_pose: true``), заголовок — как у преобразования.

На роботе — узел ``dock_tag_pose`` пакета ``rob_box_perception`` (#6597; с #6610 читает ``/tf`` так же); этот модуль — только для сима, без сборки
образа (``docker/sim/compose.dock.yaml`` монтирует файл).

    python3 dock_pose_relay.py [id метки, 0]
"""

from __future__ import annotations

import sys

from rob_box_sim.ros_exit import shutdown_rclpy

TAG_FAMILY = "tag36h11"


def tag_frame(tag_id: int, family: str = TAG_FAMILY) -> str:
    """Имя кадра метки у ``apriltag_ros`` (``AprilTagNode.cpp``: ``family + ":" + id``)."""
    return f"{family}:{tag_id}"


def pick_transform(transforms, frame: str):
    """Последнее преобразование с ``child_frame_id == frame`` из сообщения ``/tf`` или ``None``."""
    found = None
    for tf in transforms:
        if tf.child_frame_id == frame:
            found = tf
    return found


def main(argv: list[str] | None = None) -> int:
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from tf2_msgs.msg import TFMessage

    args = sys.argv[1:] if argv is None else argv
    frame = tag_frame(int(args[0]) if args else 0)

    class Relay(Node):
        def __init__(self) -> None:
            super().__init__(
                "dock_pose_relay",
                parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)],
            )
            self.pub = self.create_publisher(PoseStamped, "/detected_dock_pose", 10)
            self.create_subscription(TFMessage, "/tf", self.on_tf, 100)
            self.count = 0

        def on_tf(self, msg: TFMessage) -> None:
            tf = pick_transform(msg.transforms, frame)
            if tf is None:
                return
            pose = PoseStamped()
            pose.header = tf.header
            t = tf.transform.translation
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = t.x, t.y, t.z
            pose.pose.orientation = tf.transform.rotation
            self.pub.publish(pose)
            self.count += 1
            if self.count % 50 == 1:
                self.get_logger().info(f"{frame} в {tf.header.frame_id}: {t.x:.3f} {t.y:.3f} {t.z:.3f} (#{self.count})")

    rclpy.init()
    node = None
    try:
        node = Relay()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # штатная остановка: сигнал или контекст, закрытый обработчиком сигнала rclpy
    finally:
        if node is not None:
            node.destroy_node()
        shutdown_rclpy(rclpy)
    return 0


if __name__ == "__main__":
    sys.exit(main())
