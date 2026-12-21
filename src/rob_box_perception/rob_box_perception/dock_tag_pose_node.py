"""Узел ``dock_tag_pose``: метка станции в кадре -> ``detected_dock_pose`` (#6302).

Вход: ``/tf`` (tf2_msgs/TFMessage) - из него берётся преобразование ``<кадр камеры> ->
tag36h11:<tag_id>``, которое публикует ``apriltag_ros`` (на роботе - компонент в контейнере
камеры, в симе - сервис ``apriltag``). Выход: ``PoseStamped`` в кадре камеры с меткой времени
кадра; в fixed frame ``docking_server`` переводит позу сам. Буфер tf2 не нужен: в симе он
отставал от метки на ~1 с, сообщение ``/tf`` - нет. Ядро - :mod:`rob_box_perception.dock_tag_pose`.

Параметры:
  tag_id        int  (-1 - не задан: узел пишет причину и выходит) - id метки станции
  family        str  (tag36h11) - семейство, как в ``apriltag_config.yaml``
  tf_topic      str  (/tf)
  output_topic  str  (detected_dock_pose) - относительная, в пространстве имён узла

Метку станции печатать того же размера, что остальные (``size`` в ``apriltag_config.yaml``,
0,119 м): список ``tag.ids`` у ``apriltag_ros`` выбрасывает все метки не из списка
(``AprilTagNode.cpp:241``), а их берёт rtabmap.
"""

from __future__ import annotations

import sys

from rob_box_perception.dock_tag_pose import dock_tag_pose, tag_frame
from rob_box_perception.ros_exit import shutdown_rclpy


def main(argv=None) -> int:
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from tf2_msgs.msg import TFMessage

    rclpy.init(args=argv)
    node = Node('dock_tag_pose')
    tag_id = int(node.declare_parameter('tag_id', -1).value)
    family = str(node.declare_parameter('family', 'tag36h11').value)
    tf_topic = str(node.declare_parameter('tf_topic', '/tf').value)
    output_topic = str(node.declare_parameter('output_topic', 'detected_dock_pose').value)
    log = node.get_logger()
    try:
        frame = tag_frame(family, tag_id)
    except ValueError as error:
        log.error(f'dock_tag_pose: {error} - позу станции не публикую')
        node.destroy_node()
        shutdown_rclpy(rclpy)
        return 1

    pub = node.create_publisher(PoseStamped, output_topic, 10)
    log.info(f'dock_tag_pose: метка {frame} из {tf_topic} -> {pub.topic_name}')

    def on_tf(msg):
        pose = dock_tag_pose(msg.transforms, frame)
        if pose is None:
            return
        out = PoseStamped()
        out.header.frame_id = pose.frame_id
        out.header.stamp = pose.stamp
        out.pose.position.x, out.pose.position.y, out.pose.position.z = pose.position
        orientation = out.pose.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = pose.orientation
        pub.publish(out)

    # QoS как у издателей /tf (tf2_ros: надёжная доставка, глубина 100, без хранения)
    tf_qos = QoSProfile(
        depth=100,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )
    node.create_subscription(TFMessage, tf_topic, on_tf, tf_qos)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    shutdown_rclpy(rclpy)
    return 0


if __name__ == '__main__':
    sys.exit(main())
