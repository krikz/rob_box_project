"""Узел ``dock_tag_pose``: метка станции в кадре -> ``detected_dock_pose`` (#6302).

Вход: ``/detections`` (apriltag_msgs/AprilTagDetectionArray) и TF
``<кадр камеры> -> tag36h11:<tag_id>`` - оба отдаёт ``apriltag_ros`` (на роботе - компонент в
контейнере камеры, в симе - сервис ``apriltag``). Выход: ``PoseStamped`` в кадре камеры с
меткой времени кадра; в fixed frame ``docking_server`` переводит позу сам. Ядро -
:mod:`rob_box_perception.dock_tag_pose`.

Параметры:
  tag_id            int   (-1 - не задан: узел пишет причину и выходит) - id метки станции
  family            str   (tag36h11) - семейство, как в ``apriltag_config.yaml``
  detections_topic  str   (/detections)
  output_topic      str   (detected_dock_pose) - относительная, в пространстве имён узла
  tf_timeout_sec    float (0.1)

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
    from apriltag_msgs.msg import AprilTagDetectionArray
    from geometry_msgs.msg import PoseStamped
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    rclpy.init(args=argv)
    node = Node('dock_tag_pose')
    tag_id = int(node.declare_parameter('tag_id', -1).value)
    family = str(node.declare_parameter('family', 'tag36h11').value)
    detections_topic = str(node.declare_parameter('detections_topic', '/detections').value)
    output_topic = str(node.declare_parameter('output_topic', 'detected_dock_pose').value)
    tf_timeout = float(node.declare_parameter('tf_timeout_sec', 0.1).value)
    timeout = Duration(seconds=tf_timeout)
    log = node.get_logger()
    try:
        frame = tag_frame(family, tag_id)
    except ValueError as error:
        log.error(f'dock_tag_pose: {error} - позу станции не публикую')
        node.destroy_node()
        shutdown_rclpy(rclpy)
        return 1

    tf = Buffer()
    TransformListener(tf, node)
    pub = node.create_publisher(PoseStamped, output_topic, 10)
    log.info(f'dock_tag_pose: метка {frame} из {detections_topic} -> {pub.topic_name}')

    def lookup(parent, child, stamp):
        try:
            found = tf.lookup_transform(parent, child, Time.from_msg(stamp), timeout=timeout)
        except Exception:  # noqa: BLE001 - нет TF на это время = нет позы в этом кадре
            return None
        t, r = found.transform.translation, found.transform.rotation
        return (t.x, t.y, t.z), (r.x, r.y, r.z, r.w)

    def on_detections(msg):
        ids = (d.id for d in msg.detections)
        pose = dock_tag_pose(msg.header.frame_id, msg.header.stamp, ids, tag_id, family, lookup)
        if pose is None:
            return
        out = PoseStamped()
        out.header.frame_id = pose.frame_id
        out.header.stamp = pose.stamp
        out.pose.position.x, out.pose.position.y, out.pose.position.z = pose.position
        orientation = out.pose.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = pose.orientation
        pub.publish(out)

    node.create_subscription(AprilTagDetectionArray, detections_topic, on_detections, 10)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    shutdown_rclpy(rclpy)
    return 0


if __name__ == '__main__':
    sys.exit(main())
