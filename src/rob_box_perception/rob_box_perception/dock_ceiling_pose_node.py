"""Узел ``dock_ceiling_pose``: метки на потолке -> ``detected_dock_pose`` для ``opennav_docking`` (#6302).

Вход:
  ``/ceiling_camera/apriltag/tf``  tf2_msgs/TFMessage - метки в оптическом кадре потолочной камеры (``apriltag_node``);
  ``/tf_static``                   цепочка ``base_footprint <- камера`` из URDF.
Выход: ``PoseStamped`` станции в кадре ``base_footprint`` со штампом кадра камеры; в свой ``fixed_frame`` её
переводит ``docking_server`` - по одометрии на тот же штамп. Ядро - :mod:`rob_box_perception.dock_ceiling_pose`.

Параметры:
  layout_file   str  ("" - не задан: узел пишет причину и выходит) - раскладка меток станции (JSON, кадр ``dock``)
  tags_tf_topic str  (/ceiling_camera/apriltag/tf)
  base_frame    str  (base_footprint)
  output_topic  str  (detected_dock_pose) - относительная, в пространстве имён узла

Настройки ``docking_server`` под этот узел: ``external_detection_translation_*`` и ``external_detection_rotation_*`` -
нули (поза уже станции, а не метки), ``staging_x_offset`` не дальше ряда меток.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

from rob_box_perception.ceiling_relocalization import tag_id_from_frame
from rob_box_perception.ceiling_relocalization_node import TAGS_TF_TOPIC, transform_from_msg
from rob_box_perception.dock_ceiling_pose import dock_in_base, parse_dock_layout, robot_in_dock, static_chain
from rob_box_perception.ros_exit import shutdown_rclpy


def main(argv=None) -> int:  # pragma: no cover - нужен ROS
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from tf2_msgs.msg import TFMessage

    rclpy.init(args=argv)
    node = Node('dock_ceiling_pose')
    layout_file = str(node.declare_parameter('layout_file', '').value)
    tags_tf_topic = str(node.declare_parameter('tags_tf_topic', TAGS_TF_TOPIC).value)
    base_frame = str(node.declare_parameter('base_frame', 'base_footprint').value)
    output_topic = str(node.declare_parameter('output_topic', 'detected_dock_pose').value)
    log = node.get_logger()
    try:
        if not layout_file:
            raise ValueError('не задан layout_file')
        tags = parse_dock_layout(Path(layout_file).read_text(encoding='utf-8'))
    except (OSError, ValueError) as error:
        log.error(f'dock_ceiling_pose: {error} - позу станции не публикую')
        node.destroy_node()
        shutdown_rclpy(rclpy)
        return 1

    # Камера в корпусе - цепочка неподвижных звеньев URDF. Она вся в /tf_static (защёлкнут), поэтому общий /tf с его
    # сотней сообщений в секунду узлу не нужен.
    links = {}
    camera_in_base = {}
    pub = node.create_publisher(PoseStamped, output_topic, 10)
    log.info(f'dock_ceiling_pose: метки {sorted(tags)} из {tags_tf_topic} -> {pub.topic_name}')

    def on_static(msg):
        for stamped in msg.transforms:
            links[stamped.child_frame_id] = (stamped.header.frame_id, transform_from_msg(stamped.transform))
        camera_in_base.clear()

    def camera_transform(camera):
        """Камера в корпусе по неподвижным звеньям; цепочка ещё не пришла - ``None``."""
        if camera not in camera_in_base:
            found = static_chain(links, base_frame, camera)
            if found is None:
                log.warning(f'в /tf_static нет цепочки {base_frame} <- {camera}', throttle_duration_sec=5.0)
                return None
            camera_in_base[camera] = found
        return camera_in_base[camera]

    def on_tags(msg):
        seen, header = [], None
        for stamped in msg.transforms:
            tag_id = tag_id_from_frame(stamped.child_frame_id)
            if tag_id not in tags:
                continue
            camera = camera_transform(stamped.header.frame_id)
            if camera is None:
                return
            seen.append((tag_id, camera.compose(transform_from_msg(stamped.transform))))
            header = stamped.header
        robot = robot_in_dock(tags, seen)
        if robot is None:
            return
        x, y, yaw = dock_in_base(robot)
        out = PoseStamped()
        out.header.frame_id = base_frame
        out.header.stamp = header.stamp
        out.pose.position.x, out.pose.position.y = x, y
        out.pose.orientation.z, out.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        pub.publish(out)

    latched = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(TFMessage, '/tf_static', on_static, latched)
    node.create_subscription(TFMessage, tags_tf_topic, on_tags, 10)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    shutdown_rclpy(rclpy)
    return 0


if __name__ == '__main__':
    sys.exit(main())
