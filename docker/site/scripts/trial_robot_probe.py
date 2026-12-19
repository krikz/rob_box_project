#!/usr/bin/env python3
"""«Робот» пробного стека консоли: кадры цветной камеры и одометрия от узла того же дистрибутива (#6302).

Запускается в образе консоли, в сети пробного роутера (docker/site/compose.trial.yaml) — и только там: в сети
боевого стека такой узел подменил бы одометрию и камеру настоящего робота.

    docker run --rm -d --name site-trial-probe --network container:site-trial-router \
        -e ROS_DOMAIN_ID=0 -e ROS_DISTRO=lyrical -e RMW_IMPLEMENTATION=rmw_zenoh_cpp \
        -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e ROBOT_ID=<ID робота> -e ZENOH_LISTEN_IP=127.0.0.1 \
        -v "$PWD/../common/scripts:/ros_scripts:ro" -v "$PWD/../common/config:/common_config:ro" \
        -v "$PWD/scripts/trial_robot_probe.py:/probe.py:ro" \
        --entrypoint /ros_scripts/ros_with_namespace.sh <образ консоли> \
        bash -c 'source /opt/ros/$ROS_DISTRO/setup.bash; timeout 300 python3 /probe.py'

Что видно на консоли: ``/healthz`` — ``robot.age_ms`` десятки миллисекунд; на мостике — «РОБОТ: НА СВЯЗИ» и кадр с
надписью и счётчиком на экране камеры. Издатель другого дистрибутива ROS консоль не услышит (``age_ms: -1``).
"""

from __future__ import annotations

import os

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

COLOR_TOPIC = "/camera/camera/color/image_raw/compressed"
ODOM_TOPIC = "/odom"
PERIOD_S = 0.1
WIDTH, HEIGHT = 640, 480


class TrialRobotProbe(Node):
    """Издаёт JPEG 640×480 и одометрию 10 раз в секунду."""

    def __init__(self) -> None:
        super().__init__("site_trial_probe")
        self._frames = self.create_publisher(CompressedImage, COLOR_TOPIC, 10)
        self._odom = self.create_publisher(Odometry, ODOM_TOPIC, 10)
        self._count = 0
        self._label = os.environ.get("ROS_DISTRO", "ros").upper() + " E2E"
        self.create_timer(PERIOD_S, self._tick)

    def _tick(self) -> None:
        self._count += 1
        image = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
        image[:, :, 0] = np.linspace(40, 200, WIDTH, dtype=np.uint8)[None, :]
        image[:, :, 1] = np.linspace(200, 60, HEIGHT, dtype=np.uint8)[:, None]
        image[:, :, 2] = (self._count * 4) % 255
        cv2.putText(image, self._label, (60, 220), cv2.FONT_HERSHEY_SIMPLEX, 2.2, (255, 255, 255), 5)
        cv2.putText(image, f"frame {self._count}", (60, 320), cv2.FONT_HERSHEY_SIMPLEX, 1.6, (255, 255, 0), 4)
        encoded_ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if not encoded_ok:
            self.get_logger().warning("кадр не сжался в JPEG — пропуск")
            return
        frame = CompressedImage()
        frame.header.stamp = self.get_clock().now().to_msg()
        frame.header.frame_id = "camera_color_optical_frame"
        frame.format = "jpeg"
        frame.data = encoded.tobytes()
        self._frames.publish(frame)
        odometry = Odometry()
        odometry.header.stamp = frame.header.stamp
        odometry.twist.twist.linear.x = 0.12
        self._odom.publish(odometry)


def main() -> None:
    rclpy.init()
    node = TrialRobotProbe()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
