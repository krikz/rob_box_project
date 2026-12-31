#!/usr/bin/env python3
"""ear_node - откуда и насколько громко звучит вокруг робота: ``/audio/heard`` (#7608).

Вход: ``/audio/raw`` (``audio_common_msgs/AudioDataStamped``) - четыре сырых микрофона ReSpeaker и то, что играет сам робот;
издаёт ``audio_node``, пока слушают (``core/raw_microphones.py``).
Выход: ``/audio/heard`` (``std_msgs/String``) - раз в ``every_s`` угол и громкость числами, звука в ней нет
(``rob_box_nav_common.heard_status``).

Свой процесс, а не поток в ``audio_node``: счёт там отбирал бы время у захвата, и терялась бы речь (#1050). Нет слушателя у
``/audio/heard`` - узел сам отписывается от микрофонов. Считает :mod:`rob_box_voice.core.ear`.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Optional

import rclpy
from audio_common_msgs.msg import AudioDataStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rob_box_mcp_tools.ros_exit import shutdown_rclpy
from std_msgs.msg import String

from rob_box_nav_common import heard_status
from rob_box_voice.core import raw_microphones
from rob_box_voice.core.ear import SECONDS, Ear, QuietBook

EVERY_S = 5.0
OWN_NOISE_PATH = "/data/ear/own_noise.npz"


class EarNode(Node):
    """Слушает микрофоны, пока слушают его."""

    def __init__(self) -> None:
        super().__init__("ear_node")
        every_s = max(float(self.declare_parameter("every_s", EVERY_S).value), SECONDS)
        book = str(self.declare_parameter("own_noise_path", OWN_NOISE_PATH).value)
        self._ear = Ear(QuietBook(Path(book) if book else None, self._say))
        self._heard = self.create_publisher(String, heard_status.TOPIC, 5)
        self._raw: Optional[Any] = None
        self.create_timer(every_s, self._tick)
        self._say(f"👂 ухо: {raw_microphones.TOPIC} → {heard_status.TOPIC} раз в {every_s:.0f} с, пока слушают")

    def _say(self, line: str) -> None:
        self.get_logger().info(line)

    def _tick(self) -> None:
        if self._heard.get_subscription_count() == 0:
            if self._raw is not None:
                self.destroy_subscription(self._raw)
                self._raw = None
            return
        if self._raw is None:
            self._raw = self.create_subscription(
                AudioDataStamped, raw_microphones.TOPIC, self._on_raw, qos_profile_sensor_data
            )
            return
        status = self._ear.listen()
        if status is not None:
            self._heard.publish(String(data=heard_status.payload(status)))

    def _on_raw(self, message: Any) -> None:
        stamp = message.header.stamp
        self._ear.take(stamp.sec + stamp.nanosec * 1e-9, bytes(message.audio.data))


def main(args: Optional[list] = None) -> None:  # pragma: no cover - нужен ROS
    rclpy.init(args=args)
    node = EarNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)


if __name__ == "__main__":  # pragma: no cover
    main()
