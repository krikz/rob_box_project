#!/usr/bin/env python3
"""ear_node - что, откуда и насколько громко звучит вокруг робота (#7608).

Вход: ``/audio/raw`` (``audio_common_msgs/AudioDataStamped``) - четыре сырых микрофона ReSpeaker и то, что играет сам робот;
издаёт ``audio_node``, пока слушают (``core/raw_microphones.py``); ``/audio/vad`` (``std_msgs/Bool``) - заговорили и замолчали.
Выход (``std_msgs/String``), самого звука в нём нет:

* ``/audio/heard`` - раз в ``every_s`` секунд угол, громкость и имена узнанных звуков (``rob_box_nav_common.heard_status``);
* ``/audio/sound_event`` - стекло, плач, писк датчика дыма: сразу, как узнал (``rob_box_nav_common.sound_event``);
* ``/audio/voice`` - с какой стороны только что говорили: тем же форматом, как замолчали.

Свой процесс, а не поток в ``audio_node``: счёт там отбирал бы время у захвата, и терялась бы речь (#1050). Никто не слушает
узел - и он не слушает микрофоны. Считает :mod:`rob_box_voice.core.ear`.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Optional

import rclpy
from audio_common_msgs.msg import AudioDataStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rob_box_mcp_tools.ros_exit import shutdown_rclpy
from std_msgs.msg import Bool, String

from rob_box_nav_common import heard_status, sound_event
from rob_box_voice.core import raw_microphones
from rob_box_voice.core.ear import SECONDS, Ear, QuietBook
from rob_box_voice.core.sound_tags import SoundTags

EVERY_S = 5
#: Имена звуков спрашиваем каждую секунду, ровно: стекло бьётся один раз.
TICK_S = 1.0
OWN_NOISE_PATH = "/data/ear/own_noise.npz"
VAD_TOPIC = "/audio/vad"


class EarNode(Node):
    """Слушает микрофоны, пока слушают его."""

    def __init__(self) -> None:
        super().__init__("ear_node")
        self._every = max(int(self.declare_parameter("every_s", EVERY_S).value), math.ceil(SECONDS))
        book = str(self.declare_parameter("own_noise_path", OWN_NOISE_PATH).value)
        self._ear = Ear(QuietBook(Path(book) if book else None, self._say), self._names())
        self._heard = self.create_publisher(String, heard_status.TOPIC, 5)
        self._events = self.create_publisher(String, sound_event.TOPIC, 5)
        self._voices = self.create_publisher(String, heard_status.VOICE_TOPIC, 5)
        self._speech_began: Optional[float] = None
        self.create_subscription(Bool, VAD_TOPIC, lambda message: self._on_vad(bool(message.data)), 10)
        self._raw: Optional[Any] = None
        self._ticks = 0
        self.create_timer(TICK_S, self._tick)
        self._say(f"👂 ухо: {raw_microphones.TOPIC} → {heard_status.TOPIC} раз в {self._every} с, пока слушают")

    def _say(self, line: str) -> None:
        self.get_logger().info(line)

    def _names(self) -> Optional[SoundTags]:
        """Кто узнаёт звуки по имени; модели на плате нет - обходимся без имён."""
        try:
            return SoundTags()
        except FileNotFoundError as error:
            self._say(f"👂 имён звуков не будет, только угол и громкость: {error}")
            return None

    def _tick(self) -> None:
        if not any(topic.get_subscription_count() for topic in (self._heard, self._events, self._voices)):
            if self._raw is not None:
                self.destroy_subscription(self._raw)
                self._raw = None
            return
        if self._raw is None:
            self._raw = self.create_subscription(
                AudioDataStamped, raw_microphones.TOPIC, self._on_raw, qos_profile_sensor_data
            )
            return
        self._ticks += 1
        for event in self._ear.name():
            self._events.publish(String(data=sound_event.payload(event)))
            self._say(f"👂 {event.name}, уверенность {event.sure:.2f}")
        status = self._ear.listen() if self._ticks >= self._every else None
        if status is not None:
            self._ticks = 0
            self._heard.publish(String(data=heard_status.payload(status)))

    def _on_vad(self, speaking: bool) -> None:
        """Человек замолчал - сразу сказать, откуда говорил: через секунду ответит робот, и слышно будет его."""
        now = self.get_clock().now().nanoseconds * 1e-9
        began, self._speech_began = self._speech_began, now if speaking else None
        voice = self._ear.voice(began, now) if began is not None and not speaking else None
        if voice is not None:
            self._voices.publish(String(data=heard_status.payload(voice)))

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
