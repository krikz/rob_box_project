"""Сырые микрофоны ReSpeaker темой ``/audio/raw`` - пока её кто-то слушает (#7608).

``audio_node`` читает с платы шесть каналов, а роботу отдаёт один - уже очищенный: голос в нём чище, но вода, вентилятор
и гул вычтены. Тем, кому нужен звук как есть, - уху (``ear_node``) - четыре микрофона идут этой темой.

``audio_common_msgs/AudioDataStamped``: ``audio.data`` - int16, пять каналов вперемежку, четыре микрофона и пятым то,
что играет сам робот: по нему видно, что звучит он сам. ``header.stamp`` - когда пришёлся первый отсчёт, часы платы. Нет
слушателя - нет и сообщений: колбэк PortAudio не тратит на них ничего.
"""

from __future__ import annotations

import array
import time
from typing import Any, Callable

TOPIC = "/audio/raw"
FRAME_ID = "mic_array_link"
#: Каналы прошивки 1-4 - микрофоны, 5 - «merged playback», звук в динамик.
CHANNELS = (1, 2, 3, 4, 5)


class RawMicrophones:
    """Издатель сырых каналов."""

    def __init__(
        self, publisher: Any, message_cls: Callable[[], Any], rate_hz: float, clock: Callable[[], float] = time.time
    ) -> None:
        self._publisher = publisher
        self._message_cls = message_cls
        self._rate_hz = rate_hz
        self._clock = clock

    def feed(self, frames: Any) -> None:
        """Кусок захвата ``[отсчёты, каналы]`` из колбэка PortAudio: последний отсчёт - сейчас."""
        if getattr(frames, "ndim", 0) != 2 or frames.shape[1] <= max(CHANNELS):
            return
        if self._publisher.get_subscription_count() == 0:
            return
        began = self._clock() - len(frames) / self._rate_hz
        message = self._message_cls()
        message.header.frame_id = FRAME_ID
        message.header.stamp.sec = int(began)
        message.header.stamp.nanosec = int((began - int(began)) * 1e9)
        message.audio.data = array.array("B", frames[:, list(CHANNELS)].tobytes())
        self._publisher.publish(message)


def attach(node: Any, qos: Any) -> RawMicrophones:
    """Издатель для ``audio_node``."""
    from audio_common_msgs.msg import AudioDataStamped  # noqa: PLC0415 - модуль читают и там, где ROS нет

    return RawMicrophones(node.create_publisher(AudioDataStamped, TOPIC, qos), AudioDataStamped, node.sample_rate)
