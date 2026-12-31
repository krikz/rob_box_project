"""Тема /audio/raw: сырые микрофоны уходят, только пока их слушают."""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest

from rob_box_voice.core.raw_microphones import CHANNELS, FRAME_ID, RawMicrophones


class Publisher:
    def __init__(self, listeners):
        self.listeners = listeners
        self.sent = []

    def get_subscription_count(self):
        return self.listeners

    def publish(self, message):
        self.sent.append(message)


def message():
    stamp = SimpleNamespace(sec=0, nanosec=0)
    return SimpleNamespace(header=SimpleNamespace(stamp=stamp, frame_id=""), audio=SimpleNamespace(data=None))


def raw(publisher):
    return RawMicrophones(publisher, message, 16000, clock=lambda: 1000.5)


def captured(samples=4096):
    """Захват шестиканальной прошивки: в каждом отсчёте канала ``n`` стоит ``n * 100``."""
    return np.tile(np.arange(6, dtype=np.int16) * 100, (samples, 1))


def test_nobody_listens_nothing_is_sent():
    publisher = Publisher(listeners=0)
    raw(publisher).feed(captured())
    assert publisher.sent == []


def test_four_microphones_and_what_the_robot_plays():
    publisher = Publisher(listeners=1)
    raw(publisher).feed(captured())
    (sent,) = publisher.sent
    assert sent.header.frame_id == FRAME_ID
    stamp = sent.header.stamp
    assert stamp.sec + stamp.nanosec * 1e-9 == pytest.approx(1000.5 - 0.256), "штамп - первый отсчёт, а не последний"
    sound = np.frombuffer(bytes(sent.audio.data), np.int16).reshape(-1, len(CHANNELS))
    assert sound.shape == (4096, 5)
    assert sound[0].tolist() == [100, 200, 300, 400, 500], "очищенный голос (канал 0) сюда не идёт"


def test_a_one_channel_microphone_has_nothing_raw():
    publisher = Publisher(listeners=1)
    raw(publisher).feed(np.zeros((4096, 1), np.int16))
    raw(publisher).feed(b"")
    assert publisher.sent == []
