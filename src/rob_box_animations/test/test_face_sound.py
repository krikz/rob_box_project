"""Bars of the equaliser by the real sound: ``/voice/music/levels`` (Шифу, 26.12.2026: «ещё мне понравился там эквалайзер»)."""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from rob_box_animations.face_director import FaceDirector
from rob_box_animations.face_sound import MusicLevels

T0 = 1_800_000_000.0
MESSAGE_S = 1 / 15                       # the sound server answers about 15 times a second


def byte(db: float) -> int:
    """Decibels of a band as the topic carries them: -54 dB is 0, -6 dB is 255."""
    return int(round(min(max((db + 54.0) / 48.0, 0.0), 1.0) * 255))


def track(seconds: float, loud_db: float = -30.0, swing_db: float = 10.0, tilt_db: float = 2.0):
    """Eight bands of a made-up track, every band swings at its own speed; highs are quieter by ``tilt_db`` a band."""
    for n in range(int(seconds / MESSAGE_S)):
        t = n * MESSAGE_S
        yield T0 + t, [byte(loud_db - tilt_db * k + swing_db * math.sin(t * (2.0 + 0.7 * k) + k)) for k in range(8)]


def heights(messages, fps=25):
    """Bars of every frame while the messages come."""
    levels, shown, queue = MusicLevels(), [], list(messages)
    end = queue[-1][0]
    now = T0
    while now <= end:
        while queue and queue[0][0] <= now:
            at, values = queue.pop(0)
            levels.on_levels(values, at)
        shown.append(levels.at(now))
        now += 1 / fps
    return np.array(shown)


@pytest.mark.parametrize('loud_db', [-24.0, -38.0])
def test_bars_use_the_whole_height_on_a_loud_and_on_a_quiet_track(loud_db):
    bars = heights(track(20.0, loud_db=loud_db))[200:]
    assert bars.min() >= 0.0 and bars.max() <= 1.0
    for band in range(8):
        assert np.percentile(bars[:, band], 90) > 0.6 and np.percentile(bars[:, band], 10) < 0.35, band
        assert 0.3 < bars[:, band].mean() < 0.6, band                   # highs move as much as the bass


def test_bars_glide_between_the_messages_and_fall_slower_than_they_rise():
    steps = np.diff(heights(track(8.0)), axis=0)
    assert steps.max() < 0.6 and steps.min() > -0.3
    assert steps.max() > -steps.min()


def test_bars_come_from_the_sound_only_while_somebody_measures_it():
    levels = MusicLevels()
    assert levels.at(T0) is None                                       # nobody has said a word
    levels.on_levels([200] * 8, T0)
    assert len(levels.at(T0 + 0.1)) == 8
    assert levels.at(T0 + 1.0) is None                                 # the measuring stopped: the beat again
    levels.on_levels([200] * 8, T0 + 2.0)
    levels.on_levels([0] * 8, T0 + 2.1)                                # the end of the music
    assert levels.at(T0 + 2.12) is None


def test_a_silent_band_has_no_bar():
    levels = MusicLevels()
    for n in range(30):
        levels.on_levels([180, 0, 180, 180, 180, 180, 180, 180], T0 + n * MESSAGE_S)
        shown = levels.at(T0 + n * MESSAGE_S)
    assert shown[1] == 0.0 and shown[0] > 0.3


def test_director_hands_the_bands_to_the_music_face_and_the_mouth_follows_them():
    d = FaceDirector(T0)
    snap = {'state': 'playing', 'track_id': 't', 'stops_at': None, 'dj': {'enabled': True, 'bpm': 118.0, 'started_at': T0 + 8}}
    d.voice_seen(T0 + 8)
    d.on_music_state(json.dumps(snap), T0 + 8)
    assert d.choose(T0 + 9)[1].bands is None                           # no topic — the bars go by the beat
    for n in range(40):
        d.on_music_levels([200 if n % 2 else 120, 120, 120, 120, 120, 120, 120, 60], T0 + 9 + n * MESSAGE_S)
    now = T0 + 9 + 40 * MESSAGE_S
    d.voice_seen(now)
    ctx = d.choose(now)[1]
    assert len(ctx.bands) == 8
    mouth = d.tick(now).mouth.max(axis=2)
    assert mouth[2].min() > 0 and np.allclose(mouth, mouth[:, ::-1])


def test_node_listens_to_the_levels_of_the_music():
    import types

    from rob_box_animations.face_node import FaceNode

    node = FaceNode()
    callback = dict(node.subscriptions).get('/voice/music/levels') if isinstance(getattr(node, 'subscriptions', None), list) else None
    if callback is None:
        pytest.skip('real rclpy: the subscription is checked on the robot')
    heard = []
    node.director.on_music_levels = lambda values, now: heard.append(list(values))
    callback(types.SimpleNamespace(data=[1, 2, 3, 4, 5, 6, 7, 8]))
    assert heard == [[1, 2, 3, 4, 5, 6, 7, 8]]
