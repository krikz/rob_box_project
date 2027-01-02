"""Bars of the equaliser by the real sound: ``/voice/music/levels`` (Шифу, 26.12.2026: «ещё мне понравился там эквалайзер»)."""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from rob_box_animations.face.face import Eye, draw_eye
from rob_box_animations.face.scene import FaceContext, Scene
from rob_box_animations.face.states import SCENES
from rob_box_animations.face_director import FaceDirector
from rob_box_animations.face_sound import BeatClock, MusicLevels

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
        assert 0.25 < bars[:, band].mean() < 0.45, band                 # highs move as much as the bass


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


def test_the_mouth_of_a_song_is_not_a_filled_pill():
    """Марафон 29.12, камера: столбики стояли так высоко, что вместо эквалайзера светилась сплошная таблетка."""
    bars = heights(track(20.0))[200:]
    rows = 5.2 * bars
    assert 0.3 < (rows > 2.1).mean() < 0.6 and (rows > 3.6).mean() > 0.05    # три ряда — не всегда, пять — на ударах
    assert (rows < 1.1).mean() > 0.15                                        # и до тонкой линии опускается


def test_a_silent_band_has_no_bar():
    levels = MusicLevels()
    for n in range(30):
        levels.on_levels([180, 0, 180, 180, 180, 180, 180, 180], T0 + n * MESSAGE_S)
        shown = levels.at(T0 + n * MESSAGE_S)
    assert shown[1] == 0.0 and shown[0] > 0.2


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


# ---------------------------------------------------------------- beats
def test_beats_of_an_engine_track_are_counted_from_the_moment_the_first_one_is_heard():
    """Трек встал на клок за 0,4 с до того, как его слышно: на 90 BPM лицо кивало почти в противофазе."""
    clock = BeatClock({'bpm': 90.0, 'started_at': T0, 'beat_at': T0 + 0.41})
    assert clock.bpm == 90.0
    assert clock.beats(T0 + 0.41, 118.0) == pytest.approx(0.0, abs=1e-6)
    assert clock.beats(T0 + 0.41 + 20.0, 118.0) == pytest.approx(30.0, abs=1e-6)
    assert clock.beats(T0, 118.0) < 0.0                                # ещё не слышно


def test_beats_of_a_recording_follow_its_list_and_go_on_after_it():
    marks = [350, 950, 1540, 2110, 2670]                               # сеть играет неровно и разгоняется
    clock = BeatClock({'bpm': None, 'beat_at': T0, 'beats_ms': marks, 'started_at': T0 - 0.46, 'pass_s': 60.0})
    for number, at in enumerate(marks):
        assert clock.beats(T0 + at / 1000.0, 118.0) == pytest.approx(number, abs=1e-6)
    assert clock.beats(T0 + 1.245, 118.0) == pytest.approx(1.5, abs=1e-3)
    assert clock.beats(T0 + 0.05, 118.0) == pytest.approx(-0.5, abs=1e-3)
    assert clock.beats(T0 + 2.67 + 0.56 * 3, 118.0) == pytest.approx(7.0, abs=1e-3)   # список кончился, темп прежний
    assert clock.beats(T0 + 60.0 + 0.95, 118.0) == pytest.approx(1.0, abs=1e-3)       # файл пошёл сначала
    assert clock.bpm == pytest.approx(60.0 / 0.58, abs=0.6)


def test_a_player_that_does_not_tell_when_a_beat_is_heard_is_counted_as_before():
    assert BeatClock({'bpm': 120.0, 'started_at': T0}).beats(T0 + 5.0, 118.0) == pytest.approx(10.0)
    assert BeatClock({'bpm': None, 'started_at': T0}).beats(T0 + 60.0, 118.0) == pytest.approx(118.0)
    assert BeatClock({}).beats(T0, 118.0) is None
    for bad in ([], [5], ['a', 'b'], 'нет', [1, None]):
        assert BeatClock({'beats_ms': bad, 'started_at': T0, 'bpm': 60.0}).beats(T0 + 1.0, 118.0) == pytest.approx(1.0)


def test_director_counts_the_beats_of_the_music_it_hears():
    d = FaceDirector(T0)
    dj = {'enabled': True, 'bpm': None, 'started_at': T0 + 7.54, 'beat_at': T0 + 8.0,
          'beats_ms': [350 + 750 * n for n in range(40)]}
    d.voice_seen(T0 + 8)
    d.on_music_state(json.dumps({'state': 'playing', 'track_id': 'gen:1', 'stops_at': None, 'dj': dj}), T0 + 8)
    d.voice_seen(T0 + 14)
    key, ctx = d.choose(T0 + 8.35 + 7.5)
    assert ctx.beat_phase == pytest.approx(10.0, abs=1e-3) and ctx.bpm == pytest.approx(80.0)
    assert key == 'music_vibe'                                         # 80 BPM — «кайф», а не грув по умолчанию


# ---------------------------------------------------------------- the dance
def eyes_at(name, beat, bpm=100.0):
    """The left eye of a playing scene, ``beat`` beats into it."""
    scene, frame = Scene(SCENES[name]), None
    for n in range(int(round(beat * 60.0 / bpm * 100)) + 1):
        t = n / 100.0
        frame = scene.frame(t, FaceContext(bpm=bpm, beat_phase=t * bpm / 60.0))
    return frame.eye_l.max(axis=2)


def test_the_eyes_nod_on_the_beat_and_it_is_seen():
    """Кивок длиной в один кадр камера не увидела: теперь веки и зрачок идут вниз и возвращаются за полдоли."""
    on_beat, soon, later = (eyes_at('music_groove', 8.0 + part)[0:2].sum() for part in (0.0, 0.2, 0.7))
    assert on_beat < 0.25 * later and soon < 0.8 * later


def test_sunglasses_and_smiling_eyes_jump_on_the_beat():
    glasses, smile = eyes_at('music_shades', 8.0), eyes_at('music_vibe', 9.0)
    assert glasses[1].any() and not glasses[6].any()                   # очки подбросило на ряд
    calm = eyes_at('music_shades', 8.7)
    assert not calm[1].any() and calm[6].any()
    assert smile[:3].sum() > eyes_at('music_vibe', 9.7)[:3].sum()


def test_only_sunglasses_that_are_on_can_jump():
    for lift, first in ((0.0, 2), (1.0, 1)):
        panel = np.zeros((8, 8, 3))
        draw_eye(panel, Eye(shades=1.0, lift=lift), 'l')
        assert int(np.flatnonzero(panel.max(axis=(1, 2)))[0]) == first
