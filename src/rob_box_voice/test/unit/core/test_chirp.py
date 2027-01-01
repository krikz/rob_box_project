"""Редкий писк (``core/chirp.py``, #7608): у датчика дыма садится батарейка, он пикает раз в сорок секунд."""

from __future__ import annotations

import numpy as np
import pytest

from rob_box_voice.core.chirp import LOST, TIMES, Beep, Metronome, beeps
from rob_box_voice.core.sound_direction import RATE

SECONDS, AT = 5.0, 2.0
BEGAN = 1000.0


def noise(seed=1, loud=0.01):
    return np.random.default_rng(seed).normal(0, loud, (int(SECONDS * RATE), 4))


def whole(sound):
    return np.clip(sound * 32767, -32767, 32767).astype(np.int16)


def with_sound(wave, loud, seed=1):
    """Звук ``wave`` в ``AT`` секунд от начала отрезка, в шуме; ``loud`` - размах."""
    clip, begin = noise(seed), int(AT * RATE)
    size = len(wave)
    edge = np.minimum(1.0, np.minimum(np.arange(size), np.arange(size)[::-1]) / (0.003 * RATE))
    clip[begin : begin + size] += (wave * edge * loud)[:, None]
    return whole(clip)


def when(seconds):
    return np.arange(int(seconds * RATE)) / RATE


def tone(hz, seconds):
    return np.sin(2 * np.pi * hz * when(seconds))


@pytest.mark.parametrize("hz, seconds, loud", [(3100.0, 0.1, 0.1), (3100.0, 0.05, 0.05), (2810.0, 0.2, 0.01), (4050.0, 0.4, 0.05)])
def test_a_short_beep_is_heard_in_the_noise(hz, seconds, loud):
    """Последний - вровень с шумом."""
    [beep] = beeps(with_sound(tone(hz, seconds), loud), BEGAN)
    assert beep.at == pytest.approx(BEGAN + AT, abs=0.04) and beep.hz == pytest.approx(hz, abs=8.0)


def voice(seconds):
    """Голос: гребёнка обертонов, и над тремя килогерцами тоже."""
    return sum(np.sin(2 * np.pi * 220.0 * number * when(seconds)) / number for number in range(1, 30))


def bird(seconds):
    """Чистый, но скользит."""
    return np.sin(2 * np.pi * (2500.0 * when(seconds) + 4000.0 * np.square(when(seconds))))


@pytest.mark.parametrize(
    "wave",
    [np.zeros(1000), voice(0.3), bird(0.15), tone(3100.0, 1.5), tone(3100.0, 0.01), tone(800.0, 0.1)],
    ids=["тихо", "голос", "птица", "свисток", "щелчок", "гудок"],
)
def test_what_is_not_such_a_beep(wave):
    assert beeps(with_sound(wave, 0.1), BEGAN) == []


def told(moments):
    """Что сказал метроном на каждом писке."""
    metronome = Metronome()
    return [round(metronome.hear([Beep(at, 3100.0)]), 1) for at in moments]


def test_the_same_beep_again_and_again():
    assert told([0.0, 40.2, 80.0, 120.1]) == [0, 0, 0, 40.0]


def test_one_may_be_lost():
    """Робот в это время говорил."""
    assert LOST == 1 and told([0.0, 40.0, 120.0, 160.0]) == [0, 0, 0, 40.0]


@pytest.mark.parametrize(
    "moments",
    [
        [0.0, 40.0, 90.0, 120.0, 170.0],  # неровно
        [0.0, 5.0, 10.0, 15.0, 20.0],  # часто: это уже не редкий писк
        [0.0, 300.0, 600.0, 900.0],  # слишком редко
        [0.0, 40.0, 80.0],  # ещё рано говорить
    ],
)
def test_what_is_not_a_battery(moments):
    assert set(told(moments)) == {0}


def test_two_short_ones_are_one():
    moments = [at + more for at in (0.0, 45.0, 90.0, 135.0) for more in (0.0, 0.4)]
    assert told(moments)[-1] == 45.0 and len(moments) == 2 * TIMES


def test_another_tone_between_does_not_matter():
    metronome, heard = Metronome(), []
    for beep in sorted([Beep(at, 3100.0) for at in (0.0, 40.0, 80.0, 120.0)] + [Beep(at, 2400.0) for at in (13.0, 51.0, 97.0)]):
        heard.append((beep.hz, metronome.hear([beep])))
    assert [every for hz, every in heard if hz == 2400.0] == [0.0] * 3 and heard[-1] == (3100.0, pytest.approx(40.0))
