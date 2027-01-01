"""Чужой звук без шума самого робота: вдвое тише лидара - а слышен; чужого нет - нули."""

from __future__ import annotations

import math

import numpy as np
import pytest

from rob_box_voice.core import sound_clean
from rob_box_voice.core import sound_direction as sd
from rob_box_voice.core.sound_direction import RATE

SAMPLES = 3 * RATE


def from_side(degrees, sound):
    """Звук издалека под углом к плате, без комнаты: ``[отсчёты, 4]``."""
    freqs = np.fft.rfftfreq(len(sound), 1 / RATE)
    toward = np.array([math.cos(math.radians(degrees)), math.sin(math.radians(degrees))])
    late = [-(toward @ np.array(place)) / sd.SOUND_M_S for place in sd.MICROPHONES]
    spectrum = np.fft.rfft(sound)
    return np.array([np.fft.irfft(spectrum * np.exp(-2j * math.pi * freqs * delay), len(sound)) for delay in late]).T


def noise(loud, seed, samples=SAMPLES):
    return np.random.default_rng(seed).normal(0, loud, samples)


def robot(seed, samples=SAMPLES):
    """Лидар с одной стороны и чуть-чуть своего шума у каждого микрофона."""
    return from_side(0.0, noise(0.01, seed, samples)) + np.random.default_rng(seed + 500).normal(0, 0.001, (samples, 4))


def alike(one, other):
    return float((one * other).sum() / math.sqrt(np.square(one).sum() * np.square(other).sum()))


@pytest.fixture(scope="module")
def own():
    return sd.own_noise(robot(1, 10 * RATE))


@pytest.mark.parametrize("side", [90.0, 200.0])
def test_a_sound_quieter_than_the_lidar_comes_through(own, side):
    foreign = from_side(side, noise(0.005, 2))
    clip = robot(3) + foreign
    assert alike(clip[:, 0], foreign[:, 0]) < 0.5
    assert alike(sound_clean.clean(clip, own), foreign[:, 0]) > 0.9


def test_a_knock_stays_where_it_was(own):
    knock = np.zeros(SAMPLES)
    knock[20000:20400] = noise(0.1, 4, 400) * np.hanning(400)
    heard = sound_clean.clean(robot(5) + from_side(120.0, knock), own)
    assert abs(int(np.abs(heard).argmax()) - 20200) < 200
    assert np.abs(heard[:18000]).max() < 0.2 * np.abs(heard).max(), "кроме стука, тихо"


@pytest.mark.parametrize("loud", [0.005, 0.1])
def test_quiet_and_loud_come_out_equally_loud(own, loud):
    heard = sound_clean.clean(robot(6) + from_side(120.0, noise(loud, 7)), own)
    assert heard.dtype == np.float32 and len(heard) == SAMPLES
    assert np.sqrt(np.square(heard).mean()) == pytest.approx(sound_clean.LOUD, rel=1e-3)


def test_the_robot_alone_is_silence(own):
    assert not sound_clean.clean(robot(8), own).any()


def test_a_robot_that_does_not_know_itself_gives_the_first_microphone_as_it_is():
    clip = (robot(9) * 32767).astype(np.int16)
    assert sound_clean.clean(clip, None) == pytest.approx(clip[:, 0] / 32768.0, abs=1e-6)
