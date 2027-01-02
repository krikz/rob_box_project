"""Откуда звук: комната с эхом, капли, вода поверх собственного лидара и тишина."""

from __future__ import annotations

import math

import numpy as np
import pytest

from rob_box_voice.core import sound_direction as sd

ROOM = np.array([5.0, 4.0, 2.7])
#: Доля громкости, что остаётся после стены: эхо стихает примерно за 0,45 с, как в жилой комнате.
WALL_KEEPS = 0.88
SECONDS = 2.0


def response(source, ears):
    """Отклик комнаты у каждого микрофона: прямой приход и отражения от стен, пола и потолка."""
    turns = np.arange(-3, 4)
    order = np.stack(np.meshgrid(turns, turns, turns, [0, 1], [0, 1], [0, 1], indexing="ij"), -1).reshape(-1, 6)
    shifts, flips = order[:, :3], order[:, 3:]
    images = (1 - 2 * flips) * source + 2 * shifts * ROOM
    gains = WALL_KEEPS ** (np.abs(shifts - flips) + np.abs(shifts)).sum(axis=1)
    size = 4096
    turnover = -2j * math.pi * np.fft.rfftfreq(size, 1 / sd.RATE) / sd.SOUND_M_S
    out = []
    for ear in ears:
        path = np.linalg.norm(images - ear, axis=1)
        near = path < 30.0
        spectrum = (gains[near] / path[near]) @ np.exp(np.outer(path[near], turnover))
        out.append(np.fft.irfft(spectrum, size))
    return np.array(out)


def heard_in_room(source, stop, yaw, dry):
    """Четыре микрофона платы, стоящей в ``stop`` и повёрнутой на ``yaw``: ``[отсчёты, 4]``."""
    turn = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    ears = [np.append(np.array(stop) + turn @ np.array(place), 0.55) for place in sd.MICROPHONES]
    room = response(np.array(source), ears)
    size = len(dry) + room.shape[1]
    wet = np.fft.irfft(np.fft.rfft(dry, size) * np.fft.rfft(room, size), size)[:, : len(dry)]
    return wet.T


def drops(chance):
    """Капли: короткий щелчок и булькнувший пузырёк, дважды в секунду."""
    out = np.zeros(int(SECONDS * sd.RATE))
    when = np.arange(1600) / sd.RATE
    for begin in range(2000, len(out) - 1600, 8000):
        out[begin : begin + 1600] += np.sin(2 * math.pi * 1800 * when) * np.exp(-when / 0.01)
        out[begin : begin + 1600] += chance.normal(0, 1, 1600) * np.exp(-when / 0.001)
    return out


def lidar(chance, seconds, loud, clicks=0.0):
    """Собственный шум: лидар в 17 см от середины платы, слышен всеми микрофонами почти одинаково; ``clicks`` - ещё и щёлкает."""
    samples = int(seconds * sd.RATE)
    beat = np.exp(-(np.arange(samples) % 1100) / 60.0)  # щелчок в четыре миллисекунды, пятнадцать раз в секунду
    spectrum = np.fft.rfft(chance.normal(0, 1, samples) * (1.0 + clicks * beat))
    freqs = np.fft.rfftfreq(samples, 1 / sd.RATE)
    away = [math.dist((0.17, 0.0), place) for place in sd.MICROPHONES]
    ears = [np.fft.irfft(spectrum * np.exp(-2j * math.pi * freqs * path / sd.SOUND_M_S) / path, samples) for path in away]
    ears = np.array(ears).T / np.std(ears) + chance.normal(0, 0.1, (samples, 4))  # и чуть своего у каждого микрофона
    return ears * loud


def off_deg(got, source, stop, yaw):
    want = math.degrees(math.atan2(source[1] - stop[1], source[0] - stop[0]) - yaw)
    return abs((got.angle_deg - want + 180) % 360 - 180)


@pytest.mark.parametrize("stop, yaw", [((1.0, 1.0), 0.0), ((4.2, 1.1), 1.0), ((2.6, 3.4), -2.0)])
def test_dripping_in_an_echoing_room_is_heard_from_its_side(stop, yaw):
    chance = np.random.default_rng(1)
    source = (3.1, 2.2, 0.9)
    clip = heard_in_room(source, stop, yaw, drops(chance))
    clip = clip / np.abs(clip).max() + chance.normal(0, 0.003, clip.shape)
    got = sd.heard((clip * 16000).astype(np.int16))
    assert off_deg(got, source, stop, yaw) <= 6.0
    assert got.sure > 0.5
    assert got.angles.sum() == pytest.approx(1.0)


def test_tap_water_is_heard_over_the_robots_own_lidar():
    chance = np.random.default_rng(2)
    source, stop, yaw = (0.4, 3.6, 0.8), (3.0, 1.4), 0.7
    water = heard_in_room(source, stop, yaw, chance.normal(0, 1, int(SECONDS * sd.RATE)))
    water = water / water.std() * 0.03  # не громче самого лидара
    own = sd.own_noise(lidar(chance, 10.0, loud=0.03))
    clip = water + lidar(chance, SECONDS, loud=0.03)
    assert off_deg(sd.heard(clip, own), source, stop, yaw) <= 10.0


def test_alone_in_silence_the_robot_points_nowhere_and_not_at_itself():
    chance = np.random.default_rng(3)
    own = sd.own_noise(lidar(chance, 10.0, loud=0.03))
    # лидар за день стал чуть громче - это всё ещё он сам
    got = sd.heard(lidar(chance, SECONDS, loud=0.032), own)
    assert got.angles.max() * sd.ANGLES < 2.0


@pytest.fixture(scope="module")
def clicking():
    """Шум робота, у которого лидар щёлкает: так он и звучит на самом деле (запись 02.01.2027)."""
    return sd.own_noise(lidar(np.random.default_rng(5), 10.0, loud=0.03, clicks=12.0))


def test_its_own_clicks_are_not_someone_knocking(clicking):
    """На роботе ухо показывало на собственный лидар в 28 тихих отрезках из 48."""
    got = sd.heard(lidar(np.random.default_rng(6), SECONDS, loud=0.03, clicks=12.0), clicking)
    assert got.angles.max() * sd.ANGLES < 2.0


def test_dripping_is_heard_through_its_own_clicks(clicking):
    chance = np.random.default_rng(7)
    source, stop, yaw = (0.4, 3.6, 0.8), (3.0, 1.4), 0.7
    dripping = heard_in_room(source, stop, yaw, drops(chance))
    clip = 0.3 * dripping / np.abs(dripping).max() + lidar(chance, SECONDS, loud=0.03, clicks=12.0)
    got = sd.heard(clip, clicking)
    assert off_deg(got, source, stop, yaw) <= 10.0 and got.sure > 0.5


def test_loudness_is_a_weighted_and_counted_from_full_scale():
    when = np.arange(4 * sd.RATE) / sd.RATE
    kilohertz = np.repeat(np.sin(2 * math.pi * 1000 * when)[:, None], 4, axis=1)
    hum = np.repeat(np.sin(2 * math.pi * 100 * when)[:, None], 4, axis=1)
    assert sd.heard(kilohertz).level_dba == pytest.approx(-3.0, abs=0.1)
    assert sd.heard(hum).level_dba == pytest.approx(-3.0 - 19.1, abs=0.3)
    assert sd.heard((kilohertz * 3276.8).astype(np.int16)).level_dba == pytest.approx(-23.0, abs=0.1)


def test_only_four_raw_microphones_and_not_a_scrap_of_sound():
    with pytest.raises(ValueError, match="четырёх микрофонов"):
        sd.heard(np.zeros((16000, 6), np.int16))
    with pytest.raises(ValueError, match="короче"):
        sd.heard(np.zeros((500, 4), np.int16))
