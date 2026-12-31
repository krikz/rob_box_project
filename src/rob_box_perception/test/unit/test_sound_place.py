"""Точка на карте из нескольких остановок: сходится, не верит одному врущему углу, сама выбирает, куда отъехать."""

from __future__ import annotations

import math

import numpy as np
import pytest

from rob_box_perception.sound_place import SoundPlace, Stop, board_yaw

LOW, HIGH = (0.0, 0.0), (6.0, 4.5)
SOURCE = (4.6, 0.8)
PARTS = 180


def heard(stop, source=SOURCE, yaw=0.0, wide_deg=4.0, lie_deg=0.0):
    """Что ответил бы слух с этой остановки: горб на источнике и немного «не знаю» на всём круге."""
    turn = np.arange(PARTS) * 2 * math.pi / PARTS
    want = math.atan2(source[1] - stop[1], source[0] - stop[0]) - yaw + math.radians(lie_deg)
    share = np.exp((np.cos(turn - want) - 1) / math.radians(wide_deg) ** 2)
    return Stop(stop[0], stop[1], yaw, 0.95 * share / share.sum() + 0.05 / PARTS)


def test_one_stop_knows_the_side_but_not_the_place():
    search = SoundPlace(LOW, HIGH)
    search.add(heard((1.0, 1.0)))
    assert not search.place().found
    assert search.place().radius_m > 1.0


def test_two_stops_meet_at_the_source():
    search = SoundPlace(LOW, HIGH)
    for stop in ((1.0, 1.0), (4.0, 3.8)):
        search.add(heard(stop, yaw=0.7))
    place = search.place()
    assert place.found
    assert math.dist((place.x, place.y), SOURCE) < 0.25


def test_an_echo_from_the_wall_does_not_move_the_place():
    search = SoundPlace(LOW, HIGH)
    for stop, lie in (((1.0, 1.0), 0.0), ((4.0, 3.8), 0.0), ((2.0, 3.0), 110.0), ((3.0, 0.6), 0.0)):
        search.add(heard(stop, lie_deg=lie))
    place = search.place()
    assert math.dist((place.x, place.y), SOURCE) < 0.25


def test_the_next_stop_looks_at_the_guesses_from_the_side():
    """После первого угла все догадки лежат на одном луче: отъезжать надо вбок от него, а не вдоль."""
    search = SoundPlace(LOW, HIGH)
    here = (1.0, 0.8)
    search.add(heard(here))
    along, aside = (2.5, 0.8), (3.5, 2.6)
    assert search.next_stop(here, [along, aside]) == 1
    assert search.worth(*aside) > search.worth(*along)
    with pytest.raises(ValueError, match="некуда"):
        search.next_stop(here, [])


def test_the_source_is_looked_for_only_where_it_can_be():
    free = np.ones((60, 45), bool)
    free[:, :20] = False
    search = SoundPlace(LOW, HIGH, allowed=free)
    for stop in ((1.0, 1.0), (4.0, 3.8)):
        search.add(heard(stop))
    assert search.place().y > 2.0
    with pytest.raises(ValueError, match="сетка"):
        SoundPlace(LOW, HIGH, allowed=np.ones((3, 3), bool))


def test_the_robot_finds_out_itself_how_its_microphones_are_turned():
    board = math.radians(-73.0)
    tour = (
        ((1.0, 1.0), 0.0),
        ((4.0, 3.8), 1.3),
        ((2.0, 3.0), -2.1),
        ((3.0, 0.6), 2.8),
        ((5.4, 2.6), -0.6),
        ((0.6, 3.9), 0.4),
        ((3.2, 2.2), 1.9),
        ((5.5, 4.0), -1.4),
    )
    stops = []
    for place, robot in tour:
        real = heard(place, yaw=robot + board)
        stops.append(Stop(real.x, real.y, robot, real.angles))
    turn, times = board_yaw(stops, LOW, HIGH)
    assert math.degrees(turn) == pytest.approx(-73.0, abs=3.0)
    assert times > 100.0
