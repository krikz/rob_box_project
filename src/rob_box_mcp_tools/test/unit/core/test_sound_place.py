"""Точка на карте из нескольких остановок: сходится, не верит одному врущему углу, сама выбирает, куда отъехать."""

from __future__ import annotations

import math

import numpy as np
import pytest

from rob_box_mcp_tools.core.sound_floor import CELL_M, Floor
from rob_box_mcp_tools.core.sound_place import SoundPlace, Stop, board_yaw

from .test_sound_floor import BODY, grid_of

LOW, HIGH = (0.0, 0.0), (6.0, 4.5)
SOURCE = (4.6, 0.8)
PARTS = 180
#: Комната без стен и мебели: отовсюду видно всё.
ROOM = Floor(LOW, np.ones([round(side / CELL_M) for side in HIGH], bool))


def heard(stop, source=SOURCE, yaw=0.0, wide_deg=4.0, lie_deg=0.0):
    """Что ответил бы слух с этой остановки: горб на источнике и немного «не знаю» на всём круге."""
    turn = np.arange(PARTS) * 2 * math.pi / PARTS
    want = math.atan2(source[1] - stop[1], source[0] - stop[0]) - yaw + math.radians(lie_deg)
    share = np.exp((np.cos(turn - want) - 1) / math.radians(wide_deg) ** 2)
    return Stop(stop[0], stop[1], yaw, 0.95 * share / share.sum() + 0.05 / PARTS)


def test_one_stop_knows_the_side_but_not_the_place():
    search = SoundPlace(ROOM)
    search.add(heard((1.0, 1.0)))
    assert not search.place().found
    assert search.place().radius_m > 1.0


def test_two_stops_meet_at_the_source():
    search = SoundPlace(ROOM)
    for stop in ((1.0, 1.0), (4.0, 3.8)):
        search.add(heard(stop, yaw=0.7))
    place = search.place()
    assert place.found
    assert math.dist((place.x, place.y), SOURCE) < 0.25


def test_an_echo_from_the_wall_does_not_move_the_place():
    search = SoundPlace(ROOM)
    for stop, lie in (((1.0, 1.0), 0.0), ((4.0, 3.8), 0.0), ((2.0, 3.0), 110.0), ((3.0, 0.6), 0.0)):
        search.add(heard(stop, lie_deg=lie))
    place = search.place()
    assert math.dist((place.x, place.y), SOURCE) < 0.25


def test_an_ear_that_is_sure_and_wrong_does_not_close_the_place():
    """Уверенный ответ уха - нули на остальных углах: один обман не должен вычеркнуть источник навсегда."""
    search = SoundPlace(ROOM)
    for stop, lie in (((1.0, 1.0), 0.0), ((2.0, 3.0), 110.0), ((4.0, 3.8), 0.0), ((3.0, 0.6), 0.0)):
        told = heard(stop, lie_deg=lie)
        search.add(Stop(told.x, told.y, told.yaw, np.where(told.angles > 0.01, told.angles, 0.0)))
    place = search.place()
    assert math.dist((place.x, place.y), SOURCE) < 0.25


def test_the_next_stop_looks_at_the_guesses_from_the_side():
    """После первого угла все догадки лежат на одном луче: отъезжать надо вбок от него, а не вдоль."""
    search = SoundPlace(ROOM)
    here = (1.0, 0.8)
    search.add(heard(here))
    assert search.next_stops(here, [(2.5, 0.8), (3.5, 2.6)]) == [1, 0]
    assert search.next_stops(here, []) == []


def test_a_sound_from_the_next_room_is_not_found_at_the_door():
    """Из этой комнаты звук соседней слышен от двери. Точка на двери не сходится: надо ехать туда."""
    floor = Floor.around(grid_of(), (2.5, 2.5), BODY)
    door, source = (4.75, 2.9), (7.6, 4.2)
    search = SoundPlace(floor)
    here = (3.5, 1.2)
    for stop in ((1.5, 1.5), here):
        search.add(heard(stop, source=door))
    assert not search.place().found and search.place().radius_m > 1.0
    best = floor.spots[search.next_stops(here, floor.spots)[0]]
    assert best[0] > 4.5, "дверь и всё, что за ней"
    for stop in ((6.5, 1.5), (6.0, 3.8), (8.5, 2.0)):
        search.add(heard(stop, source=source))
    place = search.place()
    assert place.found and math.dist((place.x, place.y), source) < 0.3


def test_a_place_with_no_way_to_it_is_not_offered():
    shut = Floor.around(grid_of("""
        ##########
        #...#....#
        #...#....#
        #...#....#
        ##########
    """), (1.2, 1.2), BODY)
    search = SoundPlace(shut)
    search.add(heard((1.2, 1.2), source=(3.5, 1.2)))
    assert [shut.spots[number][0] < 2.0 for number in search.next_stops((1.2, 1.2), shut.spots)].count(False) == 0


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
