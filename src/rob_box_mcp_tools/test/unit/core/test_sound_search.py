"""Ход поиска звука: что ищем, где микрофоны, куда отъехать ещё и какими словами сказать, что нашёл."""

from __future__ import annotations

import math

import pytest

from rob_box_mcp_tools.core import sound_search
from rob_box_mcp_tools.core.board_turn import Turn
from rob_box_mcp_tools.core.sound_floor import Floor
from rob_box_mcp_tools.core.sound_place import Place
from rob_box_nav_common import map_layer_status
from rob_box_nav_common.heard_status import HeardStatus

from ...test_board_turn import beam
from .test_sound_floor import BODY, grid_of

EVEN = (1.0 / 180,) * 180


def status(angles=EVEN, sounds=()):
    return HeardStatus(100.0, 4.0, -60.0, True, tuple(angles), tuple(sounds))


@pytest.mark.parametrize(("asked", "heard", "sure", "maybe"), [
    ("писк", status(beam(1.0), ["alarm"]), True, False),
    ("писк", status(beam(1.0), ["bark"]), False, False),
    ("звонок", status(beam(1.0), ["phone"]), True, False),
    ("писк", status(beam(1.0)), False, True),
    ("писк", status(EVEN, ["alarm"]), False, False),
    ("гул", status(beam(1.0), ["bark"]), True, True),
    ("", status(beam(1.0)), True, True),
    ("", status(beam(1.0, sure=0.3)), False, True),
    ("", status(), False, False),
])
def test_the_sound_that_was_asked_for_is_told_from_others(asked, heard, sure, maybe):
    wanted = sound_search.Wanted(asked)
    assert (wanted.is_in(heard), wanted.may_be_in(heard)) == (sure, maybe)


def test_nobody_said_what_to_look_for_and_it_looks_for_what_it_heard():
    wanted = sound_search.Wanted("")
    assert wanted.word == "звук"
    wanted.learn(status(beam(1.0), ["water"]))
    wanted.learn(status(beam(1.0), ["bark"]))
    assert wanted.word == "вода" and not wanted.is_in(status(beam(1.0), ["bark"]))
    asked = sound_search.Wanted("гул")
    asked.learn(status(beam(1.0), ["knock"]))
    assert asked.word == "гул" and asked.is_in(status(beam(1.0))), "имени у гула нет - верим любому звуку с одной стороны"


def test_a_sound_the_ear_cannot_name_is_not_waited_for_by_name_again():
    wanted = sound_search.Wanted("писк")
    wanted.learn(status(beam(1.0)))
    assert wanted.word == "писк" and wanted.is_in(status(beam(1.0))), "за всю остановку не узнал - дальше верим стороне"
    named = sound_search.Wanted("писк")
    named.learn(status(beam(1.0), ["alarm"]))
    named.learn(status(beam(1.0)))
    assert not named.is_in(status(beam(1.0))), "раз узнавал - узнает и ещё"


@pytest.mark.parametrize("turn", [Turn(math.radians(73.0)), Turn(math.radians(-140.0), mirrored=True)])
def test_the_side_of_the_board_becomes_a_place_on_the_map(turn):
    """Плата повёрнута как угодно, робот тоже: источник там, где он есть."""
    source = (7.0, 1.2)
    search = sound_search.Search(Floor.around(grid_of(), (6.5, 2.5), BODY), (6.5, 3.5))
    for x, y, theta in ((6.5, 3.5, 2.0), (8.0, 2.5, -1.0), (6.0, 1.5, 0.3)):
        forward, left = sound_search.MICROPHONES
        ear_x = x + math.cos(theta) * forward - math.sin(theta) * left
        ear_y = y + math.sin(theta) * forward + math.cos(theta) * left
        side = math.atan2(source[1] - ear_y, source[0] - ear_x) - theta - turn.yaw
        place = search.hear(x, y, theta, status(beam(-side if turn.mirrored else side)), turn)
    assert math.dist((place.x, place.y), source) < 0.2
    assert place.found and search.place() == place and search.stops == 3
    assert sound_search.beside(place, (7.5, 2.0)) and not sound_search.beside(place, (6.5, 3.5))
    item = search.as_item(place)
    assert (item["x"], item["y"]) == (place.x, place.y) and len(item["seen_from"]) == 3


def test_it_never_listens_twice_at_one_place():
    search = sound_search.Search(Floor.around(grid_of(), (2.5, 2.5), BODY), (2.5, 2.5))
    search.hear(2.5, 2.5, 0.0, status(beam(0.0)), Turn(0.0))
    offered = [(2.5, 2.5), *search.ahead((2.5, 2.5))]
    assert len(offered) > 4
    assert min(math.dist(a, b) for a in offered for b in offered if a != b) >= sound_search.APART_M
    assert not list(search.ahead((2.5, 2.5))), "куда послали, туда второй раз не посылаем"
    assert not sound_search.converged(search.place()), "с одного места точки нет"


def an_item(class_name, x, y, state=map_layer_status.CONFIRMED):
    return {"class_name": class_name, "x": x, "y": y, "state": state}


@pytest.mark.parametrize(("items", "points", "where"), [
    ([an_item("refrigerator", 1.5, 1.0), an_item("couch", 1.9, 1.0)], [("кухня", 2.0, 2.0)], "рядом холодильник, у точки «кухня»"),
    ([an_item("refrigerator", 1.5, 1.0, map_layer_status.GONE)], [("кухня", 2.0, 2.0), ("холл", 9.0, 9.0)], "у точки «кухня»"),
    ([an_item("couch", 1.0, 1.9)], [], "рядом диван"),
    ([an_item("couch", 3.0, 3.0)], [("холл", 9.0, 9.0)], ""),
])
def test_where_it_is_is_told_by_things_around(items, points, where):
    marks = [{"name": name, "x": x, "y": y} for name, x, y in points]
    assert sound_search.where_words((1.0, 1.0), items, marks) == where


@pytest.mark.parametrize(("radius_m", "stops", "where", "came", "said"), [
    (0.3, 3, "рядом диван", True, "Нашёл: писк - рядом диван"),
    (0.3, 2, "", False, "Нашёл: писк. Ближе не подъехать"),
    (1.2, 8, "у точки «кухня»", True, "Похоже, где-то здесь: писк - у точки «кухня»"),
    (3.0, 8, "у точки «спальня»", False, "Слышу писк где-то у точки «спальня», точнее не разобрал"),
    (3.0, 8, "", False, "Слышу писк, а откуда - не разобрал"),
    (9.0, 8, "у точки «спальня»", False, "Слышу писк, а откуда - не разобрал"),
    (0.3, 1, "рядом диван", False, "Слышу писк, а откуда - не разобрал"),
])
def test_told_as_sure_as_it_is(radius_m, stops, where, came, said):
    assert sound_search.told("писк", where, Place(1.0, 1.0, radius_m, stops), came) == said
