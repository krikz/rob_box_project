"""Обход без ROS: порядок мест, курсы взглядов и слова доклада."""

import math

import pytest

from rob_box_mcp_tools.core import patrol

pytestmark = pytest.mark.unit


def a_room(name, *looks, missed=""):
    return patrol.Room(name, [(answers, f"photo-{index}") for index, answers in enumerate(looks)], missed)


def around(**answers):
    """Полный круг: везде одно и то же."""
    return [answers] * patrol.LOOKS


def test_the_circle_starts_where_the_robot_faces_and_has_no_gaps():
    turns = patrol.headings(math.pi)
    assert len(turns) == patrol.LOOKS and all(-math.pi <= turn <= math.pi for turn in turns)
    steps = [(after - before) % (2 * math.pi) for before, after in zip(turns, turns[1:])]
    assert steps == pytest.approx([math.radians(60)] * (patrol.LOOKS - 1))
    assert math.degrees(steps[0]) < 69.7, "поле зрения камеры: соседние кадры внахлёст"


def test_every_next_place_is_the_nearest_of_the_rest():
    points = [{"name": name, "x": x, "y": 0.0} for name, x in (("дальняя", 9.0), ("ближняя", 1.0), ("позади", -2.0))]
    assert [point["name"] for point in patrol.route(points, (0.0, 0.0))] == ["ближняя", "позади", "дальняя"]
    assert patrol.route([], (0.0, 0.0)) == []


@pytest.mark.parametrize("room, words", [
    (a_room("кухня", *around(window="yes", light="yes", water="no")), "открыто окно, горит свет"),
    (a_room("кухня", *around(window="no", light="no", water="yes")), "окна закрыты, на полу вода, свет выключен"),
    (a_room("коридор", *around(window="not_visible", light="no", water="no")), "окон не видно, свет выключен"),
    (a_room("ванная", *around(window="no", light="no", water="no")[:4]), "окна закрыты, свет выключен, осмотрел не всё"),
    (a_room("зал", missed=patrol.NOT_REACHED), "не доехал"),
    (a_room("зал"), "не разглядел"),
])
def test_a_room_in_words(room, words):
    assert room.words() == words


def test_one_look_is_enough_to_find_an_open_window():
    looks = around(window="no", light="no", water="not_visible")
    looks[4] = {"window": "yes", "light": "no", "water": "not_visible"}
    assert a_room("кухня", *looks).answer(patrol.WINDOW) == patrol.YES


def test_two_findings_on_one_photo_are_one_photo():
    dark = {"window": "no", "light": "no", "water": "no"}
    room = a_room("кухня", dark, {"window": "yes", "light": "yes", "water": "no"}, {"window": "yes", "light": "no", "water": "yes"})
    assert room.photos() == [("photo-1", "Кухня: открыто окно, горит свет."), ("photo-2", "Кухня: на полу вода.")]
    assert a_room("кухня", dark).photos() == []


def test_findings_first_and_same_rooms_together():
    clean = around(window="no", light="no", water="no")
    rooms = [a_room("спальня", *clean), a_room("кухня", *around(window="yes", light="yes", water="no")), a_room("зал", *clean),
             a_room("чердак", missed=patrol.NO_TIME)]
    assert patrol.report(rooms) == (
        "Кухня: открыто окно, горит свет. Спальня, зал: окна закрыты, свет выключен. Чердак: не успел."
    )


def test_unseen_floor_is_not_a_dry_one():
    blind = a_room("зал", *around(window="no", light="no", water="not_visible"))
    assert not patrol.floor_seen([blind])
    assert patrol.floor_seen([blind, a_room("кухня", *around(window="no", light="no", water="no"))])
    assert patrol.floor_seen([a_room("зал", missed=patrol.NOT_REACHED)])  # нигде не был - и говорить не о чем
    assert patrol.report([a_room("зал", missed=patrol.NOT_REACHED)]) == "Зал: не доехал."
