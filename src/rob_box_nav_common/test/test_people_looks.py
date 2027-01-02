"""Формат темы /perception/people_looks (#7610): туда и обратно, чужое и битое - мимо."""

import json
import math

import pytest

from rob_box_nav_common import people_looks
from rob_box_nav_common.people_looks import PersonLook

BOX = (640.0, 352.5, 210.25, 640.0)
LOOK = [math.sin(number) / 20.0 for number in range(512)]


def _direction(numbers):
    length = math.sqrt(sum(value * value for value in numbers))
    return [value / length for value in numbers]


def test_there_and_back_keeps_the_frame_the_box_and_the_direction():
    seen = people_looks.parse(people_looks.payload(1797957123.520113, [PersonLook(BOX, LOOK)]))
    ((box, look),) = seen.people
    assert (seen.stamp, box) == (1797957123.520113, BOX)
    assert sum(map(lambda a, b: a * b, _direction(look), _direction(LOOK))) > 0.9999


def test_an_empty_frame_is_a_message_too():
    assert people_looks.parse(people_looks.payload(5.0, [])) == people_looks.PeopleLooks(5.0, ())


def test_a_person_takes_less_than_a_kilobyte():
    assert len(people_looks.payload(1797957123.520113, [PersonLook(BOX, LOOK)])) < 1000


@pytest.mark.parametrize("look", [[0.0] * 512, [math.nan] * 512, []], ids=["zeros", "nan", "empty"])
def test_a_look_which_is_not_a_look_is_not_sent(look):
    with pytest.raises(ValueError):
        people_looks.payload(5.0, [PersonLook(BOX, look)])


def test_foreign_and_broken_messages_are_nothing():
    good = json.loads(people_looks.payload(5.0, [PersonLook(BOX, LOOK)]))
    (person,) = good["people"]
    for bad in (
        {**good, "v": 2},
        {**good, "stamp": None},
        {**good, "people": [{**person, "box": [1.0, 2.0]}]},
        {**good, "people": [{**person, "look": "не base64"}]},
        {**good, "people": [{"box": person["box"]}]},
        [1],
        {},
    ):
        assert people_looks.parse(json.dumps(bad)) is None, bad
    assert people_looks.parse("не JSON") is None
    assert people_looks.parse(None) is None
