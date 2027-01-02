"""Формат темы /audio/heard: туда и обратно, чужое и битое - мимо."""

import json

from rob_box_nav_common import heard_status
from rob_box_nav_common.heard_status import HeardStatus

STATUS = HeardStatus(
    ended=1797957123.512,
    seconds=4.0,
    level_dba=-61.23,
    own_known=True,
    angles=(0.25, 0.5, 0.25),
    sounds=("bark", "water"),
    own_dba=-55.41,
)


def test_there_and_back():
    text = heard_status.payload(STATUS)
    assert heard_status.parse(text) == STATUS._replace(level_dba=-61.2, own_dba=-55.4)
    new_here = STATUS._replace(level_dba=-61.2, own_known=False, own_dba=None)
    assert heard_status.parse(heard_status.payload(new_here)) == new_here, "себя ещё не узнал"


def test_the_sound_itself_never_leaves_the_robot():
    body = json.loads(heard_status.payload(STATUS))
    assert set(body) == {"v", "t", "s", "dba", "own", "own_dba", "angles", "sounds"}


def test_foreign_and_broken_messages_are_nothing():
    good = json.loads(heard_status.payload(STATUS))
    for bad in ({**good, "v": 2}, {**good, "dba": None}, {**good, "angles": []}, {**good, "dba": float("nan")}, {**good, "own_dba": "тихо"}, [1], {}):
        assert heard_status.parse(json.dumps(bad)) is None, bad
    assert heard_status.parse("не JSON") is None
    assert heard_status.parse(None) is None
