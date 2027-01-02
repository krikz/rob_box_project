"""Формат темы /audio/sound_event: туда и обратно, чужое и битое - мимо."""

import json

from rob_box_nav_common import sound_event
from rob_box_nav_common.sound_event import SoundEvent

GLASS = SoundEvent(ended=1797957123.512, name="glass", sure=0.78)


def test_there_and_back():
    assert sound_event.parse(sound_event.payload(GLASS)) == GLASS


def test_foreign_and_broken_messages_are_nothing():
    good = json.loads(sound_event.payload(GLASS))
    for bad in ({**good, "v": 2}, {**good, "sure": None}, {**good, "t": float("nan")}, [1], {}):
        assert sound_event.parse(json.dumps(bad)) is None, bad
    assert sound_event.parse("не JSON") is None
    assert sound_event.parse(None) is None
