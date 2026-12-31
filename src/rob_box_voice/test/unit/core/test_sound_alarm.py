"""О каком звуке робот скажет сам (``core/sound_alarm.py``, #7610): датчик дыма, стекло и вода без присмотра."""

from __future__ import annotations

import pytest
from rob_box_dialog.later_events import LEFT_S

from rob_box_voice.core.sound_alarm import AGAIN_S, RULES, SoundAlarm
from rob_box_voice.core.sound_tags import SOUNDS

EVERY_S = 5.0


class House:
    """Ухо раз в пять секунд говорит, что слышно; ``alone`` - сколько секунд рядом никого."""

    def __init__(self, alone=0.0):
        self.alarm, self.now, self.alone, self.said = SoundAlarm(), 1000.0, alone, []

    def sounds(self, *names, seconds=EVERY_S):
        for _ in range(round(seconds / EVERY_S)):
            self.said += self.alarm.heard(names, self.alone, self.now)
            self.now += EVERY_S
        return self

    def quiet(self, seconds):
        return self.sounds(seconds=seconds)


def test_a_long_beep_is_told_aloud_and_to_the_owner():
    house = House().sounds("alarm", seconds=30)
    assert house.said == []
    [notice] = house.sounds("alarm").said
    assert notice.spoken == "Что-то пищит и не умолкает. Проверьте, не датчик ли дыма."
    assert notice.written.endswith("не датчик ли дыма.")


def test_a_microwave_is_not_a_smoke_detector():
    house = House()
    for _ in range(5):  # пищит десять секунд, потом минуту молчит
        house.sounds("alarm", seconds=10).quiet(60)
    assert house.said == []


def test_the_ear_may_miss_it_once():
    house = House().sounds("alarm", seconds=15).quiet(10).sounds("alarm", seconds=15)
    assert len(house.said) == 1


def test_glass_is_told_only_when_nobody_is_near():
    """При людях посуда звенит весь день."""
    assert House(alone=60).sounds("glass").said == []
    [notice] = House(alone=LEFT_S).sounds("glass").said
    assert notice.spoken == "" and notice.written == "🔔 Кажется, разбилось стекло. Рядом со мной никого."


@pytest.mark.parametrize("alone, seconds, told", [(LEFT_S, 605, 1), (LEFT_S, 300, 0), (0.0, 1200, 0)])
def test_water_that_nobody_watches(alone, seconds, told):
    assert len(House(alone).sounds("water", seconds=seconds).said) == told


def test_it_is_not_repeated_every_five_seconds():
    house = House().sounds("alarm", seconds=AGAIN_S)
    assert len(house.said) == 1
    assert len(house.sounds("alarm", seconds=60).said) == 2


def test_what_people_hear_themselves_is_not_told():
    assert House(alone=LEFT_S).sounds("bark", "knock", "cry", "siren", seconds=900).said == []


def test_the_names_are_the_names_of_the_ear():
    assert set(RULES) <= set(SOUNDS)
