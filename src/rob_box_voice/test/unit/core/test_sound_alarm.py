"""О каком звуке робот скажет сам (``core/sound_alarm.py``, #7610): датчик дыма, стекло и вода без присмотра."""

from __future__ import annotations

import ast
import json
from pathlib import Path

import pytest
from rob_box_dialog.later_events import LEFT_S

from rob_box_voice.core import chirp
from rob_box_voice.core.sound_alarm import AGAIN_S, CALM_AGAIN_S, DAY, RULES, SoundAlarm
from rob_box_voice.core.sound_tags import SOUNDS

EVERY_S = 5.0
BOT = Path(__file__).resolve().parents[4] / "rob_box_telegram" / "rob_box_telegram" / "notice.py"


class House:
    """Ухо раз в пять секунд говорит, что слышно; ``alone`` - сколько секунд рядом никого, ``hour`` - который час."""

    def __init__(self, alone=0.0, hour=12):
        self.alarm, self.now, self.alone, self.hour, self.said = SoundAlarm(), 1000.0, alone, hour, []

    def sounds(self, *names, seconds=EVERY_S):
        for _ in range(round(seconds / EVERY_S)):
            self.said += self.alarm.heard(names, self.alone, self.now, self.hour)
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
    assert json.loads(notice.wire()) == {"text": notice.written, "sound": "alarm"}, "по имени звука бот ставит кнопку"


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


def test_a_battery_running_out_is_told_once_a_day():
    house = House()
    for _ in range(round(CALM_AGAIN_S / 600)):  # пикает весь день
        house.sounds("chirp").quiet(595)
    [notice] = house.said
    assert notice.spoken == "Что-то коротко пикает, раз за разом. Похоже, у датчика дыма садится батарейка."
    assert notice.written == f"🔋 {notice.spoken}" and notice.sound == "chirp"
    assert len(house.sounds("chirp").said) == 2


def test_a_battery_waits_for_the_morning():
    house = House(alone=LEFT_S, hour=3).sounds("chirp")
    assert house.said == []
    house.hour = DAY[0]
    [notice] = house.sounds("chirp").said
    assert notice.spoken == "", "рядом никого - говорить некому"
    assert notice.written.endswith("садится батарейка."), "что дома никого, здесь неважно"


def test_what_people_hear_themselves_is_not_told():
    assert House(alone=LEFT_S).sounds("bark", "knock", "cry", "siren", seconds=900).said == []


def test_the_names_are_the_names_of_the_ear():
    assert set(RULES) <= {*SOUNDS, chirp.NAME}


def test_the_bot_has_a_button_for_each_of_them():
    """Кнопку под сообщением ставит бот, по имени звука."""
    [offers] = [
        node.value for node in ast.parse(BOT.read_text(encoding="utf-8")).body
        if isinstance(node, ast.AnnAssign) and node.target.id == "OFFERS"
    ]
    assert {key.value for key in offers.keys} == set(RULES)
