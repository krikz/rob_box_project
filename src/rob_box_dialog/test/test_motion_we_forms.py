"""«Мы»-формы глаголов езды открывают поездку: «поедем в столовую», «съезжаем на холл», «идём в зал».

Живой робот 15.12.2026 15:54Z (журнал voice-assistant): «все робот съезжаем на хол» - срез без тулов поездки, модель
ответила «Хол, принято! Но маршруты мне сейчас недоступны». С 0.7.134 реплика без глагола движения получает поездку
предложением - робот переспросил бы «Поехать: холл?», хотя его уже позвали ехать. Формы - точные
(``MOTION_VERB_FORMS``): «пошли», «погнали» - и «пошли фото», и «погнали играть», их нет.
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.session import SessionSnapshot
from rob_box_dialog.tools_view import available_tools, groups_for, motion_named, motion_refusal

#: Реплика робота дословно и её соседи: «мы»-формы, вопрос-просьба, «уезжай».
SAID = [
    "все робот съезжаем на хол",
    "робот поедем в столовую",
    "робот, поедемте в деканат",
    "робот поедешь в холл?",
    "робот идём в зал",
    "робот идем на кухню",
    "идёмте к лестнице",
    "давай прокатимся до холла",
    "можешь прокатиться по коридору",
    "отправляемся в аудиторию 101",
    "выдвигаемся в столовую",
    "выдвигайся к вахте",
    "уезжай отсюда",
    "уедь к лестнице",
]
#: Чужие слова с теми же буквами и «пошли»/«погнали» не о езде: поездку не открывают.
NOT_ASKED = [
    "пошли маме фото",
    "погнали играть в города",
    "кто-то идёт по коридору",
    "поедание мороженого",
    "он уедет завтра",
]


def _snap():
    return SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=OWNERS)


def _names(text):
    return {t.name for t in available_tools(_snap(), text=text)}


@pytest.mark.parametrize("text", SAID)
def test_we_form_opens_the_trip(text):
    assert motion_named(text)
    assert kn.MOTION_GROUP in groups_for(_snap(), text)
    assert {"navigate_to_waypoint", "move_direction", "list_waypoints"} <= _names(text)
    assert motion_refusal("navigate_to_waypoint", text) is None


@pytest.mark.parametrize("text", NOT_ASKED)
def test_other_words_do_not_open_the_trip(text):
    assert not motion_named(text)
    assert not set(kn.MOTION_TOOLS) & _names(text)
