"""Живые глаголы движения открывают поездку: «съезди», «сгоняй», «сходи», «подойди», «объедь» (rob_box_project#5755).

Стенд этажа 14.12.2026 12:29:07Z, ядро 0.7.60: «Робот, съезди к лестнице, потом скажи привет» - срез ``tools(10)`` без
навигации, модель позвала ``navigate_to_waypoint`` вне среза, робот ответил «Ехать к лестнице мне сейчас нечем». Та же
реплика с «поезжай» минутой позже поехала. Причин две: глагола не было в таблице, а таблиц было две
(``MOTION_VERB_STEMS`` и основы группы ``navigation``) - «подъезжай» и «пройди» были глаголом движения, но группу не
открывали. Теперь таблица одна, опасные основы - точными формами.
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.session import SessionSnapshot
from rob_box_dialog.tools_view import available_tools, groups_for, motion_named, motion_refusal
from rob_box_dialog.words import has_form, has_word

#: Реплика стенда и слова владельца дословно (ролики 01.03 и 06.03.2026, TG 14.12.2026 12:38Z).
HEARD = [
    "Робот, съезди к лестнице, потом скажи привет",
    "Робот, едь на базу и когда приедешь, скажи бугагашеньки",
    "Робот, ты экскурсовод, и езди по каждой своей точке и рассказывай про неё какую-нибудь вымышленную историю",
    "Робот, ты коммивояжёр: объедь все точки и продай товары",
    "ты коммивояжёр и должен объехать все точки и продать товары",
    "ты гид и нужно поездить по точкам и придумать интересную историю про каждую точку",
]
#: Глаголы карточки и их соседи: повелительное, «давай …», неопределённая форма просьбы.
SAID = [
    "съезжай к лестнице", "сгоняй в столовую", "сходи к вахте", "сходите в деканат", "давай сходим в деканат на минуту",
    "доедь до лестницы", "доезжай до конца коридора", "отправляйся в аудиторию 101", "возвращайся на базу",
    "прокатись до холла", "подойди ко мне", "подойдите к двери", "заедь в столовую", "заезжай в аудиторию 201",
    "ступай в холл", "шагай к лестнице", "топай к вахте", "беги в столовую", "объезжай кабинеты по порядку",
    "объезди все аудитории", "обойди все кабинеты", "проедь до лестницы", "зайди в аудиторию 212",
    "выезжай из кабинета", "направляйся к выходу", "приходи в холл", "приди ко мне", "посети кафедру",
    "смотайся в столовую", "можешь съездить к лестнице", "надо доехать до столовой", "ты можешь подъехать ко мне",
    "попробуй проехать в холл", "пора вернуться на базу", "можешь подойти", "сможешь зайти в деканат",
    # стенд HIL 17.12.2026, сценарий «санузел — сигареты — начальник»
    "загляни в санузел", "можешь заглянуть в столовую", "загляните в деканат",
]
#: Те же основы в чужих словах и рассказ о езде: поездку не открывают.
NOT_ASKED = [
    "сходство между ними большое", "это не сходится", "съезд партии был вчера", "я вчера съездил в Москву",
    "расскажи, как ты ездишь", "кто-то идёт по коридору", "у нас сегодня посетитель", "он приходит по средам",
    "мы объездили весь город", "поезд ушёл", "какая у тебя скорость езды", "расскажи про объезд",
    "вид отсюда - заглядение", "он заглянул к нам вчера",
]
#: «Подъезжай», «пройди», «проезжай»: были глаголом движения, а группу навигации не открывали.
WAS_SPLIT = ["подъезжай ближе", "пройди вперёд", "проезжай дальше", "отъезжай назад", "подвинься влево"]


def _snap():
    return SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=OWNERS)


def _names(text):
    return {t.name for t in available_tools(_snap(), text=text)}


@pytest.mark.parametrize("text", HEARD + SAID + WAS_SPLIT)
def test_live_motion_verb_opens_the_trip(text):
    assert motion_named(text)
    assert kn.MOTION_GROUP in groups_for(_snap(), text)
    assert {"navigate_to_waypoint", "move_direction", "list_waypoints"} <= _names(text)
    assert motion_refusal("navigate_to_waypoint", text) is None


@pytest.mark.parametrize("text", NOT_ASKED)
def test_same_stem_in_another_word_does_not_open_the_trip(text):
    assert not motion_named(text)
    assert not set(kn.MOTION_TOOLS) & _names(text)
    assert motion_refusal("navigate_to_waypoint", text)


def test_place_named_like_another_group_still_gets_the_trip():
    """«Библиотека» на этаже - точка, а слово открывает и группу музыки (шесть схем): поездка в срезе остаётся."""
    names = _names("Робот, съезди в библиотеку")
    assert "navigate_to_waypoint" in names and len(names) <= kn.TOOLS_VISIBLE_MAX


def test_one_table_of_motion_verbs_opens_the_group():
    """Второго списка глаголов нет: группа навигации берёт основы и формы из таблицы движения."""
    group = kn.TOOL_GROUPS[kn.MOTION_GROUP]
    assert set(kn.MOTION_VERB_STEMS) <= set(group.stems) and set(kn.MOTION_TURN_STEMS) <= set(group.stems)
    assert group.forms == kn.MOTION_VERB_FORMS


@pytest.mark.parametrize("stem", kn.MOTION_VERB_STEMS)
def test_every_stem_of_the_table_opens_the_group_and_the_tools(stem):
    assert motion_named(stem) and kn.MOTION_GROUP in groups_for(_snap(), stem)
    assert set(kn.MOTION_TOOLS) & _names(stem)


@pytest.mark.parametrize("form", kn.MOTION_VERB_FORMS)
def test_every_exact_form_opens_the_group_and_the_tools(form):
    assert motion_named(form) and kn.MOTION_GROUP in groups_for(_snap(), form)
    assert set(kn.MOTION_TOOLS) & _names(form)


def test_exact_forms_are_not_stems_of_the_table():
    """Форма, которую уже ловит основа, в таблице форм лишняя; основа, что цепляет рассказ, должна быть формой."""
    assert not [form for form in kn.MOTION_VERB_FORMS if has_word(form, kn.MOTION_VERB_STEMS)]
    assert not has_form("сходство сходится съездил ездишь посетитель приходит", kn.MOTION_VERB_FORMS)
