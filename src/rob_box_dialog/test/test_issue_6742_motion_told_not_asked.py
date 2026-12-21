"""Рассказ о роботе - не команда ехать: «готов проехать метр», «развернулся» движение не открывают (rob_box_project#6742).

ТГ владельца 21.12.2026 12:38:31Z, набор №4 на полу мастерской: отчёт команде без обращения «Клод …» - «робот стоит на
страте готов проехать метр». В ТГ роботу адресовано всё, кроме обращения к агентам; неопределённая форма «проехать»
стояла в таблице глаголов движения и открыла ворота - deepseek позвал ``move_direction(вперёд, 1)``, робот поехал и
встал у преграды по сторожу. Неопределённая форма теперь просьба только под словом просьбы, с «бы» или головой реплики;
поворот - только формой просьбы.
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import SOURCE_TELEGRAM, Addressed, decide
from rob_box_dialog.backlog import Backlog, Heard
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.session import SessionSnapshot
from rob_box_dialog.tools_view import available_tools, motion_named, motion_refusal

#: Сообщение владельца в ТГ дословно (с его опечаткой «страте»).
LIVE = "робот стоит на страте готов проехать метр"
#: Рассказ о роботе с глаголом езды или поворота: ворота движения закрыты.
TOLD = [
    LIVE,
    "стоит на страте готов проехать метр",
    "робот готов проехать метр вперёд",
    "он может проехать метр и встать",
    "робот смог доехать до стены",
    "вчера он не захотел подойти к двери",
    "робот развернулся и уехал",
    "он сейчас повернётся налево",
    "робот повернул направо и встал",
    "повернув налево, робот упёрся в стену",
    "развёрнутый к стене робот молчит",
    "он готов повернуться на месте",
]
#: Просьбы неопределённой формой и поворотом: ворота открыты, как раньше.
ASKED = [
    "проехать метр вперёд",
    "пожалуйста, проехать метр вперёд",
    "можешь, пожалуйста, проехать метр",
    "надо бы доехать до стены",
    "съездить бы в столовую",
    "ты должен объехать все точки",
    "попробуй подъехать ко мне",
    "повернись налево",
    "развернись",
    "поверни направо",
    "развернёшься ко мне?",
    "давай развернёмся",
    "можешь повернуться направо",
    "повернись-ка к двери",
]
WAKES = ["робот", "робокс"]


def _snap():
    return SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=OWNERS)


def _motion_tools(text):
    return {t.name for t in available_tools(_snap(), text=text)} & set(kn.MOTION_TOOLS)


@pytest.mark.parametrize("text", TOLD)
def test_story_about_the_robot_does_not_open_motion(text):
    assert not motion_named(text)
    assert not _motion_tools(text)
    assert motion_refusal(kn.MOVE_DIRECTION_TOOL, text)


@pytest.mark.parametrize("text", ASKED)
def test_request_still_opens_motion(text):
    assert motion_named(text)
    assert kn.MOVE_DIRECTION_TOOL in _motion_tools(text)
    assert motion_refusal(kn.MOVE_DIRECTION_TOOL, text) is None


def test_live_telegram_message_reaches_the_turn_without_motion_tools():
    """Весь путь ТГ: сообщение адресовано роботу (в ТГ так всё, кроме «Клод …»), но тулов езды в срезе хода нет."""
    decision = decide(Heard(text=LIVE, t=100.0, source=SOURCE_TELEGRAM), Backlog(), WAKES)
    assert isinstance(decision, Addressed)
    assert not _motion_tools(decision.text)
    assert motion_refusal(kn.MOVE_DIRECTION_TOOL, decision.text)


def test_infinitives_are_exactly_the_infinitive_forms_of_the_table():
    """Неопределённые формы - подмножество таблицы движения, и все её формы на -ть/-ться/-йти в них есть («посети» -
    повелительное, его окончание -ти не берём)."""
    assert set(kn.MOTION_VERB_INFINITIVES) <= set(kn.MOTION_VERB_FORMS)
    endings = ("ть", "ться", "йти")
    assert {form for form in kn.MOTION_VERB_FORMS if form.endswith(endings)} == set(kn.MOTION_VERB_INFINITIVES)


@pytest.mark.parametrize("form", kn.MOTION_VERB_INFINITIVES)
def test_infinitive_is_a_request_only_when_governed(form):
    assert motion_named(f"можешь {form} к лестнице")
    assert motion_named(f"{form} к лестнице")
    assert not motion_named(f"робот готов {form} к лестнице")
