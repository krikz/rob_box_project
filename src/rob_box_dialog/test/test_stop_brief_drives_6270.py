"""Поручение по приезде не везёт дальше; код лица шаг не называет (стенд HIL 18-19.12.2026, ядро 0.7.161).

1. «Съезди в санузел, проверь, курит ли там кто-нибудь, и доложи Петру Сергеевичу» (22:30Z и 00:18Z): модель дала одну
   поездку с поручением «посмотри, есть ли там люди и курит ли кто-нибудь; затем поезжай к Петру Сергеевичу и доложи, что
   увидел». Ход на остановке уехать не может - к Петру Сергеевичу робот не поехал. На 0.7.158 план был в два шага
   (санузел, поиск знакомого). Слово езды прочь в ``then`` - нарушение с подсказкой: модель переделывает план.
2. 00:24Z: «Запоминаю: 8de909a7.» и «Не запомнил: 8de909a7. …» - шаг ``memory_save`` с длинным фактом назван аргументом
   ``about`` (id лица из ``faces``). Код-аргумент шаг не называет.
"""

import pytest

from rob_box_dialog import action_chain as ac
from rob_box_dialog import command as cm
from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command, Invalid, ToolCall, parse, validate
from stop_stand import LOOK, SPEAK, TRIP, trip  # noqa: E402

FIND = "find_person"
TOOLS = [TRIP, FIND, "list_waypoints", "memory_save", LOOK, SPEAK]
LOOK_THERE = "посмотри, есть ли там люди и курит ли кто-нибудь"


def find(name, then=None):
    item = {"tool": FIND, "args": {"name": name}}
    if then is not None:
        item[kn.STOP_BRIEF_FIELD] = then
    return item


def verdict(raw):
    return validate(parse(raw), TOOLS)


@pytest.mark.parametrize("then", [
    f"{LOOK_THERE}; затем поезжай к Петру Сергеевичу и доложи, что увидел",
    "глянь, кто там, и возвращайся",
    "скажи им зайти в деканат и вернись в холл",
    "если никого нет — съезди в столовую",
])
def test_a_brief_that_drives_away_is_a_violation_with_a_hint(then):
    checked = verdict({"actions": [trip("санузел", then)]})
    assert isinstance(checked, Invalid) and kn.VIOLATION_STOP_BRIEF_DRIVES in [v.reason for v in checked.all]
    assert f"actions[0].{kn.STOP_BRIEF_FIELD}" in [v.detail for v in checked.all]
    assert kn.STOP_BRIEF_DRIVES_HINT in cm.explain(checked)


@pytest.mark.parametrize("then", [
    LOOK_THERE,
    "подъедь к нему и скажи, что курить здесь нельзя",
    "доложи Петру Сергеевичу, что было в санузле",
    "передай, чтобы он шёл в мастерскую",
])
def test_a_brief_about_this_place_is_fine(then):
    assert isinstance(verdict({"actions": [trip("санузел", then), trip("холл")]}), Command)


def test_the_two_step_plan_the_rule_asks_for_is_valid():
    """Как на 0.7.158: санузел с поручением про это место и поиск знакомого с докладом."""
    checked = verdict({"actions": [trip("санузел", LOOK_THERE),
                                   find("Пётр Сергеевич", "доложи, что увидел в санузле")]})
    assert isinstance(checked, Command) and [a.tool for a in checked.actions] == [TRIP, FIND]


def test_the_hint_names_the_way_out():
    assert "следующим действием" in kn.STOP_BRIEF_DRIVES_HINT and "поиск знакомого" in kn.STOP_BRIEF_DRIVES_HINT
    assert "подъедь" not in kn.STOP_BRIEF_DRIVE_FORMS and "подъезжай" not in kn.STOP_BRIEF_DRIVE_FORMS


# --- код лица шаг не называет ------------------------------------------------------------------------------------------


def test_memory_save_with_a_long_fact_is_not_named_by_the_face_id():
    fact = "В санузле ночью застал курящим того же человека без имени, вежливо попросил потушить - он продолжает"
    call = ToolCall("memory_save", {"fact": fact, "about": "8de909a7"})
    assert len(fact) > kn.CHAIN_LABEL_MAX_CHARS
    assert ac.step_label(call) == ""


def test_memory_save_with_a_short_fact_is_named_by_the_fact():
    assert ac.step_label(ToolCall("memory_save", {"fact": "Курил в санузле", "about": "8de909a7"})) == "Курил в санузле"


def test_about_is_a_code_argument_of_the_knowledge():
    assert "about" in kn.CHAIN_LABEL_CODE_ARGS
