"""Доклад знакомому - отдельным шагом к нему (rob_box_project#6159, ядро 0.7.149).

Стенд HIL 18.12.2026 11:49Z, генеральная проверка сборки №72 (ядро 0.7.147, `vector`): «Роббокс, съезди в санузел,
проверь, курит ли там кто-нибудь, и доложи Петру Сергеевичу.» План модели - один шаг: санузел с поручением по приезде
«…если кто-то курит, запомни это и …». В санузле - observe, замечание, memory_save, итог вереницы «»: доклада Петру
Сергеевичу не было, ход остановки ехать не может. В 10:46Z та же фраза дала два шага. Слово владельца 11:56Z: «так и не
смог сам по запросу составить план целиком».

Теперь адресата доклада код знает по словам человека: команда с поездкой без шага к нему после последней поездки
возвращается модели с подсказкой один раз, второй раз - идёт как есть.

LLM нет: ответы модели - заготовки (``stop_stand``). Поиск знакомого у робота открыт (#6157), в каталоге пакета скрыт -
здесь он видим (``find_visible``).
"""

import asyncio
from types import SimpleNamespace

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import report_step, tools_view
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import HINTS, parse
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, settle
from stop_stand import TRIP, Ports, engine_for, words  # noqa: E402

FIND = kn.FIND_TOOL
BOSS = "Пётр Сергеевич"
PEOPLE = (BOSS, "Маша", "Фёдор Иванович", "Кирилл")
HEARD = "Роббокс, съезди в санузел, проверь, курит ли там кто-нибудь, и доложи Петру Сергеевичу."
BRIEF = "Посмотри камерой, есть ли кто в санузле; если кто-то курит, запомни это и доложи Петру Сергеевичу"
REPORT = "доложи, курил ли кто в санузле"
ONE_STEP = parse({"actions": [{"tool": TRIP, "args": {"waypoint": "санузел"}, kn.STOP_BRIEF_FIELD: BRIEF}]})
TWO_STEPS = parse({"actions": [
    {"tool": TRIP, "args": {"waypoint": "санузел"}, kn.STOP_BRIEF_FIELD: "посмотри камерой, курит ли кто"},
    {"tool": FIND, "args": {"name": BOSS}, kn.STOP_BRIEF_FIELD: REPORT},
]})
SNAP = SimpleNamespace(agent="personality", owners=OWNERS)


@pytest.fixture(autouse=True)
def find_visible(monkeypatch):
    """Поиск знакомого в срезе голоса, как у робота после открытия (#6157); в каталоге пакета он скрыт."""
    tools_for = tools_view.tools_for
    monkeypatch.setattr(tools_view, "tools_for", lambda spec, owners=None: (*tools_for(spec, owners), FIND))


@pytest.fixture(autouse=True)
def _short_reply_windows(monkeypatch):
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


class Known(Ports):
    """Стенд остановок с реестром имён знакомых (порт ``people``: тема ``/perception/people/names``)."""

    def people(self):
        return PEOPLE


# -- кому доложить: имя знакомого сразу после слова доклада -----------------------------------------------------------


@pytest.mark.parametrize("text, expected", [
    (HEARD, (BOSS,)),
    ("сообщи об этом Маше", ("Маша",)),
    ("передайте Кириллу, что обед готов", ("Кирилл",)),
    ("доложи начальнику\nПётр Сергеевич", (BOSS,)),
    ("глянь, там ли Фёдор Иванович, и передай, чтобы он шёл сюда", ()),
    ("доложи начальнику", ()),
    ("съезди в санузел", ()),
    ("он уже доложил Петру Сергеевичу", ()),
], ids=["stand_1149", "about_it", "plural", "name_after_question", "name_before_word", "role", "no_report", "past"])
def test_addressees_are_known_names_right_after_the_report_word(text, expected):
    assert report_step.addressees(text, PEOPLE) == expected


def test_a_trip_without_a_step_to_the_addressee_misses_the_report():
    assert report_step.missing(HEARD, ONE_STEP.actions, PEOPLE, SNAP) == BOSS
    assert report_step.missing(HEARD, TWO_STEPS.actions, PEOPLE, SNAP) == ""


def test_the_step_to_the_addressee_counts_only_after_the_last_trip():
    before = parse({"actions": [{"tool": FIND, "args": {"name": BOSS}},
                                {"tool": TRIP, "args": {"waypoint": "санузел"}}]})
    assert report_step.missing(HEARD, before.actions, PEOPLE, SNAP) == BOSS


@pytest.mark.parametrize("text, actions, people", [
    (HEARD, parse({"actions": [{"tool": FIND, "args": {"name": BOSS}, kn.STOP_BRIEF_FIELD: REPORT}]}).actions, PEOPLE),
    (HEARD, ONE_STEP.actions, None),
    ("Роббокс, съезди в санузел", ONE_STEP.actions, PEOPLE),
], ids=["no_trip_elsewhere", "names_unknown", "no_report_asked"])
def test_nothing_to_judge(text, actions, people):
    assert report_step.missing(text, actions, people, SNAP) == ""


def test_without_the_search_there_is_no_step_to_ask_for(monkeypatch):
    monkeypatch.setattr(tools_view, "tools_for", lambda spec, owners=None: ())
    assert report_step.missing(HEARD, ONE_STEP.actions, PEOPLE, SNAP) == ""


def test_the_hint_names_the_search_and_its_brief():
    hint = HINTS[kn.VIOLATION_REPORT_STEP]
    assert FIND in hint and kn.STOP_BRIEF_FIELD in hint


# -- ход: один повтор с подсказкой, второй раз - как есть --------------------------------------------------------------


def _run(answers, ports_cls=Known):
    ports = ports_cls(answers)

    async def main():
        engine = engine_for(ports, Session("personality", owners=OWNERS))
        await engine.run(Addressed(HEARD, VOICE))
        await settle(engine)
        for _ in range(300):
            if not ports.answers:
                break
            await asyncio.sleep(0.005)
        await settle(engine)

    asyncio.run(main())
    return ports


def _asks(ports):
    return [row[1] for row in ports.log if row[0] == "ask"]


def test_stand_1149_one_step_plan_goes_back_once_and_the_report_becomes_a_step():
    ports = _run([Answer(ONE_STEP, "stub"), Answer(TWO_STEPS, "stub"), words("Здесь не курят, потушите, пожалуйста."),
                  words("Пётр Сергеевич, в санузле курили - я сделал замечание.")])
    asks = _asks(ports)
    assert kn.VIOLATION_REPORT_STEP in asks[1] and BOSS in asks[1]
    assert ("go", "санузел") in ports.log and ("go", FIND) in ports.log
    assert asks[-1] == kn.STOP_NOTE.format(place=BOSS, brief=REPORT)


def test_a_model_that_insists_still_drives_its_plan_without_not_understood():
    ports = _run([Answer(ONE_STEP, "stub"), Answer(ONE_STEP, "stub"), words("Здесь не курят.")])
    assert kn.VIOLATION_REPORT_STEP in _asks(ports)[1]
    assert ("go", "санузел") in ports.log and ("go", FIND) not in ports.log
    assert not any(row[0] == "say" and "Не понял" in row[1] for row in ports.log)


def test_without_the_names_of_known_people_the_plan_goes_as_is():
    ports = _run([Answer(ONE_STEP, "stub"), words("Здесь не курят.")], ports_cls=Ports)
    assert not any(kn.VIOLATION_REPORT_STEP in text for text in _asks(ports))
    assert ("go", "санузел") in ports.log
