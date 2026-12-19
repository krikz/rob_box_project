"""Доклад человеку в другом месте - поиском знакомого, а не подъездом (rob_box_project#6159, стенд HIL 17.12.2026).

23:08Z, ядро 0.7.133, мир «Перемена»: «Роббокс, съезди в санузел — там, кажется, курят. Разберись и доложи Петру
Сергеевичу.» Модель собрала маршрут: санузел с поручением «глянь, курит ли…» и вторым шагом ``approach_person`` к Петру
Сергеевичу с поручением доложить. В санузле всё прошло (``observe`` - «да» на 32-й с, замечание, запись в заметки
маршрута), а подъезд из санузла кончился «Не подъехал: Пётр Сергеевич. Пётр Сергеевич сейчас не в кадре.»: начальник в
холле, а подъезд видит только тех, кто в кадре, - поручение «доложи» пропало. Так модель учило и правило ``stop``
(«to their point or `approach_person` with their name»), а поиска знакомого в срезе не было: глагол «съезди» открывает
группу навигации, поиск - только слова «найди …».

Теперь слова доклада («доложи», «передай», «сообщи», «отчитайся») ставят поиск знакомого в срез перед группами; ехать
они не просят - без глагола движения поездка по-прежнему вопрос «Поехать: …?». Правило ``stop`` называет поиск;
подъезд по имени шагом после поездки в другое место при поиске в срезе - нарушение с подсказкой.

LLM нет: срез и валидатор - напрямую, маршрут - на стенде остановок (``stop_stand``). Поиск знакомого у робота открыт
(#6157), в каталоге пакета скрыт - здесь он видим (``find_visible``).
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import tools_view
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import HINTS, Command, Invalid, parse, validate
from rob_box_dialog.deadline import TurnDeadline
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.session import Session
from rob_box_dialog.tools_view import asked_trip_tools, available_tools, report_named
from rob_box_dialog.turn import Answer, _Turn, proposed_trips, settle
from stop_stand import TRIP, Ports, engine_for, without_continuation, words  # noqa: E402

FIND, APPROACH = kn.FIND_TOOL, kn.APPROACH_TOOL
HEARD = "Роббокс, съезди в санузел — там, кажется, курят. Разберись и доложи Петру Сергеевичу."
NO_VERB = "Роббокс, из санузла сигаретами тянет — разберись и доложи начальнику"
BRIEF = "глянь, курит ли там кто; если курит — вежливо скажи, что здесь не курят"
REPORT = "доложи Петру Сергеевичу, что было в санузле"
BOSS = "Пётр Сергеевич"
SLICE = [TRIP, "move_direction", "get_perception_context", APPROACH, FIND, "memory_save"]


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


def _names(text):
    snap = Session("personality", owners=OWNERS).snapshot
    return [tool.name for tool in available_tools(snap, None, "personality", text)]


def _route(second):
    return parse({"actions": [{"tool": TRIP, "args": {"waypoint": "санузел"}, kn.STOP_BRIEF_FIELD: BRIEF}, second]})


# -- слова доклада и срез ---------------------------------------------------------------------------------------------


@pytest.mark.parametrize("text, reported", [
    ("доложи Петру Сергеевичу", True),
    ("Роббокс, передай Маше, чтобы зашла", True),
    ("сообщи начальнику, что всё в порядке", True),
    ("отчитайся перед начальником", True),
    ("Роббокс, который час?", False),
    ("он уже доложил", False),
])
def test_words_of_a_report(text, reported):
    assert report_named(text) is reported


def test_with_a_motion_word_the_report_puts_the_search_into_the_full_slice():
    names = _names(HEARD)
    assert FIND in names and TRIP in names and APPROACH in names
    assert len(names) <= kn.TOOLS_VISIBLE_MAX


def test_without_a_motion_word_the_search_is_in_the_slice_but_the_trip_is_still_asked():
    assert FIND in _names(NO_VERB)
    assert asked_trip_tools(NO_VERB) == frozenset(), "ехать слова доклада не просят: «Поехать: …?»"
    assert asked_trip_tools("Роббокс, найди Петра Сергеевича") == {FIND}
    assert asked_trip_tools(HEARD) == set(kn.MOTION_TOOLS)


def test_a_trip_without_a_report_does_not_put_the_search():
    assert FIND not in _names("Роббокс, съезди в санузел")


def _offered(text):
    snap = Session("personality", owners=OWNERS).snapshot
    offered = available_tools(snap, None, "personality", text)
    return [tool.name for tool in proposed_trips(_Turn("t1", 0, text, VOICE, TurnDeadline(60.0)), offered, snap)]


def test_without_a_motion_word_the_trip_to_the_place_is_offered_beside_the_search():
    """Поиск по словам доклада доведёт до начальника, но не до санузла: поездка предложением остаётся (0.7.134)."""
    names = _offered(NO_VERB)
    assert FIND in names and names[-1] == kn.TRIP_OFFER_TOOL


def test_a_search_by_its_own_words_needs_no_offered_trip():
    assert kn.TRIP_OFFER_TOOL not in _offered("Роббокс, найди Петра Сергеевича и доложи ему")


# -- валидатор: подъезд по имени после поездки в другое место ---------------------------------------------------------


def test_a_named_drive_up_after_a_trip_elsewhere_is_a_violation_that_points_to_the_search():
    verdict = validate(_route({"tool": APPROACH, "args": {"name": BOSS}, kn.STOP_BRIEF_FIELD: REPORT}), SLICE)
    assert isinstance(verdict, Invalid) and verdict.reason == kn.VIOLATION_APPROACH_AWAY
    assert FIND in HINTS[kn.VIOLATION_APPROACH_AWAY] and APPROACH in HINTS[kn.VIOLATION_APPROACH_AWAY]


@pytest.mark.parametrize("raw, tools", [
    (_route({"tool": FIND, "args": {"name": BOSS}, kn.STOP_BRIEF_FIELD: REPORT}), SLICE),
    (_route({"tool": APPROACH, "args": {"name": BOSS}, kn.STOP_BRIEF_FIELD: REPORT}), [t for t in SLICE if t != FIND]),
    (_route({"tool": APPROACH, "args": {}, kn.STOP_BRIEF_FIELD: "поздоровайся"}), SLICE),
    (parse({"actions": [{"tool": APPROACH, "args": {"name": BOSS}}]}), SLICE),
    (parse({"actions": [{"tool": "move_direction", "args": {"direction": "налево"}},
                        {"tool": APPROACH, "args": {"name": "Маша"}}]}), SLICE),
], ids=["search", "no_search_in_slice", "no_name", "no_trip", "turn_is_not_elsewhere"])
def test_what_stays_valid(raw, tools):
    assert isinstance(validate(raw, tools), Command)


def test_the_stop_rule_sends_a_report_elsewhere_to_the_search_not_to_the_drive_up():
    [stop] = [rule for rule in kn.PROMPT_RULES if rule.key == "stop"]
    assert "finds a known person by name" in stop.text and "only someone in view" in stop.text
    assert f"`{FIND}" not in stop.text, "тул скрыт в каталоге пакета - правило называет его словами"


def test_the_search_needs_a_name_not_a_role():
    """Стенд HIL 18.12.2026 01:3xZ (ядро 0.7.137, `vector`): план «Поехать: санузел, потом начальник?» -
    ``find_person(name="начальник")`` → «Не знаю человека по имени начальник», доклада нет. Роль - не имя: имя из
    памяти или разговора, не знаешь - спроси до поездки."""
    [stop] = [rule for rule in kn.PROMPT_RULES if rule.key == "stop"]
    assert "not a role" in stop.text and "«начальник»" in stop.text and "ask who it is" in stop.text


def test_the_route_notebook_holds_only_what_has_happened():
    """Стенд HIL 18.12.2026 00:27Z (ядро 0.7.134): в санузле модель записала в заметки маршрута «… о курении доложено
    начальнику» - до доклада. Следующая остановка читает заметки и могла бы решить, что докладывать уже нечего."""
    [stop] = [rule for rule in kn.PROMPT_RULES if rule.key == "stop"]
    assert "only what has already happened" in stop.text and "«доложено»" in stop.text


# -- маршрут: поиск несёт поручение «доложи» до хода остановки ---------------------------------------------------------


def test_the_search_carries_the_report_to_its_stop_turn():
    plan = _route({"tool": FIND, "args": {"name": BOSS}, kn.STOP_BRIEF_FIELD: REPORT})
    ports = Ports([Answer(plan, "stub"), words("Здесь не курят, потушите, пожалуйста."),
                   words("Пётр Сергеевич, в санузле курили - я сделал замечание.")])

    async def main():
        engine = engine_for(ports, Session("personality", owners=OWNERS))
        await engine.run(Addressed(HEARD, VOICE))
        await settle(engine)
        for _ in range(200):
            if len([row for row in ports.log if row[0] == "ask"]) >= 3:
                break
            await asyncio.sleep(0.005)
        await settle(engine)

    asyncio.run(main())
    asks = [row[1] for row in without_continuation(ports.log) if row[0] == "ask"]
    assert ("go", "санузел") in ports.log and ("go", FIND) in ports.log
    assert asks[-1] == kn.STOP_NOTE.format(place=BOSS, brief=REPORT)
