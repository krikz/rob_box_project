"""Подъезд к знакомому, которого нет в кадре, - вопросом «Поискать?» (rob_box_project#6159; договорённость с vector
17.12.2026 23:39Z).

«Роббокс, подъедь к Петру Сергеевичу» - а он в холле: подъезд видит только тех, кто в кадре, и отказывает «не в
кадре». Раньше звучало «Пётр Сергеевич сейчас не в кадре.» - и всё: поиск знакомого глагол «подъедь» в срез не ставит.
Теперь, когда поиск у агента есть, код спрашивает «… Поискать?» (с последней встречей, если её дал тул) и ждёт ответа
окном предложения ``trip_ask``: «да» исполняет поиск кодом, «нет» - «Хорошо, не ищу.».

LLM нет: ответы модели - заготовки, владельцы тулов - заглушки стенда остановок (``stop_stand``), подъезд отказывает
«не в кадре» (:class:`Away`). Поиск знакомого у робота открыт (#6157), в каталоге пакета скрыт - здесь он виден
(``find_visible``).
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import search_offer, trip_ask
from rob_box_dialog.address import PERFORM_ANSWER, VOICE, Addressed
from rob_box_dialog.command import Command, ToolCall, parse
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.turn import TRIP_CONFIRMED, TRIP_DECLINED, Answer, settle
from stop_stand import Ports, engine_for  # noqa: E402

APPROACH, FIND = kn.APPROACH_TOOL, kn.FIND_TOOL
BOSS = "Пётр Сергеевич"
HEARD = "Роббокс, подъедь к Петру Сергеевичу"
SEEN = {kn.FIND_SEEN_WORDS_FIELD: "сегодня в 23:05", kn.FIND_SEEN_PLACE_FIELD: "холл"}
#: Литералы, а не сборка из каталога: ловят дрейф ``phrases/ru.yaml``.
ASKED = "Пётр Сергеевич сейчас не в кадре. Поискать?"
ASKED_SEEN = "Пётр Сергеевич сейчас не в кадре. Последний раз видел сегодня в 23:05. Поискать?"
ASKED_SEEN_AT = "Пётр Сергеевич сейчас не в кадре. Последний раз видел сегодня в 23:05 у точки холл. Поискать?"
NOT_IN_VIEW = "Пётр Сергеевич сейчас не в кадре."
DECLINED = "Хорошо, не ищу."


@pytest.fixture(autouse=True)
def find_visible(monkeypatch):
    """Поиск знакомого у агента, как у робота после открытия (#6157); в каталоге пакета он скрыт."""
    tools_for = search_offer.tools_for
    monkeypatch.setattr(search_offer, "tools_for", lambda spec, owners=None: (*tools_for(spec, owners), FIND))


def _snap():
    return Session("personality", owners=OWNERS).snapshot


def missed(name=BOSS, outcome=kn.APPROACH_NOT_IN_VIEW, status="rejected", **seen):
    data = {kn.NAV_OUTCOME_FIELD: outcome, **({kn.APPROACH_NAME_FIELD: name} if name else {}), **seen}
    return ActionResult("t1/0", 0, "personality", APPROACH, kn.TOOL_CLASSES[APPROACH], status, outcome, data)


def search():
    return Command(actions=(ToolCall(FIND, {kn.APPROACH_NAME_FIELD: BOSS}),))


def trip():
    return Command(actions=(ToolCall("navigate_to_waypoint", {"waypoint": "санузел"}),))


# -- когда спрашивает ------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("seen, phrase", [
    ({}, ASKED),
    ({kn.FIND_SEEN_WORDS_FIELD: "сегодня в 23:05"}, ASKED_SEEN),
    (SEEN, ASKED_SEEN_AT),
], ids=["plain", "seen", "seen_at"])
def test_a_named_drive_up_to_someone_out_of_view_asks_to_search(seen, phrase):
    said, cmd = search_offer.offered(_snap(), VOICE, [missed(**seen)])
    assert said == phrase
    [call] = cmd.actions
    assert call.tool == FIND and dict(call.args) == {kn.APPROACH_NAME_FIELD: BOSS}


@pytest.mark.parametrize("source, results", [
    (kn.STOP_SOURCE, [missed()]),
    (VOICE, [missed(), missed()]),
    (VOICE, [missed(name="")]),
    (VOICE, [missed(outcome=kn.APPROACH_NO_PERSON)]),
    (VOICE, [missed(status="done")]),
], ids=["stop_turn", "not_alone", "unnamed", "nobody_in_view", "done"])
def test_where_it_does_not_ask(source, results):
    assert search_offer.offered(_snap(), source, results) is None


def test_without_the_search_at_the_agent_it_does_not_ask(monkeypatch):
    monkeypatch.setattr(search_offer, "tools_for", lambda spec, owners=None: ())
    assert search_offer.offered(_snap(), VOICE, [missed()]) is None


# -- ответ на «Поискать?» --------------------------------------------------------------------------------------------


@pytest.mark.parametrize("text, verdict", [
    ("да", True), ("поищи", True), ("да, найди его", True), ("найди Петра Сергеевича", True), ("давай", True),
    ("нет", False), ("не надо", False),
    ("найди Максима", None), ("а который час", None),
])
def test_the_answer_to_the_search_offer(text, verdict):
    assert trip_ask.answer(text, search()) is verdict


def test_a_search_word_does_not_answer_a_trip_question():
    assert trip_ask.answer("найди", trip()) is None and trip_ask.answer("да", trip()) is True


def test_no_has_its_own_phrase_for_the_search():
    assert trip_ask.declined(search()) == kn.TRIP_ASK_DECLINED_SEARCH
    assert trip_ask.declined(trip()) == kn.TRIP_ASK_DECLINED


# -- ход: вопрос, «да» - поиск кодом -----------------------------------------------------------------------------------


class Away(Ports):
    """Подъезд отказывает «не в кадре» (с последней встречей ``seen``, если дана); остальное - как на стенде."""

    def __init__(self, answers, seen=None, **kwargs):
        super().__init__(answers, **kwargs)
        self.seen_fields = dict(seen or {})

    async def execute(self, actions, snapshot, turn_id):
        if not any(call.tool == APPROACH for call in actions):
            return await super().execute(actions, snapshot, turn_id)
        name = actions[0].args.get(kn.APPROACH_NAME_FIELD)
        self.log.append(("approach", name))
        data = {kn.NAV_OUTCOME_FIELD: kn.APPROACH_NOT_IN_VIEW, kn.APPROACH_NAME_FIELD: name, **self.seen_fields}
        return [ActionResult(f"{turn_id}/0", snapshot.epoch, snapshot.agent, APPROACH, kn.TOOL_CLASSES[APPROACH],
                             "rejected", kn.APPROACH_NOT_IN_VIEW, data)]


def drive_up():
    return Answer(parse({"actions": [{"tool": APPROACH, "args": {"name": BOSS}}]}), "stub")


def run_turns(ports, *turns):
    async def main():
        engine = engine_for(ports, Session("personality", owners=OWNERS))
        aggs = []
        for text, source in turns:
            aggs.append(await engine.run(Addressed(text, source)))
            await settle(engine)
            await asyncio.sleep(0)
        return engine, aggs

    return asyncio.run(main())


def said(ports):
    return [row[1] for row in ports.log if row[0] == "say"]


def test_yes_runs_the_search_by_the_code_without_the_model():
    ports = Away([drive_up()], seen=SEEN)
    engine, (_asked, agg) = run_turns(ports, (HEARD, VOICE), ("да", PERFORM_ANSWER))
    assert said(ports)[0] == ASKED_SEEN_AT
    assert ("approach", BOSS) in ports.log and ("go", FIND) in ports.log
    assert agg.reason == TRIP_CONFIRMED and len(ports.asked) == 1, "ответ решает код, модель звали один раз"
    assert trip_ask.pending(engine.session) is None


def test_no_keeps_the_robot_in_place():
    ports = Away([drive_up()])
    engine, (_asked, agg) = run_turns(ports, (HEARD, VOICE), ("нет", PERFORM_ANSWER))
    assert said(ports) == [ASKED, DECLINED] and ("go", FIND) not in ports.log
    assert agg.reason == TRIP_DECLINED and trip_ask.pending(engine.session) is None


def test_without_the_search_the_refusal_is_as_before(monkeypatch):
    monkeypatch.setattr(search_offer, "tools_for", lambda spec, owners=None: ())
    ports = Away([drive_up()])
    engine, _ = run_turns(ports, (HEARD, VOICE))
    assert said(ports) == [NOT_IN_VIEW] and trip_ask.pending(engine.session) is None
