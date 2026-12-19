"""События хода для ленты «что в голове у робота» (rob_box_project#5895): имена тулов команды и вереница.

Экран мостика показывает, что решила модель (``command.data.tools`` - только имена, без аргументов) и как идёт
маршрут (``chain``: план, шаг, итог). LLM нет: ответы модели - заготовки, владельцы - заглушки (``stop_stand``).
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command, parse
from rob_box_dialog.e2e_events import KINDS
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine, command_perform, command_tools, settle
from rob_box_dialog.address import VOICE, Addressed
from stop_stand import SPEAK, Ports, trip, words  # noqa: E402 — стенд рядом

ORDER = "Робот, объедь кабинеты сто один и сто два и скажи там привет"


class Events:
    """Писатель событий хода: копит (вид, текст, данные)."""

    def __init__(self):
        self.rows = []

    def write(self, kind, *, turn_id, epoch, agent, text="", data=None):
        assert kind in KINDS, f"вид {kind!r} неизвестен e2e-БД"
        self.rows.append((kind, text, dict(data or {})))

    def of(self, kind):
        return [(text, data) for k, text, data in self.rows if k == kind]


@pytest.fixture(autouse=True)
def _quick(monkeypatch):
    monkeypatch.setattr(kn, "STOP_SPEECH_POLL_S", 0.01)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


def engine_with(ports, events):
    ids = iter(f"t{n}" for n in range(1, 100))
    engine = TurnEngine(Session("personality"), ports, system_prompt="Ты робот.", new_id=lambda: next(ids),
                        events=events)
    ports.engine = engine
    return engine


def run(ports, events, text=ORDER):
    async def main():
        engine = engine_with(ports, events)
        await engine.run(Addressed(text, VOICE))
        await asyncio.wait_for(settle(engine), 5.0)

    asyncio.run(main())


def route_with_words():
    return Answer(parse({"actions": [trip("кабинет 101"), {"tool": SPEAK, "args": {"text": "Привет!"}},
                                     trip("кабинет 102"), {"tool": SPEAK, "args": {"text": "Привет!"}}]}), "stub")


def test_chain_events_tell_the_plan_each_step_and_the_end():
    events = Events()
    run(Ports([route_with_words()]), events)
    chain = events.of("chain")
    phases = [data["phase"] for _text, data in chain]
    assert phases == ["plan", "step", "step", "end"]
    plan_text, plan = chain[0]
    assert plan["steps"] == ["кабинет 101", "кабинет 102"] and plan_text, "план с фразой плана"
    assert [(d["n"], d["tool"], d["place"], d["status"]) for _t, d in chain[1:3]] == [
        (1, "navigate_to_waypoint", "кабинет 101", "done"), (2, "navigate_to_waypoint", "кабинет 102", "done")]
    _end_text, end = chain[3]
    assert end["statuses"] == ["done", "done"] and end["stopped"] is False and end["timed_out"] is False


def test_failed_trip_ends_the_chain_and_the_events_say_so():
    events = Events()
    run(Ports([route_with_words()], outcome={"кабинет 101": ("rejected", "unknown_waypoint")}), events)
    chain = events.of("chain")
    assert [d["phase"] for _t, d in chain] == ["plan", "step", "end"]
    assert chain[1][1]["status"] != "done"
    assert chain[2][1]["statuses"][1] == kn.CHAIN_STEP_SKIPPED and chain[2][0], "остаток пропущен, фраза итога есть"


def test_command_event_names_the_tools_without_arguments():
    events = Events()
    run(Ports([route_with_words()]), events)
    [(_text, command)] = events.of("command")
    assert command["valid"] is True
    assert command["tools"] == ["navigate_to_waypoint", "navigate_to_waypoint"], "реплики остановок - не действия"


def test_words_only_command_has_no_tools():
    events = Events()
    run(Ports([words("Привет!")]), events, "Робот, привет")
    [(_text, command)] = events.of("command")
    assert command["tools"] == []


def test_command_tools_of_an_invalid_answer_is_empty():
    assert command_tools(object()) == []
    assert command_tools(Command(speech="Привет")) == []


def test_command_event_tells_the_kind_of_the_performance():
    """Мостик `vector4` 19.12.2026 16:57Z: робот поёт, а «ГОЛОВА» пишет «ДЕЛАЕТ: без действий» - выступление уходит
    владельцу мимо событий ``action`` и ``speech``. Событие ``command`` несёт его вид."""
    events = Events()
    song = Answer(parse({"perform": {"kind": "song", "segments": ["Зима пришла,\nснег лёг."], "backing": "calm"}}),
                  "stub")
    run(Ports([song]), events, "Робот, спой песню про зиму")
    [(_text, command)] = events.of("command")
    assert command["perform"] == "song" and command["tools"] == [] and command["valid"] is True


def test_a_command_without_a_performance_has_no_perform_field():
    events = Events()
    run(Ports([words("Привет!")]), events, "Робот, привет")
    [(_text, command)] = events.of("command")
    assert "perform" not in command
    assert command_perform(object()) == {} and command_perform(Command(speech="Привет")) == {}


def test_chain_is_a_kind_of_the_e2e_db():
    assert "chain" in KINDS
