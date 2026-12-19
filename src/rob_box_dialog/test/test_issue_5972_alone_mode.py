"""Режим «наедине» (rob_box_project#5972, слово владельца 16.12.2026 07:54Z): «тарс, мы наедине» - слушать без
слова вызова, «мы не одни» - снова по имени, 10 минут без реплик - режим кончается сам.

Ядро держит кадр режима в сессии агента (Tier-1 кодом, 0 вызовов LLM) и продлевает срок каждой адресованной
репликой; слово вызова в режиме снимает у ТАРС stt_node робота (по теме режима), у Личности - адресация ядра
(``test_issue_5972_alone_personality.py``).
"""

import asyncio

import pytest

from rob_box_dialog import alone
from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.address import Addressed, SOURCE_OPERATOR
from rob_box_dialog.agents import agent_spec, allows_tier1
from rob_box_dialog.command import Command
from rob_box_dialog.grammar import match
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine


class Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


class Ports:
    def __init__(self, answers=()):
        self.answers, self.asked, self.said = list(answers), [], []

    async def ask(self, messages, tools, timeout_s):
        self.asked.append(messages)
        return self.answers.pop(0)

    async def execute(self, actions, snapshot, turn_id):
        return [ActionResult(f"{turn_id}/{n}", snapshot.epoch, snapshot.agent, a.tool, kn.TOOL_CLASSES[a.tool], "done",
                             None, {}) for n, a in enumerate(actions)]

    def say(self, turn_id, epoch, text, voice=None, emotion=None):
        self.said.append(text)
        return f"sp{len(self.said)}"

    def stage(self, *args, **kwargs):
        pass

    def cancel_speech(self, epoch, reason, boundary="as_requested"):
        pass

    def stop_perform(self, how):
        return False

    def intent(self, turn_id, epoch, kind):
        pass


def _operator(clock=None):
    session = Session("operator", clock=clock or Clock())
    ids = iter(f"t{n}" for n in range(1, 100))
    return session, lambda ports: TurnEngine(session, ports, system_prompt="ТАРС", new_id=lambda: next(ids))


def _run(engine, text):
    return asyncio.run(engine.run(Addressed(text, SOURCE_OPERATOR)))


@pytest.mark.parametrize("said", ["мы наедине", "мы одни", "мы с тобой наедине",
                                  "давай поговорим наедине", "включи режим наедине", "слушай без имени"])
def test_entry_phrases_turn_the_mode_on(said):
    session, _ = _operator()
    assert match(said, session.snapshot).kind == kn.ALONE_ON_KIND


@pytest.mark.parametrize("said", ["мы одни дома?", "наедине с природой я отдыхаю", "мы не одни", "одни проблемы"])
def test_other_words_are_not_the_mode(said):
    session, _ = _operator()
    command = match(said, session.snapshot)
    assert command is None or command.kind not in (kn.ALONE_ON_KIND, kn.ALONE_OFF_KIND)


@pytest.mark.parametrize("said", ["мы не одни", "мы уже не одни", "выйди из режима наедине", "выключи режим наедине",
                                  "снова по имени"])
def test_exit_phrases_turn_it_off_only_inside_the_mode(said):
    """Слово вызова («тарс, …») снимает хост до движка (stt_node робота); «хватит …» остаётся стопом Tier-1."""
    session, _ = _operator()
    alone.apply(session, kn.ALONE_ON_KIND)
    assert match(said, session.snapshot).kind == kn.ALONE_OFF_KIND


def test_the_mode_is_tars_and_the_personalitys_not_the_chats():
    """Владелец 16.12.2026 07:59Z о Личности: «можно… это интересно». В чате Telegram вейка нет - режима нет."""
    assert allows_tier1(agent_spec("operator"), kn.ALONE_ON_KIND)
    assert allows_tier1(agent_spec("personality"), kn.ALONE_ON_KIND)
    assert not allows_tier1(agent_spec("telegram"), kn.ALONE_ON_KIND)


def test_entry_and_exit_are_code_without_the_model():
    session, make = _operator()
    ports = Ports()
    engine = make(ports)

    _run(engine, "мы наедине")
    assert alone.active(session.snapshot)
    _run(engine, "мы не одни")

    assert not alone.active(session.snapshot)
    assert ports.asked == [], "вход и выход - Tier-1: модель не зовётся"
    assert ports.said == [phrases.text("alone.on"), phrases.text("alone.off")]
    assert ports.said[0] == "Понял, мы наедине — слушаю без имени."


def test_every_addressed_turn_extends_the_mode_and_silence_ends_it():
    clock = Clock()
    session, make = _operator(clock)
    ports = Ports([Answer(Command(speech="Слушаю."), "fake", 1, 10)])
    engine = make(ports)

    _run(engine, "мы наедине")
    clock.now += kn.ALONE_IDLE_S - 60
    _run(engine, "который час")  # реплика в режиме - срок от неё
    clock.now += kn.ALONE_IDLE_S - 60
    session.expire()
    assert alone.active(session.snapshot), "девять минут после последней реплики - режим ещё идёт"

    clock.now += 120
    session.expire()
    assert not alone.active(session.snapshot), "десять минут без реплик - режим кончился сам"


def test_entry_inside_the_mode_keeps_one_frame():
    session, make = _operator()
    engine = make(Ports())
    _run(engine, "мы наедине")
    _run(engine, "мы одни")
    assert [f.kind for f in session.snapshot.scenes].count(kn.ALONE_SCENE) == 1


def test_a_turn_after_the_silence_does_not_revive_the_mode_without_expire():
    """Хост ТАРС ``Session.expire`` не зовёт: через 10 минут тишины кадр ещё лежит - реплика его снимает, а не
    продлевает, и тема режима (``alone.until``) уже «выключен»."""
    clock = Clock()
    session, make = _operator(clock)
    ports = Ports([Answer(Command(speech="Слушаю."), "fake", 1, 10)])
    engine = make(ports)
    _run(engine, "мы наедине")
    assert alone.until(session.snapshot, clock.now) == clock.now + kn.ALONE_IDLE_S

    clock.now += kn.ALONE_IDLE_S + 1
    assert not alone.active(session.snapshot, clock.now) and alone.until(session.snapshot, clock.now) is None
    _run(engine, "который час")

    assert session.snapshot.top(kn.ALONE_SCENE) is None
