"""Режим «наедине» у Личности (rob_box_project#5972, владелец 16.12.2026 07:59Z: «можно… это интересно»).

«роббокс, мы наедине» - Tier-1 кодом кладёт кадр ``Alone`` в сессию Личности. Пока кадр жив на конец фразы, фраза
микрофона без вейка - ход (``address.ALONE_PHRASE``); окна ответа (имя, «да»/«нет» выступления, стоп музыки) разбирают
её раньше, удержание оператором сильнее режима, Telegram и оператор - как были. «мы не одни» снимает режим, 10 минут
без реплик - срок вышел (хост Личности зовёт ``Session.expire`` раз в секунду; адресация сверяет срок сама).
"""

import asyncio

import pytest

from rob_box_dialog import address, alone, phrases
from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import (
    ALONE_PHRASE, BARE_WAKE, HELD, NO_WAKE, PERFORM_ANSWER, VOICE, Addressed, NotAddressed, decide, decide_in_session,
)
from rob_box_dialog.backlog import Backlog, Heard
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import SceneFrame, Session
from rob_box_dialog.turn import TurnEngine
from robot_wake_fixture import ROBOT_WAKE  # noqa: E402 — тестовый профиль робота

T0 = 1000.0


class Clock:
    def __init__(self):
        self.now = T0

    def __call__(self):
        return self.now


class Ports:
    def __init__(self):
        self.asked, self.said = [], []

    async def ask(self, messages, tools, timeout_s):
        self.asked.append(messages)
        raise AssertionError("вход и выход режима - Tier-1, модель не зовётся")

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


def _personality():
    clock = Clock()
    return clock, Session("personality", clock=clock)


def _heard(text, t=T0, source="respeaker"):
    return Heard(text=text, t=t, source=source, utterance_id="u1")


def _decide(session, text, t=T0, backlog=None, source="respeaker"):
    return decide_in_session(_heard(text, t, source), backlog or Backlog(), ROBOT_WAKE, session.snapshot)


def _alone_frame(until=T0 + kn.ALONE_IDLE_S):
    return SceneFrame(kn.ALONE_SCENE, "user", until)


def test_without_the_mode_a_phrase_without_the_wake_stays_unaddressed():
    _, session = _personality()
    assert _decide(session, "который час") == NotAddressed(NO_WAKE)


@pytest.mark.parametrize("said", ["который час", "расскажи, что ты видишь", "да", "давай", "ну"])
def test_in_the_mode_a_phrase_without_the_wake_is_a_turn(said):
    """Любая непустая фраза - ход, и «да», и «ну»: как у ТАРС в шлеме (stt_node), без своего фильтра заполнителей."""
    _, session = _personality()
    alone.apply(session, kn.ALONE_ON_KIND)
    decision = _decide(session, said)
    assert isinstance(decision, Addressed) and decision.source == ALONE_PHRASE
    assert decision.text == said and decision.utterance_id == "u1" and not decision.pickup


def test_the_wake_in_the_mode_is_still_an_ordinary_voice_turn():
    _, session = _personality()
    alone.apply(session, kn.ALONE_ON_KIND)
    decision = _decide(session, "робот, который час")
    assert isinstance(decision, Addressed) and (decision.source, decision.text) == (VOICE, "который час")


def test_after_the_deadline_the_wake_is_needed_again_even_before_expire():
    clock, session = _personality()
    alone.apply(session, kn.ALONE_ON_KIND)
    late = T0 + kn.ALONE_IDLE_S + 1
    assert _decide(session, "который час", t=late) == NotAddressed(NO_WAKE)
    clock.now = late
    session.expire()
    assert session.snapshot.top(kn.ALONE_SCENE) is None


def test_reply_windows_parse_their_answers_first():
    """«Да» в окне вопроса выступления - ответ на него (``PERFORM_ANSWER``), а не просто фраза режима."""
    ask = SceneFrame("PerformAsk", "code", payload={"asked_at": T0 - 5, "title": "Still Dre"})
    decision = decide(_heard("да"), None, ROBOT_WAKE, ask=ask, alone_frame=_alone_frame())
    assert decision == Addressed("да", PERFORM_ANSWER, utterance_id="u1")


def test_the_operators_hold_is_stronger_than_the_mode():
    _, session = _personality()
    alone.apply(session, kn.ALONE_ON_KIND)
    session.push_scene("OperatorHold", "operator", ttl_s=60.0)
    assert _decide(session, "который час") == NotAddressed(HELD)


def test_telegram_is_addressed_as_before():
    _, session = _personality()
    alone.apply(session, kn.ALONE_ON_KIND)
    decision = _decide(session, "который час", source="telegram")
    assert isinstance(decision, Addressed) and (decision.source, decision.text) == ("telegram", "который час")


def test_a_phrase_of_the_mode_takes_the_background_and_closes_it_for_the_bare_wake():
    """Фраза режима отвечает человеку: фон до неё модель видит в этом ходе, голое «робот» потом его не подхватит."""
    _, session = _personality()
    backlog = Backlog()
    backlog.add(_heard("включи что-нибудь весёлое", t=T0 - 5))
    alone.apply(session, kn.ALONE_ON_KIND)
    decision = _decide(session, "который час", backlog=backlog)
    assert [item["text"] for item in decision.background] == ["включи что-нибудь весёлое"]
    assert _decide(session, "робот", t=T0 + 1, backlog=backlog).source == BARE_WAKE


def test_the_personality_turns_the_mode_on_and_off_by_code():
    """«роббокс, мы наедине» → кадр и фраза кода; фраза без вейка - ход режима; «мы не одни» → снова по имени."""
    _, session = _personality()
    ids = iter(f"t{n}" for n in range(1, 100))
    ports = Ports()
    engine = TurnEngine(session, ports, system_prompt="Личность", new_id=lambda: next(ids))

    entry = _decide(session, "роббокс, мы наедине")
    asyncio.run(engine.run(entry))
    assert alone.active(session.snapshot, T0)
    exit_ = _decide(session, "мы не одни")
    assert exit_.source == ALONE_PHRASE
    asyncio.run(engine.run(exit_))

    assert not alone.active(session.snapshot, T0)
    assert ports.asked == []
    assert ports.said == [phrases.text("alone.on"), phrases.text("alone.off")]
    assert _decide(session, "который час") == NotAddressed(NO_WAKE)
