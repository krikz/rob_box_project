"""A29 (ADR-0150 §7.5) и новые люди перед роботом: остановка маршрута, подъезд к человеку (стенд 16.12.2026).

- 23:36-23:38Z, задание оператора «Объедь холл, аудиторию 101 и столовую и познакомься со всеми, кого там встретишь:
  к каждому человеку подъедь, спроси, как его зовут»: в аудитории 101 вопрос прозвучал, в столовой другой человек -
  вопрос снят («уже спрашивали»: все незнакомцы без лица - один ключ счётчика), ответ остался одним лицом, повтор
  модели за словами вернул вопрос речью «Подскажите, как вас зовут?» - мимо счётчика (маркеры знали только «тебя»).
- 15:36:12Z, роль «кот Бегемот», вторая остановка: «Ты у меня номер второй!» - и без вопроса об имени.
- 15:38:40Z: вопрос ``ask.expects=name`` с приветствием роли снят целиком - вместе с приветствием; повтор 1,6 с.

Теперь новые люди (ход по приезде на остановку, сделанный подъезд к человеку) - счёт заново; снятый вопрос оставляет
свои остальные слова речью; «как вас зовут» - тоже вопрос об имени.

LLM нет: ответы модели - заготовки, владельцы - заглушки (``test_identity_ask_a29``, ``stop_stand``).
"""

import asyncio

import pytest

from rob_box_dialog import identity_ask as ia
from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Ask, Command, ToolCall, parse
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine, settle
from stop_stand import Ports as StopPorts, trip  # noqa: E402 — стенд рядом
from test_identity_ask_a29 import Ports

GREETING = "Почтеннейший! Я кот Бегемот собственной персоной."
CAT_ASK = Command(ask=Ask("name", f"{GREETING} К тебе, между прочим, вопрос: как тебя зовут?"))
NAME_ASK = Command(ask=Ask("name", "Здравствуйте! Я РОББОКС. Как тебя зовут?"))
APPROACH = ToolCall(kn.APPROACH_TOOL, {})


@pytest.fixture(autouse=True)
def _quick(monkeypatch):
    monkeypatch.setattr(kn, "STOP_SPEECH_POLL_S", 0.01)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


def test_stripped_name_ask_keeps_its_other_words_as_speech():
    out = ia.limited(CAT_ASK, {"": 1}, None)
    assert out.ask is None and out.speech == GREETING, "приветствие роли звучит, вопрос об имени - нет"
    assert not ia.asks(out)


def test_own_speech_stays_and_the_name_ask_goes():
    cmd = Command(speech="Гражданин! Ты у меня номер второй! Как тебя зовут?", ask=Ask("name", "Как вас зовут?"))
    out = ia.limited(cmd, {"": 1}, None)
    assert out.speech == "Гражданин! Ты у меня номер второй!" and out.ask is None


@pytest.mark.parametrize("text", ["Подскажите, как вас зовут?", "А как тебя звать?", "Как тебя зовут?", "Саша, это ты?"])
def test_name_question_markers(text):
    assert ia.in_text(text)
    assert ia.without_question(f"Здравствуйте! {text}") == "Здравствуйте!"


def test_met_starts_the_count_anew():
    asked = {"": 1, "p1": 1}
    ia.met(asked)
    assert asked == {}


@pytest.mark.parametrize("tool, status, cleared", [
    (kn.APPROACH_TOOL, "done", True),
    (kn.APPROACH_TOOL, "rejected", False),
    ("navigate_to_waypoint", "done", False),
])
def test_only_a_done_approach_means_a_new_person(tool, status, cleared):
    asked = {"": 1}
    ia.note_results([ActionResult("t1/0", 0, "personality", tool, "action.motion", status, None, {})], asked)
    assert (asked == {}) is cleared


def _turns(session, *answers, text="робот привет"):
    ports = Ports([Answer(cmd, "deepseek") for cmd in answers])

    async def main():
        engine = TurnEngine(session, ports, system_prompt="Ты робот.")
        for _ in answers:
            await engine.run(Addressed(text, VOICE))

    asyncio.run(main())
    return ports


def test_after_approaching_a_person_the_name_may_be_asked_again():
    session = Session("personality")
    first = _turns(session, NAME_ASK)
    assert first.said == ["Здравствуйте! Я РОББОКС. Как тебя зовут?"]
    again = _turns(session, NAME_ASK)
    assert again.said == ["Здравствуйте! Я РОББОКС."], "тот же собеседник - второй раз не спрашиваем"
    # подъезд - по просьбе подъехать: без глагола движения поездку робот только предлагает (rob_box_project#6159)
    later = _turns(session, Command(actions=(APPROACH,)), NAME_ASK, text="робот, подъедь ко мне")
    assert later.executed == [[(kn.APPROACH_TOOL, {})]]
    assert later.said[-1] == "Здравствуйте! Я РОББОКС. Как тебя зовут?", "подъехал к человеку - новый собеседник"


def test_each_route_stop_asks_its_people_for_their_names():
    route = Answer(parse({"actions": [trip("аудитория 101", then="познакомься со всеми"),
                                      trip("столовая", then="познакомься со всеми")]}), "stub")
    ports = StopPorts([route, Answer(NAME_ASK, "stub"), Answer(Command(ask=Ask("name", "Привет! Как тебя зовут?")),
                                                                "stub")])

    async def main():
        ids = iter(f"t{n}" for n in range(1, 100))
        engine = TurnEngine(Session("personality"), ports, system_prompt="Ты робот.", new_id=lambda: next(ids))
        ports.engine = engine
        await engine.run(Addressed("Робот, объедь аудиторию 101 и столовую и познакомься со всеми", VOICE))
        await asyncio.wait_for(settle(engine), 5.0)

    asyncio.run(main())
    said = [text for kind, text in ports.log if kind == "say"]
    assert "Здравствуйте! Я РОББОКС. Как тебя зовут?" in said
    assert "Привет! Как тебя зовут?" in said, "на второй остановке - новые люди, вопрос звучит"
    assert not ports.answers, "без повтора модели за словами"
