"""Ответ на вопрос модели выбирает срез и по словам хода, что спросил (rob_box_project#6159).

Стенд HIL 18.12.2026 02:55–03:01Z (ядро 0.7.139, `vector`): «Роббокс, из санузла сигаретами тянет — разберись и доложи
начальнику» → модель (правило 0.7.139) спросила «А как зовут начальника, которому доложить?» → «Роббокс, начальника
зовут Пётр Сергеевич.» - а в срезе ответа поиска знакомого уже не было: слов доклада в ответе нет. Модель вписала
доклад словами остановки в санузле - робот сказал «Пётр Сергеевич, из санузла тянет сигаретами.» пустому санузлу и до
начальника не поехал.

Теперь ход, что кончился вопросом модели, оставляет слова своего среза ответу (``turn.remember_question``,
``turn.mark_reply``, не дольше ``knowledge.ASKED_WORDS_TTL_S``, одному ходу): срез ответа видит поиск знакомого по
словам доклада, а поездка без глагола - по-прежнему вопрос «Поехать: …?».

LLM нет: ответы модели - заготовки, владельцы тулов - заглушки стенда остановок (``stop_stand``). Поиск знакомого у
робота открыт (#6157), в каталоге пакета скрыт - здесь он виден.
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import tools_view
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import parse
from rob_box_dialog.deadline import TurnDeadline
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, _Turn, mark_reply, settle, slice_text
from rob_box_dialog_host.command_bridge import for_turn
from stop_stand import Ports, engine_for, trip  # noqa: E402

FIND = kn.FIND_TOOL
HEARD = "Роббокс, из санузла сигаретами тянет — разберись и доложи начальнику"
ANSWER = "Роббокс, начальника зовут Пётр Сергеевич"
BRIEF = "Глянь, курит ли там кто."
REPORT = "Доложи, что было в санузле."
QUESTION = "Поехать: санузел, потом Пётр Сергеевич? Скажи «да» — поеду."


@pytest.fixture(autouse=True)
def find_visible(monkeypatch):
    """Поиск знакомого у агента, как у робота после открытия (#6157); в каталоге пакета он скрыт."""
    tools_for = tools_view.tools_for
    monkeypatch.setattr(tools_view, "tools_for", lambda spec, owners=None: (*tools_for(spec, owners), FIND))


def who_is_the_boss():
    return Answer(parse({"ask": {"expects": "name", "text": "А как зовут начальника, которому доложить?"}}), "stub")


def errand():
    return Answer(parse({"speech": "Загляну в санузел, потом доложу.", "actions": [
        trip("санузел", BRIEF),
        {"tool": FIND, "args": {"name": "Пётр Сергеевич"}, kn.STOP_BRIEF_FIELD: REPORT},
    ]}), "stub")


def run_turns(ports, *texts):
    async def main():
        engine = engine_for(ports, Session("personality", owners=OWNERS))
        for text in texts:
            await engine.run(Addressed(text, VOICE))
            await settle(engine)
            await asyncio.sleep(0)
        return engine

    return asyncio.run(main())


def test_the_answer_sees_the_search_by_the_words_of_the_question_and_the_trip_is_still_asked():
    ports = Ports([who_is_the_boss(), errand()])
    run_turns(ports, HEARD, ANSWER)
    assert FIND in ports.asked[1][1], "срез ответа видит поиск знакомого по словам «доложи начальнику»"
    assert kn.TRIP_OFFER_TOOL in ports.asked[1][1], "и поездку предложением - до санузла"
    assert ("say", QUESTION) in ports.log and not [row for row in ports.log if row[0] == "go"], \
        "глагола езды не было ни в просьбе, ни в ответе - сначала «Поехать: …?»"


def test_a_question_that_reached_the_turn_as_bare_speech_keeps_the_words_too():
    """Живой путь: вопрос ``ask`` без лица мост отдаёт ходу голой речью (``command_bridge.for_turn``) - ``Command.ask``
    в ходе нет, и 0.7.141 его не видел (на стенде 02:56Z вопрос дошёл только потому, что модель дала и лицо)."""
    asked = for_turn(parse({"ask": {"expects": "name", "text": "А как зовут начальника, которому доложить?"}}))
    assert asked.ask is None and asked.speech.endswith("?")
    ports = Ports([Answer(asked, "stub"), errand()])
    run_turns(ports, HEARD, ANSWER)
    assert FIND in ports.asked[1][1]


def test_a_question_in_the_speech_keeps_the_words_too():
    ports = Ports([Answer(parse({"speech": "Доложу. А кто у вас начальник?"}), "stub"), errand()])
    run_turns(ports, HEARD, ANSWER)
    assert FIND in ports.asked[1][1]


def test_without_a_question_the_next_turn_has_only_its_own_words():
    ports = Ports([Answer(parse({"speech": "Понял."}), "stub"), Answer(parse({"speech": "Семь утра."}), "stub")])
    run_turns(ports, HEARD, "Роббокс, который час?")
    assert FIND not in ports.asked[1][1]


class _Engine:
    def __init__(self, words, at, now):
        self.asked_words = (words, at)
        self.now = now

    def _clock(self):
        return self.now


def _turn(text=ANSWER):
    return _Turn("t2", 0, text, VOICE, TurnDeadline(60.0))


def test_the_words_of_the_question_go_to_one_answer_within_the_term():
    engine = _Engine(HEARD, 100.0, 100.0 + kn.ASKED_WORDS_TTL_S)
    turn = _turn()
    mark_reply(engine, turn)
    assert slice_text(turn) == f"{HEARD}\n{ANSWER}"
    later = _turn("Роббокс, который час?")
    mark_reply(engine, later)
    assert slice_text(later) == "Роббокс, который час?", "слова - одному ходу"


def test_an_answer_too_late_is_another_talk():
    engine = _Engine(HEARD, 100.0, 100.0 + kn.ASKED_WORDS_TTL_S + 1)
    turn = _turn()
    mark_reply(engine, turn)
    assert slice_text(turn) == ANSWER
