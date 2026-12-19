"""Подхват бэклога сразу после вопроса модели предлагает поездку «Поехать: …?» (rob_box_project#6159).

Стенд HIL 18.12.2026 07:14–07:20Z (ядро 0.7.144): «Роббокс, из санузла сигаретами тянет — разберись и доложи
начальнику» → модель спросила «Как зовут начальника, которому доложить?» → ответ «Пётр Сергеевич» без вейка ушёл в
бэклог (окна ответа ещё нет, rob_box_project#6125) → «робот» его поднял. Модель на подхвате прислала верный план -
санузел с осмотром, потом доклад, - но поездки в срезе не было (глагола езды никто не сказал), а предлагать поездку
подхвату было нельзя: ``tool_not_available``, ответ словами «собираюсь туда доехать и проверить», и на «да, езжай»
модель спланировала один санузел - доклад пропал.

Теперь подхват со словами хода, что спросил (``_Turn.asked_text``, ``turn.mark_reply``), - ответ роботу: поездку он
предлагает, как адресованная реплика (``turn.trips_offered``), а «да» исполняет план целиком. Подхват без вопроса перед
ним - как раньше: поездку не предлагает.

LLM нет: ответы модели - заготовки, проверка моста - как на роботе (``stop_stand.Checked``: форма и срез хода), владельцы
тулов - заглушки стенда остановок. Поиск знакомого у робота открыт (#6157), в каталоге пакета скрыт - здесь он виден.
Новая реплика посреди вереницы («какой заряд?» в пути) получает свой ответ, а вереница идёт дальше, - это
``test_turn_chain_4403``.
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import tools_view, trip_ask
from rob_box_dialog.address import BACKLOG_PICKUP, PERFORM_ANSWER, VOICE, Addressed
from rob_box_dialog.command import parse
from rob_box_dialog.deadline import TurnDeadline
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.session import Session
from rob_box_dialog.turn import TRIP_ASKED, TRIP_CONFIRMED, Answer, _Turn, settle, trips_offered
from stop_stand import Checked, engine_for, trip, without_continuation, words  # noqa: E402

FIND = kn.FIND_TOOL
HEARD = "Роббокс, из санузла сигаретами тянет — разберись и доложи начальнику"
PICKUP = "робот"
PLAN = "Еду в санузел, посмотрю и доложу Петру Сергеевичу."
BRIEF = "Глянь, курит ли там кто. Если курит - скажи, что здесь не курят."
REPORT = "Доложи Петру Сергеевичу, что было в санузле."
TOLD = "Здесь не курят, потушите, пожалуйста."
DONE = "Пётр Сергеевич, в санузле курили, я сделал замечание."
#: Литерал, а не сборка из каталога: ловит дрейф ``phrases/ru.yaml``.
QUESTION = "Поехать: санузел, потом Пётр Сергеевич? Скажи «да» — поеду."
NOTE_1 = kn.STOP_NOTE.format(place="санузел", brief=BRIEF)
NOTE_2 = kn.STOP_NOTE.format(place="Пётр Сергеевич", brief=REPORT)


@pytest.fixture(autouse=True)
def find_visible(monkeypatch):
    """Поиск знакомого у агента, как у робота после открытия (#6157); в каталоге пакета он скрыт."""
    tools_for = tools_view.tools_for
    monkeypatch.setattr(tools_view, "tools_for", lambda spec, owners=None: (*tools_for(spec, owners), FIND))


@pytest.fixture(autouse=True)
def short_reply_windows(monkeypatch):
    """После слов хода остановки вереница ждёт ответа человека; здесь никто не отвечает - окно в один шаг опроса."""
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


def who_is_the_boss():
    return Answer(parse({"ask": {"expects": "name", "text": "Как зовут начальника, которому доложить?"}}), "stub")


def errand():
    """План модели на подхвате, как на стенде 07:15:38Z: санузел с осмотром, потом поиск начальника с докладом."""
    return Answer(parse({"speech": PLAN, "actions": [
        trip("санузел", BRIEF),
        {"tool": FIND, "args": {"name": "Пётр Сергеевич"}, kn.STOP_BRIEF_FIELD: REPORT},
    ]}), "stub")


def run_turns(ports, *turns):
    """Ходы по порядку ``(текст, источник)``; после каждого - вереница и конец речи (стенд: реплика отзвучала сразу)."""

    async def main():
        engine = engine_for(ports, Session("personality", owners=OWNERS))
        aggs = []
        for text, source in turns:
            aggs.append(await engine.run(Addressed(text, source, pickup=source == BACKLOG_PICKUP)))
            await settle(engine)
            await asyncio.sleep(0)
        return engine, aggs

    return asyncio.run(main())


def said(ports):
    return [row[1] for row in ports.log if row[0] == "say"]


def went(ports):
    return [row[1] for row in ports.log if row[0] == "go"]


def test_a_pickup_right_after_the_question_offers_the_trip_instead_of_dropping_the_plan():
    ports = Checked([who_is_the_boss(), errand()])
    engine, (_asked, offered) = run_turns(ports, (HEARD, VOICE), (PICKUP, BACKLOG_PICKUP))
    assert kn.TRIP_OFFER_TOOL in ports.asked[1][1] and FIND in ports.asked[1][1], \
        "в срезе подхвата - поездка предложением и поиск начальника по словам доклада"
    assert ports.judged[1] == [], "план модели проходит мост, а не tool_not_available"
    assert offered.reason == TRIP_ASKED and said(ports)[-1] == QUESTION and went(ports) == []
    assert trip_ask.targets(trip_ask.pending(engine.session)) == ("санузел", "Пётр Сергеевич")


def test_yes_after_the_offer_runs_the_check_and_the_report():
    """«Да» исполняет план целиком: санузел с поручением осмотра, потом начальник с докладом; модель после «да» зовут
    только ходы остановок и ход продолжения просьбы после вереницы."""
    ports = Checked([who_is_the_boss(), errand(), words(TOLD), words(DONE)])
    _engine, (_asked, _offered, agg) = run_turns(ports, (HEARD, VOICE), (PICKUP, BACKLOG_PICKUP),
                                                 ("да", PERFORM_ANSWER))
    assert agg.reason == TRIP_CONFIRMED
    log = without_continuation(ports.log)
    tail = log[log.index(("say", QUESTION)) + 1:]
    assert tail == [
        ("say", PLAN), ("go", "санузел"), ("ask", NOTE_1), ("say", TOLD),
        ("go", FIND), ("ask", NOTE_2), ("say", DONE),
    ]


def test_who_may_offer_a_trip_after_a_question():
    """Подхват после вопроса модели - да; подхват без вопроса, ход на остановке маршрута и другие агенты - нет."""
    snapshot = engine_for(Checked([])).session.snapshot
    answer = _Turn("t1", 0, PICKUP, BACKLOG_PICKUP, TurnDeadline(60.0), pickup=True, asked_text=HEARD)
    bare = _Turn("t2", 0, PICKUP, BACKLOG_PICKUP, TurnDeadline(60.0), pickup=True)
    stop = _Turn("t3", 0, HEARD, kn.STOP_SOURCE, TurnDeadline(60.0), asked_text=HEARD)
    assert trips_offered(answer, snapshot)
    assert not trips_offered(bare, snapshot), "фразу говорили не роботу - поездку не предлагает"
    assert not trips_offered(stop, snapshot), "дальше везёт маршрут"
    assert not trips_offered(answer, Session("telegram").snapshot)
