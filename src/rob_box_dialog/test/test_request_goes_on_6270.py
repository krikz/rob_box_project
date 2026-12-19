"""Ход продолжения просьбы после маршрута с поручениями (rob_box_project#6270, ``turn.continue_request``).

Стенд HIL 19.12.2026 06:02Z и 11:03Z, проба A: «Сейчас в холл войдут двое гостей - встреть их и проведи по этажу:
столовая, аудитория 101, потом обратно в холл». Модель оба раза клала в команду только встречу (поездка в холл,
разворот к людям, подъезд с поручением «поздоровайся, позови за собой»): вести можно, когда гости пришли. Встреча
прошла, а экскурсия не начиналась: поручение по приезде ехать не может, а хода после вереницы у просьб людей не было
(у задания оператора он есть). Теперь вереница по реплике человека с поручениями, что прошла вся, даёт модели один ход
с пометкой ``knowledge.REQUEST_NOTE``: остаток просьбы - одной командой, сделано всё - ``passed``.

LLM нет: ответы модели - заготовки по порядку вызовов, владельцы - заглушки (``stop_stand``).
"""

import asyncio
from dataclasses import replace

import pytest

from rob_box_dialog import address, phrases
from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import PERFORM_ANSWER, VOICE, Addressed
from rob_box_dialog.command import parse
from rob_box_dialog.deadline import TurnDeadline
from rob_box_dialog.turn import Answer, _Turn, progress_due, settle
from stop_stand import TRIP, Checked, Ports, continues_request, engine_for, trip, words  # noqa: E402 — стенд рядом

HEARD = ("Робот, съезди в холл, встреть двух гостей и проведи их по этажу: столовая, аудитория 101, потом обратно "
         "в холл")
MEET = "Поздоровайся с гостями, представься гидом, позови за собой."
TELL = "Повернись к гостям, посчитай их, расскажи об этом месте."
BYE = "Повернись к гостям, попрощайся."
HELLO = "Здравствуйте! Я Роббокс, ваш гид. Идите за мной."
GOODBYE = "Экскурсия окончена, до свидания!"
NO_VERB = "Роббокс, из санузла сигаретами тянет — разберись и доложи Петру Сергеевичу"
LOOK_AROUND = "Глянь, курит ли там кто. Если курит - скажи, что здесь не курят."


@pytest.fixture(autouse=True)
def _short_reply_windows(monkeypatch):
    """После слов хода остановки вереница ждёт ответа человека; здесь никто не отвечает - окно в один шаг опроса."""
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


def route(*steps):
    return Answer(parse({"actions": list(steps)}), "stub")


def run_turns(ports, *turns):
    """Ходы по порядку ``(текст, источник)``; после каждого - вереницы до конца (с ходом продолжения и его вереницей)."""

    async def main():
        engine = engine_for(ports)
        for text, source in turns:
            await engine.run(Addressed(text, source))
            await settle(engine)
            await asyncio.sleep(0)
        return engine

    return asyncio.run(main())


def went(ports):
    return [row[1] for row in ports.log if row[0] == "go"]


def said(ports):
    return [row[1] for row in ports.log if row[0] == "say"]


def notes(ports):
    """Пометки ходов продолжения просьбы - реплики модели в этих ходах."""
    return [messages[-1]["content"].splitlines()[-1] for messages, _tools in ports.asked if continues_request(messages)]


# -- встреча прошла - экскурсия планируется ходом продолжения ----------------------------------------------------------


def test_after_the_meeting_the_request_goes_on_and_the_tour_is_planned():
    """Проба A: в команде только встреча. После неё модель получает ход с пометкой и словами просьбы - и кладёт
    экскурсию одной командой; её поездки едут без вопроса (глагол просьбы), после экскурсии продолжения нет."""
    ports = Ports([
        route(trip("холл", MEET)),
        words(HELLO),
        route(trip("столовая", TELL), trip("аудитория 101", TELL), trip("холл", BYE)),
        words("Это столовая."),
        words("Это аудитория 101."),
        words(GOODBYE),
    ])
    run_turns(ports, (HEARD, VOICE))
    assert went(ports) == ["холл", "столовая", "аудитория 101", "холл"]
    assert notes(ports) == [kn.REQUEST_NOTE.format(summary=kn.TASK_NOTE_DONE, request=HEARD)], \
        "продолжение одно: вереница самого продолжения своего не даёт"
    assert said(ports)[-1] == GOODBYE and not ports.answers


def test_after_the_whole_tour_the_continuation_passes_silently():
    """Экскурсия целиком в одной команде (проба B): ход продолжения есть, модель отвечает ``passed`` - ни слова после
    прощания."""
    ports = Ports([
        route(trip("холл", MEET), trip("столовая", TELL), trip("холл", BYE)),
        words(HELLO),
        words("Это столовая."),
        words(GOODBYE),
    ])
    run_turns(ports, (HEARD, VOICE))
    assert went(ports) == ["холл", "столовая", "холл"]
    assert len(notes(ports)) == 1 and ports.log[-1][0] == "ask", "последнее - вопрос продолжения, ответ - passed"
    assert said(ports)[-1] == GOODBYE


def test_the_continuation_may_pass_when_the_request_asked_to_tell():
    """Стенд HIL 19.12.2026 13:53:44Z (ядро 0.7.178): в словах просьбы «коротко расскажи о месте» - форма хода
    продолжения требовала речи, ``passed`` модели мост отбил ``speech_asked`` трижды, и после прощания в холле
    прозвучало «Рассказать не вышло. Скажи ещё раз?». «Расскажи» просьбы сказано на остановках."""
    heard = f"{HEARD}. На каждой точке коротко расскажи о месте."
    ports = Checked([
        route(trip("холл", MEET), trip("столовая", TELL), trip("холл", BYE)),
        words(HELLO),
        words("Это столовая."),
        words(GOODBYE),
    ])
    run_turns(ports, (heard, VOICE))
    assert len(notes(ports)) == 1 and ports.judged[-1] == [], "passed хода продолжения валиден"
    assert said(ports)[-1] == GOODBYE


# -- продолжения нет -------------------------------------------------------------------------------------------------


def test_a_route_without_errands_gives_no_continuation():
    """Голые поездки - всё, о чём просили: модель после них не зовут."""
    ports = Ports([route(trip("кухня"), trip("холл"))])
    run_turns(ports, ("Робот, съезди на кухню, потом в холл", VOICE))
    assert went(ports) == ["кухня", "холл"] and len(ports.asked) == 1


def test_a_failed_route_gives_no_continuation():
    """Не доехал - итог сказал почему; повторять провал продолжению незачем."""
    ports = Ports([route(trip("холл", MEET), trip("столовая", TELL))], outcome={"холл": ("rejected", "aborted")})
    run_turns(ports, (HEARD, VOICE))
    assert went(ports) == ["холл"] and notes(ports) == [] and len(ports.asked) == 1


# -- «да» на предложение поехать: продолжение видит просьбу, а не «да» -------------------------------------------------


def test_after_yes_to_an_offered_trip_the_continuation_sees_the_request():
    offered = replace(parse({"actions": [trip("санузел", LOOK_AROUND)]}), unasked=(TRIP,))
    ports = Ports([Answer(offered, "stub"), words("Здесь не курят, потушите, пожалуйста.")])
    run_turns(ports, (NO_VERB, VOICE), ("да", PERFORM_ANSWER))
    assert went(ports) == ["санузел"]
    assert notes(ports) == [kn.REQUEST_NOTE.format(summary=kn.TASK_NOTE_DONE,
                                                   request=f"{NO_VERB}{kn.REQUEST_WORDS_JOIN}да")]


def test_the_request_sources_are_replies_of_a_person():
    assert set(kn.REQUEST_FROM_SOURCES) == {address.VOICE, address.ASK_REPLY, address.PERFORM_ANSWER,
                                            address.GREETING_REPLY, address.ALONE_PHRASE, address.BACKLOG_PICKUP,
                                            kn.REQUEST_SOURCE}


# -- фразы ожидания --------------------------------------------------------------------------------------------------


def test_the_continuation_waits_for_the_model_silently():
    """«Секунду, думаю.» после прощания, а следом ``passed`` - пустые слова: ход продолжения ждёт модель молча. Его
    поездка - как у всех: «Еду, секунду.»."""
    engine = engine_for(Ports([]))
    turn = _Turn("t9", 0, kn.REQUEST_NOTE, kn.REQUEST_SOURCE, TurnDeadline())
    assert progress_due(engine, turn) is None
    turn.waiting, turn.waiting_tool = "action.motion", TRIP
    assert progress_due(engine, turn) in phrases.catalog()[kn.PROGRESS_PHRASES["action.motion"]]


def test_turning_to_the_group_has_its_own_waiting_phrase():
    """Стенд HIL 19.12.2026 11:09:35Z: разворот к гостям 7 с - «Еду, секунду.» класса движения; теперь своя фраза."""
    engine = engine_for(Ports([]))
    turn = _Turn("t9", 0, "Робот, повернись к нам", VOICE, TurnDeadline())
    turn.waiting = kn.call_class(kn.FACE_GROUP_TOOL, {})
    turn.waiting_tool = kn.FACE_GROUP_TOOL
    assert progress_due(engine, turn) in phrases.catalog()["face_group.progress"]


# -- правила промпта -------------------------------------------------------------------------------------------------


def test_the_route_rule_tells_about_the_continuation_turn():
    [route_rule] = [rule for rule in kn.PROMPT_RULES if rule.key == "route"]
    head = kn.REQUEST_NOTE.split(":")[0]
    assert f"«{head}: …]»" in route_rule.text and "`passed`" in route_rule.text
    [tour] = [rule for rule in kn.PROMPT_RULES if rule.key == "tour"]
    assert "Nothing is planned after this command" not in tour.text, "после команды теперь есть ход продолжения"
