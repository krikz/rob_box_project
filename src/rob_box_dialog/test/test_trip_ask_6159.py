"""Поездка без глагола движения - вопросом «Поехать: …?», едет после «да» (rob_box_project#6159).

Стенд HIL 17.12.2026 18:25Z: «Роббокс, из санузла сигаретами тянет — разберись и доложи начальнику» - план модели был
верный («загляну в санузел, потом доложу»), а тулов поездки в срезе хода нет (база едет только по глаголу человека):
«ехать не могу». Слово владельца (ТГ 18:51Z): «думаю да, но лучше в таком случае он переспросит и ждёт
подтверждения». Мост команд (``command_bridge.trip_offer``) отдаёт такую команду с пометкой ``Command.unasked`` - здесь
она приходит заготовкой модели. Проверяется поведение: что сказано, куда поехал, сколько раз звали модель.

LLM нет: ответы модели - заготовки по порядку вызовов, владельцы тулов - заглушки стенда остановок (``stop_stand``).
"""

import asyncio
from dataclasses import replace

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import tool_ask, trip_ask
from rob_box_dialog.address import (BACKLOG_PICKUP, IDENTITY_ANSWER, NO_WAKE, PERFORM_ANSWER, VOICE, Addressed,
                                    NotAddressed, decide_in_session)
from rob_box_dialog.backlog import Backlog, Heard
from rob_box_dialog.command import Ask, Command, ToolCall, parse
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.turn import TRIP_ASKED, TRIP_CONFIRMED, TRIP_DECLINED, Answer, settle, trips_offered
from robot_wake_fixture import ROBOT_WAKE  # noqa: E402 — тестовый профиль робота
from stop_stand import TRIP, Ports, engine_for, trip, without_continuation, words  # noqa: E402

HEARD = "Роббокс, из санузла сигаретами тянет — разберись и доложи начальнику"
PLAN = "Загляну в санузел, потом доложу Петру Сергеевичу."
BRIEF = "Глянь, курит ли там кто. Если курит - скажи, что здесь не курят."
REPORT = "Доложи Петру Сергеевичу, что было в санузле."
TOLD = "Здесь не курят, потушите, пожалуйста."
DONE = "Пётр Сергеевич, в санузле курили, я сделал замечание."
#: Литералы, а не сборка из каталога: ловят дрейф ``phrases/ru.yaml``.
QUESTION = "Поехать: санузел, потом Пётр Сергеевич? Скажи «да» — поеду."
QUESTION_ONE = "Поехать: санузел? Скажи «да» — поеду."
DECLINED = "Хорошо, не еду."
NOTE_1 = kn.STOP_NOTE.format(place="санузел", brief=BRIEF)
NOTE_2 = kn.STOP_NOTE.format(place="Пётр Сергеевич", brief=REPORT)


@pytest.fixture(autouse=True)
def _short_reply_windows(monkeypatch):
    """После слов хода остановки вереница ждёт ответа человека; здесь никто не отвечает - окно в один шаг опроса."""
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


def errand():
    """Команда модели на сценарий владельца: санузел с поручением, потом подъезд к начальнику с докладом - вне среза."""
    cmd = parse({"speech": PLAN, "actions": [
        trip("санузел", BRIEF),
        {"tool": kn.APPROACH_TOOL, "args": {"name": "Пётр Сергеевич"}, kn.STOP_BRIEF_FIELD: REPORT},
    ]})
    return replace(cmd, unasked=(TRIP, kn.APPROACH_TOOL))


def one_trip(speech="Загляну в санузел."):
    return replace(parse({"speech": speech, "actions": [trip("санузел")]}), unasked=(TRIP,))


def run_turns(ports, *turns, session=None):
    """Ходы по порядку ``(текст, источник)``; после каждого - вереница и конец речи (стенд: реплика отзвучала сразу)."""

    async def main():
        engine = engine_for(ports, session)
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


# --- ход с поездкой вне среза: вопрос, а не поездка -------------------------------------------------------------------


def test_trip_the_person_did_not_ask_for_is_a_question_not_a_trip():
    ports = Ports([Answer(errand(), "stub")])
    engine, (agg,) = run_turns(ports, (HEARD, VOICE))
    assert ports.log == [("ask", HEARD), ("say", QUESTION)], "план модели не звучит, никуда не едет"
    assert agg.reason == TRIP_ASKED
    frame = engine.session.snapshot.top(kn.TRIP_ASK_SCENE)
    assert frame.payload["targets"] == ["санузел", "Пётр Сергеевич"]
    assert frame.payload["asked_at"] is not None, "вопрос отзвучал - окно ответа открыто"
    assert trip_ask.pending(engine.session) == replace(errand(), unasked=()), "в кадре - команда целиком"


# --- ответ: «да», «нет», другая реплика ------------------------------------------------------------------------------


def test_yes_runs_the_offered_plan_with_its_errands_without_the_model():
    """Сценарий владельца целиком: вопрос, «да» без вейка в окне, план, санузел с поручением, начальник с докладом.
    Модель после «да» зовут только ходы остановок и ход продолжения просьбы после вереницы - сам ответ решает код."""
    ports = Ports([Answer(errand(), "stub"), words(TOLD), words(DONE)])
    engine, (_asked, agg) = run_turns(ports, (HEARD, VOICE), ("да", PERFORM_ANSWER))
    assert agg.reason == TRIP_CONFIRMED
    assert without_continuation(ports.log) == [
        ("ask", HEARD), ("say", QUESTION),
        ("say", PLAN), ("go", "санузел"), ("ask", NOTE_1), ("say", TOLD),
        ("go", kn.APPROACH_TOOL), ("ask", NOTE_2), ("say", DONE),
    ]
    assert trip_ask.pending(engine.session) is None


@pytest.mark.parametrize("reply", ["давай", "Робот, да, поезжай", "да, в санузел", "конечно"])
def test_other_ways_to_say_yes_drive_too(reply):
    ports = Ports([Answer(one_trip(), "stub")])
    _engine, (_asked, agg) = run_turns(ports, (HEARD, VOICE), (reply, VOICE))
    assert went(ports) == ["санузел"] and len(ports.asked) == 1
    assert said(ports)[:2] == [QUESTION_ONE, "Загляну в санузел."], "план модели - после «да», до поездки"
    assert agg.reason == TRIP_CONFIRMED


@pytest.mark.parametrize("reply", ["нет", "нет, не надо", "отмена"])
def test_no_keeps_the_robot_in_place(reply):
    ports = Ports([Answer(one_trip(), "stub")])
    engine, (_asked, agg) = run_turns(ports, (HEARD, VOICE), (reply, PERFORM_ANSWER if reply == "нет" else VOICE))
    assert went(ports) == [] and said(ports) == [QUESTION_ONE, DECLINED] and len(ports.asked) == 1
    assert agg.reason == TRIP_DECLINED and trip_ask.pending(engine.session) is None


def test_another_phrase_drops_the_offer_and_goes_to_the_model():
    ports = Ports([Answer(one_trip(), "stub"), words("Семь вечера.")])
    engine, _ = run_turns(ports, (HEARD, VOICE), ("а который час", VOICE))
    assert ports.log == [("ask", HEARD), ("say", QUESTION_ONE), ("ask", "а который час"), ("say", "Семь вечера.")]
    assert trip_ask.pending(engine.session) is None and went(ports) == []


def test_answer_to_another_question_of_the_robot_does_not_take_the_offer():
    """«Да» в окне вопроса об имени - ответ ему: предложение ждёт своего ответа."""
    session = Session("personality")
    trip_ask.offer(session, one_trip(), "sp1")
    assert trip_ask.reply(session, "да", IDENTITY_ANSWER) is None
    assert trip_ask.pending(session) is not None


# --- кто едет без вопроса и кто не предлагает -------------------------------------------------------------------------


def test_operator_task_drives_without_asking():
    """Задание оператора (ТГ «передай личности»): подтверждать вслух некому - слово оператора и есть согласие."""
    ports = Ports([Answer(one_trip(), "stub")])
    engine, _ = run_turns(ports, (HEARD, kn.TASK_SOURCES[0]))
    assert went(ports) == ["санузел"] and QUESTION_ONE not in said(ports)
    assert trip_ask.pending(engine.session) is None


def test_who_may_offer_a_trip():
    """Предложить поездку может адресованная реплика Личности; подхват бэклога, ход на остановке маршрута и другие
    агенты - нет (у них мост повторяет запрос, как раньше)."""
    engine = engine_for(Ports([]))
    turn = engine_turn(engine, VOICE)
    assert trips_offered(turn, engine.session.snapshot)
    assert not trips_offered(engine_turn(engine, BACKLOG_PICKUP, pickup=True), engine.session.snapshot)
    assert not trips_offered(engine_turn(engine, kn.STOP_SOURCE), engine.session.snapshot)
    assert not trips_offered(turn, Session("telegram").snapshot)


def engine_turn(engine, source, pickup=False):
    from rob_box_dialog.turn import _Turn  # noqa: PLC0415 — ход как его собирает TurnEngine.run
    from rob_box_dialog.deadline import TurnDeadline  # noqa: PLC0415

    return _Turn("t1", 0, HEARD, source, TurnDeadline(60.0), pickup=pickup)


# --- окно ответа ------------------------------------------------------------------------------------------------------


class Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


def decided(session, text, t):
    return decide_in_session(Heard(text=text, t=t, source="respeaker", utterance_id="u1"), Backlog(), ROBOT_WAKE,
                             session.snapshot)


def test_yes_without_the_wake_is_an_answer_only_in_the_window_after_the_question():
    clock = Clock()
    session = Session("personality", clock=clock)
    trip_ask.offer(session, one_trip(), "sp1")
    assert decided(session, "да", clock.now + 1) == NotAddressed(NO_WAKE), "вопрос ещё звучит"
    trip_ask.spoken(session, "sp1", len(QUESTION_ONE))
    assert decided(session, "да", clock.now + 1) == Addressed("да", PERFORM_ANSWER, utterance_id="u1")
    late = clock.now + kn.IDENTITY_MIC_GRACE_S + kn.REPLY_WINDOW_S + 1
    assert decided(session, "да", late) == NotAddressed(NO_WAKE)
    assert decided(session, "поезжай", clock.now + 1) == NotAddressed(NO_WAKE), "без вейка - только да/нет"


def test_question_that_did_not_sound_takes_the_offer_away():
    session = Session("personality")
    trip_ask.offer(session, one_trip(), "sp1")
    trip_ask.spoken(session, "sp2", 30)
    assert session.snapshot.top(kn.TRIP_ASK_SCENE).payload["asked_at"] is None, "чужая реплика окна не открывает"
    trip_ask.spoken(session, "sp1", 0)
    assert trip_ask.pending(session) is None


def test_the_offer_expires():
    clock = Clock()
    session = Session("personality", clock=clock)
    trip_ask.offer(session, one_trip(), "sp1")
    trip_ask.spoken(session, "sp1", 20)
    clock.now += kn.IDENTITY_MIC_GRACE_S + kn.TRIP_ASK_KEEP_S + 0.1  # ответ с вейком - дольше окна без вейка
    assert trip_ask.pending(session) is None and trip_ask.reply(session, "да", VOICE) is None


@pytest.mark.parametrize("close", [
    lambda s: s.replace_epoch(),
    lambda s: s.push_scene("Identity", "code"),
    lambda s: s.push_scene("Silence", "user"),
    lambda s: s.set_pending_ask(Ask(text="Тебя как зовут?")),
    lambda s: s.reset(),
], ids=["stop", "robot_question", "silence", "model_question", "new_session"])
def test_stop_silence_and_new_questions_take_the_offer_away(close):
    session = Session("personality")
    trip_ask.offer(session, one_trip(), "sp1")
    close(session)
    assert trip_ask.pending(session) is None


def test_question_of_a_tool_takes_the_offer_away_and_the_offer_closes_the_tool_question():
    session = Session("personality")
    trip_ask.offer(session, one_trip(), "sp1")
    call = ToolCall("music_library", {"action": "delete", "track_id": "t-1"})
    asked = ActionResult("t1/0", 0, "personality", "music_library", kn.TOOL_CLASSES["music_library"], "rejected",
                         "needs_confirmation", {"track_id": "t-1", "title": "Кот и ёж"})
    tool_ask.note(session, (call,), (asked,))
    assert trip_ask.pending(session) is None and tool_ask.pending(session) is not None
    trip_ask.offer(session, one_trip(), "sp2")
    assert tool_ask.pending(session) is None and trip_ask.pending(session) is not None


# --- грамматика ответа и вопрос ---------------------------------------------------------------------------------------


@pytest.mark.parametrize("text, verdict", [
    ("да", True), ("ага", True), ("давай", True), ("да, поезжай", True), ("Робот, да, езжай", True),
    ("конечно", True), ("поехали", True), ("да, в санузел", True), ("да, к Петру Сергеевичу", True),
    ("нет", False), ("нет, не надо", False), ("не езжай", False), ("отмена", False),
    ("да, включи музыку", None), ("стоп", None), ("к Петру Сергеевичу", None), ("", None),
])
def test_answer_grammar(text, verdict):
    assert trip_ask.answer(text, errand(), ROBOT_WAKE) is verdict


def test_question_names_every_trip_in_order():
    assert trip_ask.question(errand()) == QUESTION
    nameless = parse({"actions": [{"tool": "navigate_to_coordinates", "args": {"x": 1.0, "y": 2.0}},
                                  {"tool": kn.APPROACH_TOOL, "args": {}}]})
    assert trip_ask.targets(nameless) == (kn.TRIP_ASK_PLACE, kn.TRIP_ASK_PERSON)


def test_offer_keeps_the_command_whole_through_the_frame():
    """Кадр несёт команду полями схемы (JSON для ``/dialog/session``): поручения и слова плана на месте."""
    session = Session("personality")
    trip_ask.offer(session, errand(), "sp1")
    back = trip_ask.pending(session)
    assert isinstance(back, Command) and back.unasked == ()
    assert [(a.tool, a.then) for a in back.actions] == [(TRIP, BRIEF), (kn.APPROACH_TOOL, REPORT)]
    assert back.speech == PLAN
