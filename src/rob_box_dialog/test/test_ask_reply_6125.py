"""Окно ответа на вопрос робота: ответ без «робот» - ход, а не бэклог (rob_box_project#6125, шаг 6).

Правило владельца (ТГ 13.12.2026 10:01Z): «юзаем всегда вейк за исключением когда робот сам что-то сказал и ждёт
ответа». До окна ответ без вейка на вопрос модели («А как зовут начальника?») и на «Скажи ещё раз?» кода уходил в
бэклог (17.12.2026 14:02Z: «ну да расскажи» через 7 с после «Скажи ещё раз?» - ``no_wake``). Окно не берёт фразу с
другой стороны и другим узнанным голосом: телевизор и разговор рядом остаются фоном.

LLM нет: ответы модели - заготовки, владельцы тулов - заглушки стенда остановок (``stop_stand``).
"""

import asyncio

import pytest

from rob_box_dialog import ask_reply, stop_talk
from rob_box_dialog import knowledge as kn
from rob_box_dialog import tools_view
from rob_box_dialog.address import (ASK_REPLY, NO_WAKE, PERFORM_ANSWER, VOICE, Addressed, NotAddressed,
                                    decide_in_session)
from rob_box_dialog.backlog import Backlog, Heard
from rob_box_dialog.command import Invalid, parse
from rob_box_dialog.session import Session, SpeakerRef
from rob_box_dialog.turn import Answer, settle
from rob_box_dialog_host.command_bridge import for_turn
from robot_wake_fixture import ROBOT_WAKE  # noqa: E402 - тестовый профиль робота
from stop_stand import Ports, engine_for, trip, without_continuation, words  # noqa: E402

HEARD = "Роббокс, из санузла сигаретами тянет - разберись и доложи начальнику"
QUESTION = "А как зовут начальника, которому доложить?"
ANSWER = "Пётр Сергеевич"
#: Литерал, а не сборка из каталога: ловит дрейф ``phrases/ru.yaml``.
SAY_AGAIN = "Не понял, как это сделать. Скажи ещё раз?"


class Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


def decided(session, text, t, doa=None, person_ref="", voice_s=0.0):
    heard = Heard(text=text, t=t, source="respeaker", utterance_id="u1", doa_deg=doa, person_ref=person_ref,
                  voice_s=voice_s)
    return decide_in_session(heard, Backlog(), ROBOT_WAKE, session.snapshot)


def asked(clock, speaker=None):
    session = Session("personality", clock=clock)
    session.set_speaker(speaker)
    ask_reply.offer(session, "sp1")
    return session


# --- что считается вопросом робота ------------------------------------------------------------------------------------


@pytest.mark.parametrize("raw, expected", [
    ({"ask": {"expects": "name", "text": QUESTION}}, True),
    ({"speech": "Доложу. А кто у вас начальник?"}, True),
    ({"speech": "Понял, доложу."}, False),
    ({"speech": "Еду?", "actions": [{"tool": "navigate_to_waypoint", "args": {"waypoint": "санузел"}}]}, False),
])
def test_a_question_of_the_robot_is_an_ask_or_a_question_mark_without_actions(raw, expected):
    assert ask_reply.asked(parse(raw)) is expected
    assert ask_reply.asked(for_turn(parse(raw))) is expected, "и после моста: ask без лица - голая речь"


# --- окно: от конца вопроса, REPLY_WINDOW_S ---------------------------------------------------------------------------


def test_an_answer_without_the_wake_is_a_turn_only_in_the_window_after_the_question():
    clock = Clock()
    session = asked(clock)
    assert decided(session, ANSWER, clock.now + 1) == NotAddressed(NO_WAKE), "вопрос ещё звучит"
    ask_reply.spoken(session, "sp1", len(QUESTION))
    assert decided(session, ANSWER, clock.now + 1) == Addressed(ANSWER, ASK_REPLY, utterance_id="u1")
    late = clock.now + kn.IDENTITY_MIC_GRACE_S + kn.REPLY_WINDOW_S + 1
    assert decided(session, ANSWER, late) == NotAddressed(NO_WAKE)


def test_a_question_that_did_not_sound_opens_no_window():
    clock = Clock()
    session = asked(clock)
    ask_reply.spoken(session, "sp2", 30)
    assert decided(session, ANSWER, clock.now + 1) == NotAddressed(NO_WAKE), "чужая реплика окна не открывает"
    ask_reply.spoken(session, "sp1", 0)
    assert session.snapshot.top(kn.ASK_REPLY_SCENE) is None


def test_no_spoken_reply_no_window():
    session = Session("personality")
    ask_reply.offer(session, None)
    assert session.snapshot.top(kn.ASK_REPLY_SCENE) is None


# --- окно не берёт чужую фразу ----------------------------------------------------------------------------------------


@pytest.mark.parametrize("doa, person_ref, voice_s, answer", [
    (None, "", 0.0, True),          # направления нет - не противоречие
    (15.0, "", 0.0, True),          # та же сторона
    (120.0, "", 0.0, False),        # с другой стороны - телевизор, разговор рядом
    (None, "p1", 3.0, True),        # тот же узнанный голос
    (None, "p2", 3.0, False),       # другой узнанный голос
    (None, "p2", 0.5, True),        # голос короткой фразы не узнать - не противоречие
])
def test_the_window_takes_only_the_one_who_was_asked(doa, person_ref, voice_s, answer):
    clock = Clock()
    session = asked(clock, SpeakerRef(person_ref="p1", azimuth_deg=0.0))
    ask_reply.spoken(session, "sp1", len(QUESTION))
    expected = Addressed(ANSWER, ASK_REPLY, utterance_id="u1") if answer else NotAddressed(NO_WAKE)
    assert decided(session, ANSWER, clock.now + 1, doa, person_ref, voice_s) == expected


def test_a_code_question_keeps_its_own_window():
    """«Удалить «X»?», «Поехать: санузел?» - у них свой кадр и своё «да»/«нет»: окно вопроса робота не ставится."""
    session = Session("personality")
    session.push_scene(kn.TOOL_ASK_SCENE, "code", ttl_s=30.0)
    ask_reply.offer(session, "sp1")
    assert session.snapshot.top(kn.ASK_REPLY_SCENE) is None


def test_the_window_is_announced_to_the_microphone_when_the_question_sounded():
    """``/dialog/reply_window`` для ``stt_node``: без него короткий ответ сразу за вопросом отсеется как эхо."""
    clock = Clock()
    session = Session("personality", clock=clock)
    heard_windows = []
    stop_talk.watch(session, heard_windows.append)
    ask_reply.offer(session, "sp1")
    assert heard_windows == [], "вопрос звучит - окна нет"
    ask_reply.spoken(session, "sp1", len(QUESTION))
    assert heard_windows == [kn.REPLY_WINDOW_S + kn.STOP_REPLY_STT_LAG_S]
    ask_reply.close(session)
    assert heard_windows[-1] == 0.0


# --- ход: вопрос модели и «Скажи ещё раз?» кода открывают окно, ответ его закрывает -----------------------------------


def run(ports, *turns, session=None):
    async def main():
        engine = engine_for(ports, session)
        for text, source in turns:
            await engine.run(Addressed(text, source))
            await settle(engine)
            await asyncio.sleep(0)
        return engine

    return asyncio.run(main())


def test_the_model_question_opens_the_window_and_the_answer_closes_it():
    ports = Ports([Answer(for_turn(parse({"ask": {"expects": "name", "text": QUESTION}})), "stub")])
    session = run(ports, (HEARD, VOICE)).session
    assert ("say", QUESTION) in ports.log
    frame = session.snapshot.top(kn.ASK_REPLY_SCENE)
    assert frame is not None and frame.payload["asked_at"] is not None, "вопрос отзвучал - окно открыто"
    assert decided(session, ANSWER, session.now() + 1) == Addressed(ANSWER, ASK_REPLY, utterance_id="u1")

    ports.answers.append(Answer(parse({"speech": "Понял, доложу Петру Сергеевичу."}), "stub"))
    run(ports, (ANSWER, ASK_REPLY), session=session)
    assert session.snapshot.top(kn.ASK_REPLY_SCENE) is None, "ответ закрыл окно"


def test_the_owners_scene_the_answer_in_the_window_offers_the_whole_plan(monkeypatch):
    """Сцена владельца (стенд HIL 18.12.2026 07:14Z): «разберись и доложи начальнику» → «Как зовут начальника?» →
    «Пётр Сергеевич» без «робот» в окне - ход, а не бэклог: план модели (санузел с осмотром, поиск начальника с
    докладом) - вопросом «Поехать: …?», «да» исполняет его целиком - осмотр и доклад на месте."""
    tools_for = tools_view.tools_for  # поиск знакомого у робота открыт (#6157), в каталоге пакета скрыт
    monkeypatch.setattr(tools_view, "tools_for", lambda spec, owners=None: (*tools_for(spec, owners), kn.FIND_TOOL))
    for name in ("STOP_REPLY_WINDOW_S", "STOP_REPLY_WINDOW_AFTER_WORDS_S", "STOP_REPLY_STT_LAG_S"):
        monkeypatch.setattr(kn, name, 0.0)  # на остановках никто не отвечает - окно в один шаг опроса
    brief, report = "Глянь, курит ли там кто.", "Доложи, что было в санузле."
    plan = parse({"speech": "Загляну в санузел, потом доложу.", "actions": [
        trip("санузел", brief),
        {"tool": kn.FIND_TOOL, "args": {"name": ANSWER}, kn.STOP_BRIEF_FIELD: report},
    ]})
    ports = Ports([Answer(for_turn(parse({"ask": {"expects": "name", "text": QUESTION}})), "stub"),
                   Answer(plan, "stub"), words("Здесь не курят."), words("Пётр Сергеевич, в санузле курили.")])
    session = run(ports, (HEARD, VOICE)).session
    assert decided(session, ANSWER, session.now() + 1) == Addressed(ANSWER, ASK_REPLY, utterance_id="u1")
    run(ports, (ANSWER, ASK_REPLY), ("да", PERFORM_ANSWER), session=session)
    offer = "Поехать: санузел, потом Пётр Сергеевич? Скажи «да» — поеду."
    log = without_continuation(ports.log)  # после вереницы - ход продолжения просьбы (rob_box_project#6270)
    assert log[log.index(("say", offer)) + 1:] == [
        ("say", "Загляну в санузел, потом доложу."), ("go", "санузел"),
        ("ask", kn.STOP_NOTE.format(place="санузел", brief=brief)), ("say", "Здесь не курят."),
        ("go", kn.FIND_TOOL), ("ask", kn.STOP_NOTE.format(place=ANSWER, brief=report)),
        ("say", "Пётр Сергеевич, в санузле курили."),
    ]


def test_a_reply_without_a_question_opens_no_window():
    ports = Ports([Answer(parse({"speech": "Понял, доложу."}), "stub")])
    session = run(ports, (HEARD, VOICE)).session
    assert session.snapshot.top(kn.ASK_REPLY_SCENE) is None


def test_say_again_of_the_code_opens_the_window():
    """Ответ модели не прошёл проверку и после повтора - «Не понял, как это сделать. Скажи ещё раз?»: человек повторит
    просьбу без «робот» (17.12.2026 14:02Z «ну да расскажи» ушло в бэклог)."""
    ports = Ports([Answer(Invalid("unknown_field", "actions[]: say"), "stub")])
    session = run(ports, (HEARD, VOICE)).session
    assert ("say", SAY_AGAIN) in ports.log
    frame = session.snapshot.top(kn.ASK_REPLY_SCENE)
    assert frame is not None and frame.payload["asked_at"] is not None
