"""На «Поехать: …?» отвечают с вейком дольше окна без вейка (rob_box_project#6159).

Стенд HIL 18.12.2026 10:43Z (ядро 0.7.145): «Поехать: санузел, потом Пётр Сергеевич? Скажи «да» — поеду.» → «Да.» через
20 с после конца вопроса: окно ответа без вейка (``REPLY_WINDOW_S``) уже закрыто - бэклог. «Роббокс, да.» через 2 мин -
голый вейк («да» - заполнитель), подхват бэклога, а предложения уже нет: модель снова позвала поездку вне среза -
«Не понял, как это сделать. Скажи ещё раз?».

Теперь кадр предложения живёт ``TRIP_ASK_KEEP_S`` после вопроса, и «робот, да» в этом окне - ответ
(``PERFORM_ANSWER``), а не подхват; «да» без вейка - по-прежнему только в окне ``REPLY_WINDOW_S``. Следующая
адресованная реплика предложение снимает, как и раньше (``trip_ask.reply``).

LLM нет: ответы модели - заготовки, владельцы тулов - заглушки стенда остановок (``stop_stand``).
"""

import asyncio
from dataclasses import replace

from rob_box_dialog import knowledge as kn
from rob_box_dialog import trip_ask
from rob_box_dialog.address import NO_WAKE, PERFORM_ANSWER, VOICE, Addressed, NotAddressed, decide_in_session
from rob_box_dialog.backlog import Backlog, Heard
from rob_box_dialog.command import parse
from rob_box_dialog.session import Session
from rob_box_dialog.turn import TRIP_CONFIRMED, Answer, settle
from robot_wake_fixture import ROBOT_WAKE  # noqa: E402 — тестовый профиль робота
from stop_stand import TRIP, Ports, engine_for, trip  # noqa: E402

HEARD = "Роббокс, из санузла сигаретами тянет — разберись и доложи начальнику"
#: Литерал, а не сборка из каталога: ловит дрейф ``phrases/ru.yaml``.
QUESTION = "Поехать: санузел? Скажи «да» — поеду."
LATE_NO_WAKE = kn.IDENTITY_MIC_GRACE_S + kn.REPLY_WINDOW_S + 3.0


class Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


def one_trip():
    return replace(parse({"speech": "Загляну в санузел.", "actions": [trip("санузел")]}), unasked=(TRIP,))


def heard(text, t):
    return Heard(text=text, t=t, source="respeaker", utterance_id="u1")


def asked(clock):
    """Предложение прозвучало: окно ответа - от конца вопроса (``trip_ask.spoken``)."""
    session = Session("personality", clock=clock)
    trip_ask.offer(session, one_trip(), "sp1")
    trip_ask.spoken(session, "sp1", len(QUESTION))
    return session


def test_yes_with_the_wake_answers_after_the_window_without_it():
    clock = Clock()
    session = asked(clock)
    backlog = Backlog()
    late = clock.now + LATE_NO_WAKE
    clock.now = late
    assert decide_in_session(heard("да", late), backlog, ROBOT_WAKE, session.snapshot) == NotAddressed(NO_WAKE), \
        "без вейка - только в окне вопроса, как раньше"
    assert decide_in_session(heard("Робот, да", late), backlog, ROBOT_WAKE, session.snapshot) == \
        Addressed("да", PERFORM_ANSWER, utterance_id="u1"), "с вейком - ответ, а не голый вейк и подхват"


def test_the_offer_lives_for_the_answer_with_the_wake_and_then_expires():
    clock = Clock()
    session = asked(clock)
    clock.now += kn.IDENTITY_MIC_GRACE_S + kn.TRIP_ASK_KEEP_S - 1.0
    assert trip_ask.pending(session) is not None
    clock.now += 2.0
    assert trip_ask.pending(session) is None
    later = clock.now
    assert decide_in_session(heard("Робот, да", later), Backlog(), ROBOT_WAKE, session.snapshot) != \
        Addressed("да", PERFORM_ANSWER, utterance_id="u1"), "окно ответа с вейком кончилось - не ответ"


def test_the_stand_scene_late_yes_with_the_wake_drives():
    """Стенд 10:43Z целиком: вопрос, «Да.» без вейка поздно - бэклог, «Роббокс, да.» - согласие, поездка - кодом."""

    async def main():
        clock = Clock()
        ports = Ports([Answer(one_trip(), "stub")])
        engine = engine_for(ports, Session("personality", clock=clock))
        await engine.run(Addressed(HEARD, VOICE))
        await settle(engine)
        for _ in range(3):  # конец реплики вопроса (стенд: отзвучала сразу) - окно ответа открыто
            await asyncio.sleep(0)
        assert ("say", QUESTION) in ports.log
        assert engine.session.snapshot.top(kn.TRIP_ASK_SCENE).payload["asked_at"] is not None
        backlog = Backlog()
        clock.now += LATE_NO_WAKE
        late = decide_in_session(heard("Да.", clock.now), backlog, ROBOT_WAKE, engine.session.snapshot)
        assert late == NotAddressed(NO_WAKE)
        backlog.add(heard("Да.", clock.now))
        clock.now += 90.0
        decision = decide_in_session(heard("Роббокс, да.", clock.now), backlog, ROBOT_WAKE, engine.session.snapshot)
        assert isinstance(decision, Addressed) and decision.source == PERFORM_ANSWER and not decision.pickup
        agg = await engine.run(decision)
        await settle(engine)
        return ports, agg, engine

    ports, agg, engine = asyncio.run(main())
    assert agg.reason == TRIP_CONFIRMED
    assert [row[1] for row in ports.log if row[0] == "go"] == ["санузел"] and len(ports.asked) == 1
    assert trip_ask.pending(engine.session) is None
