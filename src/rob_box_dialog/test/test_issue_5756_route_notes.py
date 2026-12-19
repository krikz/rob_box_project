"""Записная книжка маршрута: на остановке память - записи робота о местах и людях (rob_box_project#5756, шаг 2в).

Слово владельца (TG 14.12.2026 21:29Z): «Можно для теста уже положить память. Об успешных продажах и кто что говорил
и кто хамил, но ты как коммивояжёр должен идти и обрабатывать клиентов». Память о людях в ядре привязана к
собеседнику по голосу, а на остановке маршрута собеседника-голоса нет: людей в кабинете робот знает по камере. Здесь
тулы памяти ходов на остановке пишут и читают записную книжку робота (``knowledge.ROUTE_NOTES_PERSON``), а записи об
этом месте код читает сам - до первого вызова модели.

LLM нет: ответы модели - заготовки, владельцы - заглушки (``stop_stand``).
"""

import asyncio

import pytest

from rob_box_dialog import action_chain as ac
from rob_box_dialog import knowledge as kn
from rob_box_dialog import memory
from rob_box_dialog.address import VOICE, Addressed, decide_in_session
from rob_box_dialog.backlog import Backlog, Heard
from rob_box_dialog.command import Command, ToolCall, parse
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session, SpeakerRef
from rob_box_dialog.turn import Answer, notes_side, settle
from robot_wake_fixture import ROBOT_WAKE  # noqa: E402 — тестовый профиль робота
from stop_stand import LOOK, PASSED, Ports, asks, engine_for, look, trip, until, words  # noqa: E402 — стенд рядом

ORDER = "Робот, объедь кабинеты и предложи всем печенье, применяй прошлый опыт продаж"
BRIEF = "Предложи печенье тем, кто в кабинете."
PITCH = "Здравствуйте! Печенье к чаю не желаете?"
NOTE_101 = "кабинет 101: Странник в прошлый раз нахамил - «отстань, железяка»; преподаватель взял две пачки овсяного"
NOTE_HALL = "холл: Усатый наблюдатель торговался и купил со скидкой"
NOTES = {"кабинет 101": [NOTE_101], "холл": [NOTE_HALL]}
SAVE = "memory_save"
READ = kn.ROUTE_NOTES_READ_TOOL
SASHA = SpeakerRef(person_ref="p-sasha", name="Саша", name_state="confirmed")


@pytest.fixture(autouse=True)
def _no_reply_windows(monkeypatch):
    """Никто не отвечает роботу, кроме тестов, что открывают окно сами."""
    set_windows(monkeypatch, 0.0)
    monkeypatch.setattr(kn, "STOP_SPEECH_POLL_S", 0.01)


def set_windows(monkeypatch, seconds):
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", seconds)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", seconds)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


def route(*names):
    return Answer(parse({"actions": [trip(name, BRIEF) for name in names]}), "stub")


def saving(fact, speech=None, person=None):
    """Ответ модели: записать факт (и, может быть, сказать слова)."""
    args = {"fact": fact}
    if person is not None:
        args[kn.PERSON_ARG] = person
    raw = {"actions": [{"tool": SAVE, "args": args}]}
    if speech:
        raw["speech"] = speech
    return Answer(parse(raw), "stub")


def drive(ports, session=None, order=ORDER):
    async def main():
        engine = engine_for(ports, session)
        await engine.run(Addressed(order, VOICE))
        await asyncio.wait_for(settle(engine), 5.0)
        return engine

    return asyncio.run(main())


def asked(place):
    """Аргументы чтения записной книжки кодом: имя точки и сколько записей."""
    return {"query": place, "limit": kn.ROUTE_NOTES_READ_LIMIT}


def request(ports, n):
    """Последнее сообщение запроса номер ``n``: снимок хода и реплика."""
    return ports.asked[n][0][-1]["content"]


# --- чтение: записи об этом месте - до первого вызова модели -------------------------------------------------------


def test_stop_turn_gets_the_notes_about_the_place_before_the_model_is_called():
    ports = Ports([route("кабинет 101", "холл"), words(PITCH), words(PITCH)], notes=NOTES)
    drive(ports)
    assert ports.memory == [(READ, asked("кабинет 101"), kn.ROUTE_NOTES_PERSON),
                            (READ, asked("холл"), kn.ROUTE_NOTES_PERSON)]
    assert kn.ROUTE_NOTES_READ_LIMIT > 5, "тул по умолчанию отдаёт пять записей - о месте их копится больше"
    first, second = request(ports, 1), request(ports, 2)
    assert NOTE_101 in first and NOTE_HALL not in first, "в кабинете 101 - записи о кабинете 101"
    assert NOTE_HALL in second
    assert f'"query":"кабинет 101"}},"{kn.THIS_TURN_FIELD}":true' in first, "исход чтения - этого хода"
    assert f'"query":"кабинет 101"}},"{kn.THIS_TURN_FIELD}":true' not in second, "а в холле он уже прошлый"
    assert first.endswith(kn.STOP_NOTE.format(place="кабинет 101", brief=BRIEF)), "реплика хода - по-прежнему пометка"


def test_nothing_written_about_the_place_is_an_honest_empty_result():
    ports = Ports([route("столовая"), words(PITCH)], notes=NOTES)
    drive(ports)
    assert ports.memory == [(READ, asked("столовая"), kn.ROUTE_NOTES_PERSON)]
    assert NOTE_101 not in request(ports, 1) and '"results":[],"total":0' in request(ports, 1)


def test_trip_by_coordinates_has_no_place_to_look_up():
    cmd = parse({"actions": [{"tool": "navigate_to_coordinates", "args": {"x": 1.0, "y": 2.0},
                              kn.STOP_BRIEF_FIELD: BRIEF}, trip("холл")]})
    ports = Ports([Answer(cmd, "stub"), words(PITCH)], notes=NOTES)
    drive(ports)
    assert ports.memory == [], "у точки без имени искать нечем; у поездки без поручения хода остановки нет"


def test_product_without_the_memory_tool_reads_nothing(neutral_core):
    ports = Ports([route("кабинет 101"), words(PITCH)], notes=NOTES)
    drive(ports)
    assert ports.memory == [] and len(asks(ports)) == 2, "хода остановки это не отменяет"


def test_failed_memory_does_not_cancel_the_stop_turn():
    """Память отказала: ход остановки идёт без записей, робот всё равно говорит."""
    class Broken(Ports):
        def remember(self, call, snapshot, ref, cls):
            self.memory.append((call.tool, dict(call.args), memory.memory_owner(snapshot)))
            return ActionResult(ref, snapshot.epoch, snapshot.agent, call.tool, cls, "failed", "db_locked")

    ports = Broken([route("кабинет 101"), words(PITCH)], notes=NOTES)
    drive(ports)
    assert [text for kind, text in ports.log if kind == "say"][-1] == PITCH
    assert "db_locked" in request(ports, 1), "отказ памяти модель видит как есть"


def test_looked_and_saw_nobody_the_robot_keeps_silent_with_notes_read():
    """Главный путь пустого кабинета: записи прочитаны, камера никого не показала, модель молчит - код за неё не
    говорит и записи вслух не читает."""
    silent = Answer(Command(passed="nothing_to_say"), "stub")
    ports = Ports([route("кабинет 101"), look(), silent], notes=NOTES, seen={"people": []})
    drive(ports)
    said = [text for kind, text in ports.log if kind == "say"]
    assert len(said) == 2 and NOTE_101 not in " ".join(said), "звучали только план и итог вереницы"
    assert ("look", LOOK) in ports.log


# --- владелец памяти на остановке - записная книжка, а не собеседник ---------------------------------------------------


def test_memory_of_a_stop_turn_is_the_notebook_even_when_a_person_is_in_the_session():
    """В сессии есть узнанный по голосу человек (он дал задание), но запись на остановке - не факт о нём."""
    session = Session("personality")
    session.set_speaker(SASHA)
    fact = "кабинет 101: взяли три пачки, просили приходить по пятницам"
    ports = Ports([route("кабинет 101"), saving(fact, speech="Спасибо за покупку!")], notes=NOTES)
    drive(ports, session)
    assert ports.memory[-1] == (SAVE, {"fact": fact}, kn.ROUTE_NOTES_PERSON)
    assert [text for kind, text in ports.log if kind == "say"][-1] == "Спасибо за покупку!", "«Запомнил.» не звучит"


def test_usual_turn_of_the_same_session_keeps_the_memory_of_the_person():
    async def main():
        session = Session("personality")
        session.set_speaker(SASHA)
        ports = Ports([saving("Саша любит овсяное печенье", speech="Запомнил.")], notes=NOTES)
        engine = engine_for(ports, session)
        await engine.run(Addressed("Робот, запомни: я люблю овсяное печенье", VOICE))
        return ports

    ports = asyncio.run(main())
    assert ports.memory == [(SAVE, {"fact": "Саша любит овсяное печенье"}, "p-sasha")]


def test_notes_side_changes_only_the_turns_at_a_stop():
    snap = Session("personality").snapshot

    def turn(source):
        return type("T", (), {"source": source})()

    for source in kn.STOP_SOURCES:
        assert memory.memory_owner(notes_side(turn(source), snap)) == kn.ROUTE_NOTES_PERSON
    assert notes_side(turn(VOICE), snap) is snap


def test_person_written_by_the_model_is_replaced_by_the_notebook():
    """Что бы модель ни написала в аргументе собеседника, запись идёт в записную книжку (``memory.bind_person``)."""
    snap = notes_side(type("T", (), {"source": kn.STOP_SOURCE})(), Session("personality").snapshot)
    bound = memory.bind_person(ToolCall(SAVE, {"fact": "x", kn.PERSON_ARG: "p-sasha"}), snap)
    assert bound[kn.PERSON_ARG] == kn.ROUTE_NOTES_PERSON
    assert kn.ROUTE_NOTES_PERSON == "route_notes", "ключ записей в базе памяти: менять - значит потерять записи"
    assert kn.ROUTE_NOTES_READ_TOOL == "memory_search" and kn.ROUTE_NOTES_READ_TOOL in kn.PERSON_SCOPED_TOOLS


def test_reply_at_a_stop_writes_to_the_notebook_without_a_known_voice(monkeypatch):
    """Человек в кабинете по голосу не узнан - в обычном ходе память отказала бы (``no_person``). На остановке
    запись идёт в записную книжку, и смена собеседника сессии за время хода её не отменяет."""
    async def main():
        set_windows(monkeypatch, 5.0)
        fact = "кабинет 101: на диете, сладкое не берут; спрашивали печенье без сахара"
        ports = Ports([route("кабинет 101"), words(PITCH), saving(fact, speech="Понял, в следующий раз привезу!")],
                      notes=NOTES)
        engine = engine_for(ports)
        await engine.run(Addressed(ORDER, VOICE))
        assert await until(lambda: engine.session.snapshot.top(kn.STOP_TALK_SCENE) is not None)
        heard = Heard(text="Мы на диете, нам бы без сахара", t=engine.session.now(), utterance_id="u1")
        decision = decide_in_session(heard, Backlog(), ROBOT_WAKE, engine.session.snapshot)
        set_windows(monkeypatch, 0.0)
        await engine.run(decision)
        await asyncio.wait_for(settle(engine), 5.0)
        return fact, ports

    fact, ports = asyncio.run(main())
    assert ports.memory[-1] == (SAVE, {"fact": fact}, kn.ROUTE_NOTES_PERSON)


def test_notes_are_not_shown_to_a_person_in_a_usual_turn_but_stay_for_the_next_stop():
    """Исход чтения записной книжки - не память о собеседнике: в его ходе в ``recent_actions`` его нет."""
    async def main():
        session = Session("personality")
        session.set_speaker(SASHA)
        ports = Ports([route("кабинет 101", "холл"), words(PITCH), words(PITCH), PASSED, words("Объехал.")],
                      notes=NOTES)
        engine = engine_for(ports, session)
        await engine.run(Addressed(ORDER, VOICE))
        await asyncio.wait_for(settle(engine), 5.0)
        await engine.run(Addressed("Робот, как съездил?", VOICE))
        return ports

    ports = asyncio.run(main())
    assert NOTE_101 in request(ports, 2), "на следующей остановке прошлые записи маршрута видны"
    assert NOTE_101 not in request(ports, 4) and NOTE_HALL not in request(ports, 4), "ход человека - после продолжения"


# --- промпт и вереница ------------------------------------------------------------------------------------------------


def test_prompt_rule_of_the_stop_tells_about_the_notebook():
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == "stop"]
    assert f"`{SAVE}`" in rule.text and f"`{READ}`" in rule.text and "`recent_actions`" in rule.text
    assert "not a ban" in rule.text, "записи - опыт, а не запрет: нахамивших тоже обрабатываем"


def test_step_label_is_the_query_of_the_notebook():
    step = ac.chain_of(parse({"actions": [trip("кабинет 101", BRIEF), trip("холл")]}).actions).steps[0]
    assert ac.step_label(step.call) == "кабинет 101"
