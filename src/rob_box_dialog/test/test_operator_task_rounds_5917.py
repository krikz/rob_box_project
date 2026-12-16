"""Ведение задания оператора (rob_box_project#5917): маршрут задания кончился - задание продолжается.

Стенд 16.12.2026 15:28-15:46Z, владелец в шлеме: «ездит, ищет людей, должен найти десять лиц и каждому что-нибудь».
Личность делала первую часть задания одной вереницей и на этом считала его сделанным: «поехал с 3-4 раза»,
«задание было кривое и нифига не происходило». Теперь вереница хода задания (реплика ``source=operator``), что
кончилась сама, - повод для хода продолжения: реплика в нём - пометка кода ``knowledge.TASK_NOTE``, модель делает
следующую часть или ``passed``. Продолжений - не больше ``knowledge.TASK_ROUNDS_MAX``.

LLM нет: ответы модели - заготовки, владельцы - заглушки (``stop_stand``).
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, parse
from rob_box_dialog.tools_view import motion_named
from rob_box_dialog.turn import (Answer, ChainRun, TurnDeadline, _Turn, mark_task, may_pass, settle, slice_text,
                                 task_goes_on)
from stop_stand import Ports, engine_for, trip  # noqa: E402

TASK = ("Задание от оператора: РОЛЬ: ты кот Бегемот. ШАГИ: объезжай точки этажа, находи людей и каждому говори "
        "комплимент. КОНЕЦ: когда поговоришь с десятью людьми.")
NOTE_HEAD = kn.TASK_NOTE.split("{")[0]


@pytest.fixture(autouse=True)
def _short_reply_windows(monkeypatch):
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


def route(*names):
    return Answer(parse({"actions": [trip(name) for name in names]}), "stub")


def done():
    return Answer(Command(passed="nothing_to_say"), "stub")


def run(text, source, answers, outcome=None):
    ports = Ports(answers, outcome=outcome)

    async def main():
        engine = engine_for(ports)
        await engine.run(Addressed(text, source))
        await settle(engine)
        return engine

    return ports, asyncio.run(main())


def asked(ports):
    return [line for kind, line in ports.log if kind == "ask"]


def gone(ports):
    return [name for kind, name in ports.log if kind == "go"]


def test_operator_task_goes_on_after_its_route_until_the_model_says_done():
    ports, _ = run(TASK, "operator", [route("столовая", "библиотека"), route("холл", "аудитория 102"), done()])
    assert gone(ports) == ["столовая", "библиотека", "холл", "аудитория 102"]
    notes = asked(ports)
    assert len(notes) == 3 and not ports.answers
    assert notes[1].startswith(NOTE_HEAD) and "продолжение 1 из 3" in notes[1]
    assert notes[2].startswith(NOTE_HEAD) and "продолжение 2 из 3" in notes[2]


def test_task_continuations_stop_at_the_limit():
    answers = [route("холл", "столовая")] + [route(f"точка {n}", f"точка {n}б") for n in range(kn.TASK_ROUNDS_MAX)]
    ports, _ = run(TASK, "operator", answers)
    assert len(asked(ports)) == 1 + kn.TASK_ROUNDS_MAX and not ports.answers
    assert len(gone(ports)) == 2 * (1 + kn.TASK_ROUNDS_MAX)


def test_a_failed_trip_is_told_in_the_note_and_the_task_goes_on():
    """Слово владельца 16.12 15:05Z: поездка не удалась - задание доигрывается, а не обрывается молча."""
    ports, _ = run(TASK, "operator", [route("двести третья аудитория", "холл"), done()],
                   outcome={"двести третья аудитория": ("rejected", "unknown_target")})
    notes = asked(ports)
    assert len(notes) == 2 and notes[1].startswith(NOTE_HEAD)
    assert "двести третья аудитория" in notes[1]


def test_a_route_asked_by_voice_is_not_an_operator_task():
    ports, _ = run("Робот, съезди в столовую и в библиотеку", VOICE, [route("столовая", "библиотека")])
    assert len(asked(ports)) == 1 and gone(ports) == ["столовая", "библиотека"]


def test_the_continuation_turn_may_pass():
    class _Turn:
        pickup = False
        source = kn.TASK_SOURCE

    assert may_pass(_Turn())
    assert kn.TASK_SOURCE in kn.CHAIN_QUIET_SOURCES and kn.TASK_SOURCES == ("operator", kn.TASK_SOURCE)


# --- новое задание или уточнение заменяет прежнее: его вереница больше не продолжается ------------------------------


class _Held(Ports):
    """Первая поездка ждёт события теста: пока она едет, приходит новое задание оператора."""

    def __init__(self, answers):
        super().__init__(answers)
        self.gate, self.reached, self.trips = asyncio.Event(), asyncio.Event(), 0

    async def execute(self, actions, snapshot, turn_id):
        if any(call.tool == "navigate_to_waypoint" for call in actions):
            self.trips += 1
            if self.trips == 1:
                self.reached.set()
                await self.gate.wait()
        return await super().execute(actions, snapshot, turn_id)


def test_a_new_task_replaces_the_old_one_and_only_the_new_one_goes_on():
    ports = _Held([route("столовая", "библиотека"), route("холл", "вахта"), done()])

    async def main():
        engine = engine_for(ports)
        await engine.run(Addressed(TASK, "operator"))
        await ports.reached.wait()
        await engine.run(Addressed("Уточнение к заданию от оператора: езжай в холл и на вахту.", "operator"))
        ports.gate.set()
        await settle(engine)
        return engine

    engine = asyncio.run(main())
    notes = asked(ports)
    assert engine.task_gen == 2
    # задание, уточнение, одно продолжение - уточнения; прежнее задание не продолжалось
    assert len(notes) == 3 and notes[2].startswith(NOTE_HEAD) and "продолжение 1 из 3" in notes[2]
    assert not ports.answers


def test_task_goes_on_only_for_the_latest_task():
    class _Snap:
        epoch = 0

        def top(self, name):
            return None

    engine = type("E", (), {"task_gen": 2, "session": type("S", (), {"snapshot": _Snap()})()})()
    old = ChainRun(_Turn("t1", 0, TASK, "operator", TurnDeadline(10.0), task_gen=1))
    new = ChainRun(_Turn("t2", 0, TASK, "operator", TurnDeadline(10.0), task_gen=2))
    assert not task_goes_on(engine, old) and task_goes_on(engine, new)


# --- срез хода продолжения - по словам задания: «объезжай точки» открывает тулы движения и в продолжении -----------


def offered(ports):
    """Тулы среза каждого хода модели по порядку."""
    return [tools for _messages, tools in ports.asked]


def test_the_continuation_slice_has_the_trips_the_task_asked_for():
    """Пометка кода ``TASK_NOTE`` глагола езды не несёт: с итогом «Готово. Доехал: …» продолжение ехать не могло."""
    ports, _ = run(TASK, "operator", [route("столовая", "библиотека"), route("холл", "вахта"), done()])
    task, first, second = offered(ports)
    assert "navigate_to_waypoint" in task
    assert "navigate_to_waypoint" in first and "navigate_to_waypoint" in second
    assert not motion_named(asked(ports)[1]), "сама пометка движения не называет - его называет задание"


def test_an_amendment_keeps_the_task_words_in_the_slice():
    ports = _Held([route("столовая", "библиотека"), route("холл", "вахта"), done()])

    async def main():
        engine = engine_for(ports)
        await engine.run(Addressed(TASK, "operator"))
        await ports.reached.wait()
        await engine.run(Addressed(f"{kn.TASK_AMEND_HEAD} на каждой точке показывай победу.", "operator"))
        ports.gate.set()
        await settle(engine)
        return engine

    engine = asyncio.run(main())
    assert engine.task_words.startswith(TASK) and engine.task_words.endswith("показывай победу.")
    amendment = offered(ports)[1]
    assert "navigate_to_waypoint" in amendment, "уточнение без глагола езды - всё ещё задание объезжать точки"


def test_slice_words_of_a_task_turn():
    note = kn.TASK_NOTE.format(round=1, limit=3, summary="Готово. Доехал: холл.")
    plain = _Turn("t1", 0, "Робот, привет", "voice", TurnDeadline(10.0))
    task = _Turn("t2", 0, TASK, "operator", TurnDeadline(10.0), task_text=TASK)
    going_on = _Turn("t3", 0, note, kn.TASK_SOURCE, TurnDeadline(10.0), task_text=TASK)
    assert slice_text(plain) == "Робот, привет" and slice_text(task) == TASK
    assert slice_text(going_on) == f"{TASK}\n{note}"


def test_a_new_task_replaces_the_task_words_and_an_amendment_adds_to_them():
    engine = type("E", (), {"task_gen": 0, "task_words": ""})()
    lone = _Turn("t0", 0, f"{kn.TASK_AMEND_HEAD} громче.", "operator", TurnDeadline(10.0))
    mark_task(engine, lone)
    assert lone.task_text == f"{kn.TASK_AMEND_HEAD} громче.", "уточнять нечего - уточнение и есть задание"
    first = _Turn("t1", 0, TASK, "operator", TurnDeadline(10.0))
    mark_task(engine, first)
    amend = _Turn("t2", 0, f"{kn.TASK_AMEND_HEAD} громче.", "operator", TurnDeadline(10.0))
    mark_task(engine, amend)
    assert first.task_text == TASK and amend.task_text == f"{TASK}\n{kn.TASK_AMEND_HEAD} громче."
    new = _Turn("t3", 0, "Задание от оператора: спой песню.", "operator", TurnDeadline(10.0))
    mark_task(engine, new)
    assert new.task_text == engine.task_words == "Задание от оператора: спой песню."
    voice = _Turn("t4", 0, "Робот, привет", "voice", TurnDeadline(10.0))
    mark_task(engine, voice)
    assert voice.task_text == "" and engine.task_gen == 4
