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
from rob_box_dialog.turn import Answer, may_pass, settle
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
