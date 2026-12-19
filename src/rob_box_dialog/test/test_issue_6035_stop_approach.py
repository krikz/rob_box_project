"""Подъезд к человеку в ходе остановки маршрута (rob_box_project#6035; согласовано с vector 16.12.2026 20:07Z).

Задание владельца личности «кот Бегемот»: объехать точки, подъехать к людям, поговорить. Ход остановки (``[приехал: …]``)
тулов движения не видел - дальше везёт маршрут. Теперь видит подъезд к человеку (``knowledge.STOP_MOTION_TOOLS``):
одним действием, без вереницы (вложенная вереница жила бы после хода, и маршрут поехал бы к следующей точке
параллельно подъезду); исход подъезда возвращается модели следующей итерацией хода - слова человеку она говорит, зная,
подъехал ли робот и к кому.

LLM нет: ответы модели - заготовки, владельцы - заглушки (``stop_stand``).
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog import stop_move
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, Form, Invalid, parse, validate
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.tools_view import available_tools, stop_slice
from rob_box_dialog.turn import Answer, settle
from stop_stand import LOOK, SPEAK, TRIP, Checked, Ports, engine_for, trip, words  # noqa: E402

APPROACH = kn.APPROACH_TOOL
BRIEF = "Найди человека, подъедь к нему и поздоровайся."
ERRAND = "Робот, съезди в холл и поздоровайся там с кем-нибудь"
HELLO = "Здравствуйте! Я кот Бегемот."
TOOLS = [TRIP, APPROACH, LOOK, SPEAK, "play_animation", "memory_save"]
ON_ROUTE = Form(on_route=True)
APPROACH_ALONE = {"tool": APPROACH, "args": {}}


@pytest.fixture(autouse=True)
def _short_reply_windows(monkeypatch):
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


def names(tools):
    return [tool.name for tool in tools]


# -- срез: подъезд есть, прочих колёс нет --------------------------------------------------------------------------


def test_stop_turn_sees_the_approach_right_after_the_camera():
    """Между камерой и подъездом - наблюдение (rob_box_project#6158), когда тул виден: в каталоге пакета он скрыт, у
    робота открыт (#6170) - тест идёт с обоими каталогами. Так же разворот к людям (rob_box_project#6270) за
    подъездом."""
    snap = Session("personality").snapshot
    note = kn.STOP_NOTE.format(place="холл", brief=BRIEF)
    seen = names(stop_slice(available_tools(snap, None, "personality", note), snap, "personality"))
    assert APPROACH in seen and TRIP not in seen
    always = [name for name in seen if name in kn.TOOLS_ALWAYS]
    watch = [name for name in kn.STOP_WATCH_TOOLS if name in seen]
    moving = [name for name in kn.STOP_MOTION_TOOLS if name in seen]
    head = always + list(kn.STOP_TURN_TOOLS) + watch + moving
    assert seen[:len(head)] == head, "зрение, наблюдение и подъезд - сразу за всегда-видимыми"


# -- валидатор: в ходе остановки подъезд - одно действие ----------------------------------------------------------


def _verdict(raw, form=ON_ROUTE):
    checked = validate(parse(raw), TOOLS, form=form)
    return [] if isinstance(checked, Command) else [v.reason for v in checked.all]


def test_approach_alone_is_valid_in_the_stop_turn():
    assert _verdict({"actions": [APPROACH_ALONE]}) == []


@pytest.mark.parametrize("raw", [
    {"actions": [APPROACH_ALONE, {"tool": SPEAK, "args": {"text": HELLO}}]},
    {"speech": HELLO, "actions": [APPROACH_ALONE]},
    {"actions": [{**APPROACH_ALONE, kn.STOP_BRIEF_FIELD: "поздоровайся"}]},
    {"actions": [APPROACH_ALONE, {"tool": "play_animation", "args": {"animation": "happy"}}]},
])
def test_approach_with_anything_else_in_the_stop_turn_is_a_violation_with_a_hint(raw):
    verdict = _verdict(raw)
    assert verdict and verdict[0] == kn.VIOLATION_STOP_TRIP
    assert kn.VIOLATION_STOP_TRIP in __import__("rob_box_dialog.command", fromlist=["HINTS"]).HINTS


def test_outside_the_stop_turn_approach_and_words_on_arrival_are_still_a_chain():
    assert _verdict({"actions": [APPROACH_ALONE, {"tool": SPEAK, "args": {"text": HELLO}}]}, form=Form()) == []


# -- исход подъезда - модели ---------------------------------------------------------------------------------------


def _result(tool=APPROACH, status="done"):
    return ActionResult("t1", 0, "personality", tool, kn.TOOL_CLASSES[tool], status, None, {})


def test_the_approach_outcome_returns_to_the_model_only_in_a_stop_turn_with_iterations_left():
    assert stop_move.returns(kn.STOP_SOURCE, False, [_result()])
    assert stop_move.returns(kn.STOP_REPLY_SOURCE, False, [_result(status="rejected")])
    assert not stop_move.returns(kn.STOP_SOURCE, True, [_result()]), "последняя итерация: об исходе говорит код"
    assert not stop_move.returns(VOICE, False, [_result()]), "обычный ход: «Подъехал.» - фраза кода, как раньше"
    assert not stop_move.returns(kn.STOP_SOURCE, False, [_result("play_animation")])


def drive(ports, text=ERRAND):
    async def main():
        engine = engine_for(ports)
        await engine.run(Addressed(text, VOICE))
        await settle(engine)

    asyncio.run(main())


def test_at_the_stop_the_robot_drives_up_then_speaks_knowing_the_outcome():
    """Маршрут в холл с поручением; на остановке модель зовёт подъезд одним действием, исход приходит ей данными, и
    она здоровается. Фразы кода «Подъехал.» нет: о подъезде говорит модель, уже зная, к кому подъехала."""
    route = Answer(parse({"actions": [trip("холл", BRIEF)]}), "stub")
    ports = Checked([route, Answer(parse({"actions": [APPROACH_ALONE]}), "stub"), words(HELLO)])
    drive(ports)
    assert ports.judged == [[], [], [], []], "три ответа модели и ``passed`` хода продолжения просьбы валидны"
    went = [name for kind, name in ports.log if kind == "go"]
    assert went == ["холл", APPROACH]
    said = [text for kind, text in ports.log if kind == "say"]
    assert HELLO in said and phrases.text("approach.arrived") not in said
    messages, _tools = ports.asked[2]
    assert APPROACH in messages[-1]["content"], "исход подъезда вернулся модели тем же ходом"
