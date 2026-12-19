"""Поездка без глагола движения - предложением, шаг 2 (rob_box_project#6159); обещание подъезда на остановке; ролик
наблюдения в чат.

Стенд HIL 17.12.2026, ядро 0.7.131 (вопрос «Поехать: …?» на поездку вне среза):
* 21:15Z «Роббокс, из санузла сигаретами тянет — разберись и доложи начальнику» - тулов поездки в срезе не было, и
  модель не пробовала ехать: сразу «доложила» Петру Сергеевичу в холле выдуманный запах. Теперь такой ход получает
  ``navigate_to_waypoint`` в срез предложением (``turn.proposed_trips``), а любая поездка, которой слова человека не
  открыли (``tools_view.asked_trip_tools``), идёт вопросом (``turn.unasked_by_words``);
* 21:20Z на остановке в санузле: «Подойду к человеку и спрошу лично.» при ``actions=[]`` - вереница уехала без
  подъезда. Теперь обещание подъезда на остановке без ``approach_person`` - нарушение (``command._check_stop_approach``);
* бот ТГ (#6168 ``vector2``) показывает ролик наблюдения по выводу ``kind=video`` (``chats.observation_videos``).

LLM нет: ответы модели - заготовки, владельцы тулов - заглушки стенда остановок (``stop_stand``).
"""

import asyncio
import json
from dataclasses import replace

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import trip_ask
from rob_box_dialog.address import BACKLOG_PICKUP, VOICE, Addressed
from rob_box_dialog.chats import VIDEO_KIND, observation_videos
from rob_box_dialog.command import Command, Form, Invalid, parse, validate
from rob_box_dialog.deadline import TurnDeadline
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.tools_view import asked_trip_tools, available_tools
from rob_box_dialog.turn import TRIP_ASKED, Answer, _Turn, proposed_trips, settle
from rob_box_dialog.words import approach_promised
from stop_stand import TRIP, Ports, engine_for, trip, words  # noqa: E402

HEARD = "Роббокс, из санузла сигаретами тянет — разберись и доложи начальнику"
BRIEF = "Глянь, курит ли там кто. Если курит - скажи, что здесь не курят."
REPORT = "Доложи Петру Сергеевичу, что было в санузле."
QUESTION = "Поехать: санузел, потом Пётр Сергеевич? Скажи «да» — поеду."


def _turn(text=HEARD, source=VOICE, pickup=False):
    return _Turn("t1", 0, text, source, TurnDeadline(60.0), pickup=pickup)


def _snap(agent="personality"):
    return Session(agent, owners=OWNERS).snapshot


def _offered(text, source=VOICE, pickup=False):
    snap = _snap()
    offered = available_tools(snap, None, "personality", text)
    return [tool.name for tool in proposed_trips(_turn(text, source, pickup), offered, snap)]


# -- срез: поездка предложением --------------------------------------------------------------------------------------


def test_a_reply_without_a_motion_word_gets_the_trip_as_an_offer_at_the_end_of_the_slice():
    names = _offered(HEARD)
    assert names[-1] == kn.TRIP_OFFER_TOOL == "navigate_to_waypoint"
    assert len(names) <= kn.TOOLS_VISIBLE_MAX
    # поиск знакомого ставят слова доклада («доложи начальнику», test_report_find_6159), когда тул виден агенту
    others = set(kn.MOTION_TOOLS) - {kn.TRIP_OFFER_TOOL, kn.FIND_TOOL}
    assert not set(names) & others, "шаг на метр и слежение - только глаголом"


@pytest.mark.parametrize("text, source, pickup", [
    ("Роббокс, съезди в санузел", VOICE, False),
    ("мы тут о своём", BACKLOG_PICKUP, True),
    (kn.STOP_NOTE.format(place="санузел", brief=BRIEF), kn.STOP_SOURCE, False),
], ids=["motion_word", "pickup", "stop"])
def test_the_offer_is_not_added_where_it_is_not_needed(text, source, pickup):
    snap = _snap()
    offered = available_tools(snap, None, "personality", text)
    assert [tool.name for tool in proposed_trips(_turn(text, source, pickup), offered, snap)] == \
        [tool.name for tool in offered]


def test_the_offer_does_not_push_out_the_group_the_words_named():
    """«Спой про енота» - срез музыки полон: предложения поездки нет, генерация на месте."""
    names = _offered("Робот, спой про енота")
    assert kn.TRIP_OFFER_TOOL not in names and "generate_music" in names


def test_the_offer_needs_the_tool_in_the_product():
    snap = Session("personality", owners=("speech", "memory")).snapshot
    offered = available_tools(snap, None, "personality", HEARD)
    assert kn.TRIP_OFFER_TOOL not in [tool.name for tool in proposed_trips(_turn(), offered, snap)]


@pytest.mark.parametrize("text, asked", [
    ("Роббокс, съезди в санузел", set(kn.MOTION_TOOLS)),
    ("Роббокс, найди Максима", {kn.FIND_TOOL}),
    (HEARD, set()),
])
def test_what_the_words_of_the_person_open(text, asked):
    assert asked_trip_tools(text) == asked


# -- ход: поездка в срезе без глагола - тоже вопрос -------------------------------------------------------------------


def _errand():
    """План модели: санузел с поручением, потом поиск начальника с докладом (подъезд видит только тех, кто в кадре, -
    к человеку в другом месте ведёт поиск знакомого, ``test_report_find_6159``)."""
    return parse({"speech": "Загляну в санузел, потом доложу.", "actions": [
        trip("санузел", BRIEF),
        {"tool": kn.FIND_TOOL, "args": {"name": "Пётр Сергеевич"}, kn.STOP_BRIEF_FIELD: REPORT},
    ]})


def _run(ports, *turns):
    async def main():
        engine = engine_for(ports, Session("personality", owners=OWNERS))
        aggs = []
        for text, source in turns:
            aggs.append(await engine.run(Addressed(text, source)))
            await settle(engine)
            await asyncio.sleep(0)
        return engine, aggs

    return asyncio.run(main())


def test_a_trip_the_words_did_not_ask_for_is_asked_even_when_its_tool_was_in_the_slice():
    ports = Ports([Answer(_errand(), "stub")])
    engine, (agg,) = _run(ports, (HEARD, VOICE))
    assert ports.log == [("ask", HEARD), ("say", QUESTION)]
    assert agg.reason == TRIP_ASKED
    assert kn.TRIP_OFFER_TOOL in ports.asked[0][1], "поездка была в срезе предложением"
    assert trip_ask.pending(engine.session) == _errand()


def test_with_a_motion_word_the_same_command_drives_at_once():
    ports = Ports([Answer(_errand(), "stub"), words("Здесь не курят."), words("Пётр Сергеевич, курили.")])
    _run(ports, ("Роббокс, съезди в санузел, разберись и доложи начальнику", VOICE))
    assert ("say", QUESTION) not in ports.log and ("go", "санузел") in ports.log


# -- обещание подъезда на остановке ---------------------------------------------------------------------------------


@pytest.mark.parametrize("speech, promised", [
    ("Я на месте. Подойду к человеку и спрошу лично.", True),
    ("Подъеду поближе.", True),
    ("Сейчас подойду.", True),
    ("Если хочешь, подойду к нему.", False),
    ("Подойти к нему?", False),
    ("Он подошёл ко мне сам.", False),
])
def test_the_promise_to_drive_up_to_a_person(speech, promised):
    assert approach_promised(speech) is promised


def test_at_a_stop_a_promise_to_drive_up_without_the_tool_is_a_violation():
    stop = Form(passed=True, on_route=True)
    promise = parse({"speech": "Камера видит человека. Подойду к человеку и спрошу лично."})
    verdict = validate(promise, ["get_perception_context", kn.APPROACH_TOOL], form=stop)
    assert isinstance(verdict, Invalid) and verdict.reason == kn.VIOLATION_DONE_CLAIM
    assert kn.APPROACH_TOOL in verdict.all[0].allowed
    # подъезд на остановке - одним действием, без слов рядом (#6035): так модель и исправляет обещание
    alone = parse({"actions": [{"tool": kn.APPROACH_TOOL, "args": {}}]})
    assert isinstance(validate(alone, ["get_perception_context", kn.APPROACH_TOOL], form=stop), Command)
    away = validate(parse({"speech": "Если хочешь, подойду к нему."}), ["get_perception_context"], form=stop)
    assert isinstance(away, Command), "условие - не обещание"


# -- ролик наблюдения в чат -----------------------------------------------------------------------------------------


def _observed(status="done", **data):
    return ActionResult("t1/0", 0, "telegram", kn.OBSERVE_TOOL, kn.TOOL_CLASSES[kn.OBSERVE_TOOL], status,
                        data.get("reason"), {"question": "Курит ли человек?", **data})


def test_an_observation_with_an_id_goes_to_the_chat_as_a_video():
    [payload] = observation_videos([_observed(id="20261217T2130Z_Mario", answer="yes", evidence="дым")])
    assert json.loads(payload) == {"id": "20261217T2130Z_Mario", "caption": "Курит ли человек? — да"}
    assert VIDEO_KIND == "video"


@pytest.mark.parametrize("result", [
    _observed(status="rejected", reason="camera_silent", id="x"),
    _observed(answer="no"),
    ActionResult("t1/0", 0, "telegram", "get_perception_context", "query", "done", None, {"id": "x"}),
], ids=["refused", "without_id", "other_tool"])
def test_no_video_for_a_refusal_an_observation_without_id_or_another_tool(result):
    assert observation_videos([result]) == []


def test_the_route_rule_lets_the_model_offer_a_trip():
    [route] = [rule for rule in kn.PROMPT_RULES if rule.key == "route"]
    assert "«Поехать: …?»" in route.text and "«да»" in route.text
