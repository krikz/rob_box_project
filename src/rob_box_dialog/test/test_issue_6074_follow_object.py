"""Слежение за предметом - тул ``follow_object`` (rob_box_project#6074; контракт vector 17.12.2026 05:35Z).

Слово владельца 16.12.2026 17:14Z: «не только за мячом, за объектом в общем». Тул робота (``rob_box_mcp_tools.tools``,
ветка ``vector/follow-object-6074``) едет за предметом в кадре, пока не скажут «стой» или предмет не пропадёт: итог
через минуты, как у ``follow_person``. ``what`` - слово предмета, как в реплике, в любом падеже; падежи для фраз
(``object_ins`` - творительный, ``object_acc`` - винительный) кладёт тул. Ядру нужно знать тул: класс действия, место в
срезе по просьбе ехать следом, обещание по окну старта, фразы исхода по данным и тишину итога, который кончил свой стоп.

Исполнитель, разбор команды и движок хода - настоящие; тул и модель - заглушки (как ``test_issue_6036_follow_person``).
"""

import asyncio

import pytest

from rob_box_core.tool_catalog import get_tool
from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog import tools_view
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Invalid, ToolCall, parse, validate
from rob_box_dialog.execute import wait_s
from rob_box_dialog.owners import OWNERS, owner_of
from rob_box_dialog.respond import ActionResult, phrase_from_result, phrase_key
from rob_box_dialog.session import SessionSnapshot
from rob_box_dialog.tools_view import _driven, available_tools, follow_named, motion_named
from rob_box_dialog.turn import trip_view
from test_issue_5632_long_trips import SNAP, WINDOW_S, Ports, Trips, _answer, _engine, _settled, _texts

OBJECT = kn.FOLLOW_OBJECT_TOOL
BALL = ToolCall(OBJECT, {kn.FOLLOW_OBJECT_ARG: "мячом"})
STOP = ToolCall(kn.STOP_TOOL, {})
#: Срез хода «езжай за мячом» - тулы движения перед группами.
SLICE = ("speak_text", "memory_save", "memory_search", "get_current_time", "search_web", "play_animation",
         "navigate_to_waypoint", "move_direction", kn.APPROACH_TOOL, kn.FOLLOW_TOOL, OBJECT, "list_waypoints",
         kn.STOP_TOOL)
#: Падежи и класс предмета - как их кладёт тул (поверх аргументов вызова).
CASES = {kn.NAV_TARGET_FIELD: "мяч", "object": "мяч", "object_class": "sports ball",
         kn.FOLLOW_OBJECT_INS_FIELD: "мячом", kn.FOLLOW_OBJECT_ACC_FIELD: "мяч"}
STOPPED = {kn.NAV_OUTCOME_FIELD: kn.FOLLOW_STOPPED, **CASES}
LOST = {kn.NAV_OUTCOME_FIELD: kn.FOLLOW_LOST, "reason": kn.FOLLOW_LOST, **CASES}
STOP_CONFIRMED = ("done", {kn.NAV_OUTCOME_FIELD: kn.STOP_CONFIRMED})


@pytest.fixture(autouse=True)
def short_window(monkeypatch):
    monkeypatch.setattr(kn, "TRIP_START_WINDOW_S", WINDOW_S)


def _snap():
    return SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=OWNERS)


def _result(status, data, reason=None):
    return ActionResult("turn-1", 0, "personality", OBJECT, kn.TOOL_CLASSES[OBJECT], status, reason, data)


def _said(status, data, reason=None):
    told = phrase_from_result(_result(status, data, reason))
    return told.text if told is not None else None


# -- ядро знает тул -----------------------------------------------------------------------------------------------


def test_following_an_object_is_a_motion_by_the_persons_words_with_a_late_outcome():
    assert kn.TOOL_CLASSES[OBJECT] == "action.motion"
    assert OBJECT in kn.MOTION_TOOLS and OBJECT in kn.LATE_SPOKEN_TOOLS and OBJECT in kn.FOLLOW_TOOLS
    assert OBJECT not in kn.CHAIN_TRIP_TOOLS, "у слежения нет приезда: ни слов, ни поручения по приезде"
    assert OBJECT in kn.TRIP_REPLACES_STOP and OBJECT in kn.CHAIN_PLAN_HOLD_TOOLS
    assert owner_of(OBJECT) == "navigation"
    tool = get_tool(OBJECT)
    assert tool.parameters["properties"].keys() == {kn.FOLLOW_OBJECT_ARG, "distance"}
    assert tool.parameters["required"] == [kn.FOLLOW_OBJECT_ARG]
    # видимость модели - данные продукта (каталог робота включает тул вместе с пином ядра), не правило ядра
    assert wait_s(OBJECT, "action.motion", promise=True) == kn.TRIP_START_WINDOW_S
    assert wait_s(OBJECT, "action.motion") == kn.TRIP_WAIT_S


@pytest.mark.parametrize("text", ["езжай за мячом", "поезжай за собакой", "следуй за мишкой", "Робот, иди за кошкой!"])
def test_asking_to_follow_an_object_puts_it_into_the_slice_before_the_groups(text):
    assert motion_named(text) and follow_named(text)
    assert OBJECT in _driven(True, follow=True) and OBJECT not in _driven(False, follow=True)


@pytest.mark.parametrize("text", ["поезжай к лестнице, потом включи музыку", "подъедь ко мне", "едь в точку зал"])
def test_a_trip_without_following_words_has_no_object_following(text):
    assert OBJECT not in _driven(True, follow_named(text))


def test_the_navigation_group_stays_small():
    navigation = kn.TOOL_GROUPS[kn.MOTION_GROUP].tools
    assert OBJECT not in navigation and len(navigation) <= 6


def test_the_trip_rule_of_the_prompt_knows_it_may_follow_an_object():
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == "trip"]
    assert "person or object" in rule.text and "`following`" in rule.text


# -- команда ------------------------------------------------------------------------------------------------------


def test_following_an_object_alone_is_valid_and_beside_a_trip_is_two_motions():
    alone = parse({"actions": [{"tool": OBJECT, "args": {kn.FOLLOW_OBJECT_ARG: "мяч"}}]})
    assert validate(alone, SLICE) == alone
    both = parse({"actions": [{"tool": OBJECT, "args": {kn.FOLLOW_OBJECT_ARG: "мяч"}},
                              {"tool": "navigate_to_waypoint", "args": {"waypoint": "кухня"}}]})
    verdict = validate(both, SLICE)
    assert isinstance(verdict, Invalid) and verdict.reason == "single_action_class"


def test_following_an_object_has_no_brief_on_arrival():
    command = parse({"actions": [{"tool": OBJECT, "args": {kn.FOLLOW_OBJECT_ARG: "мяч"},
                                  kn.STOP_BRIEF_FIELD: "поздоровайся"}]})
    verdict = validate(command, SLICE)
    assert isinstance(verdict, Invalid) and verdict.reason == kn.VIOLATION_STOP_BRIEF


# -- фразы исхода по данным тула ------------------------------------------------------------------------------------


@pytest.mark.parametrize("data, said", [
    ({kn.FOLLOW_OBJECT_ARG: "мячом"}, "Еду следом."),
    ({kn.FOLLOW_OBJECT_ARG: "мяч", kn.FOLLOW_OBJECT_INS_FIELD: "мячом"}, "Еду за мячом."),
    ({kn.FOLLOW_OBJECT_ARG: "змея", kn.FOLLOW_OBJECT_INS_FIELD: "воздушным змеем"}, "Еду за воздушным змеем."),
])
def test_the_promise_names_the_object_only_in_the_case_the_tool_gave(data, said):
    assert _said("pending", data) == said


@pytest.mark.parametrize("data, said", [
    (STOPPED, "Больше не еду следом — остановился."),
    (LOST, "Потерял мяч из виду — стою."),
    ({**LOST, kn.FOLLOW_OBJECT_ACC_FIELD: "мишку"}, "Потерял мишку из виду — стою."),
    ({**LOST, kn.FOLLOW_OBJECT_ACC_FIELD: None}, "Потерял предмет из виду — стою."),
    ({**LOST, kn.NAV_OUTCOME_FIELD: kn.FOLLOW_TIMEOUT, "reason": kn.FOLLOW_TIMEOUT}, "Долго еду следом — остановился."),
])
def test_the_end_of_following_is_said_by_the_tool_data(data, said):
    status = "done" if data[kn.NAV_OUTCOME_FIELD] == kn.FOLLOW_STOPPED else "rejected"
    assert _said(status, data, reason=data.get("reason")) == said


def _refused(kind, **extra):
    return {kn.FOLLOW_OBJECT_ARG: "мячом", "distance": 1.2, kn.NAV_OUTCOME_FIELD: kind, **extra}


@pytest.mark.parametrize("data, said", [
    (_refused(kn.FOLLOW_OBJECT_UNKNOWN, known=["мяч", "мишка"]), "Не умею ехать за таким предметом."),
    (_refused(kn.FOLLOW_OBJECT_NOT_IN_VIEW, seen=["person"], **CASES), "Не вижу мяч перед собой."),
    (_refused(kn.FOLLOW_OBJECT_NOT_IN_VIEW, seen=[]), "Не вижу этого предмета перед собой."),
    (_refused(kn.APPROACH_VISION_SILENT), "Камера сейчас ничего не присылает."),
    (_refused(kn.APPROACH_NO_RANGE, **CASES), "Вижу предмет, но не понимаю, как до него далеко."),
    (_refused("aborted", **CASES), "Не могу ехать следом: навигация прервалась — стою."),
    (_refused("lock_held"), "Руль занят, не поеду."),
    (_refused("server_unavailable"), "Не могу поехать."),
])
def test_refusals_are_about_the_object_not_a_person(data, said):
    assert _said("rejected", data, reason=data[kn.NAV_OUTCOME_FIELD]) == said
    assert "человек" not in said


def test_a_preempted_object_following_is_silent():
    assert phrase_key(_result("rejected", _refused(kn.NAV_PREEMPTED), reason=kn.NAV_PREEMPTED)) is None


def test_every_outcome_has_a_phrase_and_the_contract_values_hold():
    """Значения - контракт с тулом робота (vector, 17.12.2026 05:35Z)."""
    assert (kn.FOLLOW_OBJECT_TOOL, kn.FOLLOW_OBJECT_ARG) == ("follow_object", "what")
    assert (kn.FOLLOW_OBJECT_INS_FIELD, kn.FOLLOW_OBJECT_ACC_FIELD) == ("object_ins", "object_acc")
    assert (kn.FOLLOW_OBJECT_UNKNOWN, kn.FOLLOW_OBJECT_NOT_IN_VIEW) == ("unknown_object", "object_not_in_view")
    for table in (kn.FOLLOW_DONE, kn.FOLLOW_OBJECT_FAILED, kn.FOLLOW_OBJECT_STARTED):
        for key in table.all_keys():
            assert key in phrases.catalog(), key
    assert kn.TOOL_PHRASES[OBJECT] is kn.FOLLOW_OBJECT_TOOL_PHRASES


# -- исполнитель: обещание, поздний итог, свой стоп ------------------------------------------------------------------


def test_following_an_object_is_promised_and_its_end_comes_late():
    async def scenario():
        trips = Trips({OBJECT: ("rejected", LOST)}, held=(OBJECT,))
        [promise] = await trips.executor.run([BALL], SNAP, "t1")
        seen = trip_view(trips.executor.trips())
        trips.release()
        await _settled(trips)
        return trips, promise, seen

    trips, promise, seen = asyncio.run(scenario())
    assert promise.status == "pending" and phrase_from_result(promise).text == "Еду следом."
    assert seen == {"driving": True, "following": "мячом"}, "снимок: за чем едет робот - слово вызова"
    [lost] = trips.late
    assert phrase_from_result(lost).text == "Потерял мяч из виду — стою."
    assert phrase_from_result(lost).emotion == "sad"


def test_following_an_object_ended_by_the_agents_own_stop_says_nothing_late():
    async def scenario():
        trips = Trips({OBJECT: ("done", STOPPED), kn.STOP_TOOL: STOP_CONFIRMED}, held=(OBJECT,))
        await trips.executor.run([BALL], SNAP, "t1")
        [stopped] = await trips.executor.run([STOP], SNAP, "t2")
        trips.release()
        await asyncio.sleep(WINDOW_S * 2)
        return trips, stopped

    trips, stopped = asyncio.run(scenario())
    assert phrase_from_result(stopped).text == "Останавливаюсь."
    assert trips.late == []


# -- ход: «Езжай за мячом!» ------------------------------------------------------------------------------------------


@pytest.fixture
def object_visible(monkeypatch):
    """Тул в срезе голоса, как у робота после включения (в каталоге пакета он скрыт)."""
    tools_for = tools_view.tools_for
    monkeypatch.setattr(tools_view, "tools_for", lambda spec, owners=None: (*tools_for(spec, owners), OBJECT))


def test_with_the_tool_visible_follow_the_ball_offers_it_before_the_groups(object_visible):
    offered = [tool.name for tool in available_tools(_snap(), text="Робот, езжай за мячом и включи музыку")]
    assert OBJECT in offered and offered.index(OBJECT) < offered.index("stop_music")
    trip = [tool.name for tool in available_tools(_snap(), text="Робот, поезжай к лестнице, потом включи музыку")]
    assert OBJECT not in trip and {"navigate_to_waypoint", "request_music"} <= set(trip)


def test_follow_the_ball_promises_at_once_and_says_the_loss_when_it_happens(object_visible):
    async def scenario():
        ports = Ports([_answer(BALL)], {OBJECT: ("rejected", LOST)}, held=(OBJECT,))
        engine = _engine(ports)
        await engine.run(Addressed("Робот, езжай за мячом!", VOICE))
        closed_with = _texts(ports)
        ports.trips.release()
        await _settled(ports.trips)
        return ports, closed_with

    ports, closed_with = asyncio.run(scenario())
    assert closed_with == ["Еду следом."]
    assert _texts(ports) == ["Еду следом.", "Потерял мяч из виду — стою."]
