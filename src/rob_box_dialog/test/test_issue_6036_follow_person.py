"""Слежение за человеком - тул ``follow_person`` (rob_box_project#6036, просьба vector 16.12.2026 22:04Z, PR робота #6062).

Слово владельца 16.12.2026: «если человек возьмёт жёлтый мяч и пойдёт, чтобы робот ехал за ним, ну или за человеком
целиком». Тул (``rob_box_mcp_tools.tools.follow``) едет за человеком в кадре, пока не скажут «стой» или человек не
пропадёт из виду: итог приходит через минуты. Ядру нужно знать тул: класс действия (без него валидатор команды тул не
исполнит), место в срезе по «за мной» и глаголу движения, обещание «Еду за тобой.» по окну старта (как у поездки),
фразы исхода по данным тула и тишину итога, который кончил свой стоп.

Исполнитель, разбор команды и движок хода - настоящие; тул и модель - заглушки.
"""

import asyncio

import pytest

from rob_box_core.tool_catalog import get_tool
from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog import tools_view
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Invalid, ToolCall, parse, plans_trip, validate
from rob_box_dialog.execute import wait_s
from rob_box_dialog.owners import OWNERS, owner_of
from rob_box_dialog.respond import ActionResult, phrase_from_result, phrase_key
from rob_box_dialog.session import SessionSnapshot
from rob_box_dialog.tools_view import _driven, available_tools, follow_named, groups_for, motion_named
from rob_box_dialog.turn import trip_view
from test_issue_5632_long_trips import SNAP, WINDOW_S, Ports, Trips, _answer, _engine, _settled, _texts

FOLLOW = kn.FOLLOW_TOOL
FOLLOW_ME = ToolCall(FOLLOW, {})
FOLLOW_MASHA = ToolCall(FOLLOW, {"name": "Маша"})
STOP = ToolCall(kn.STOP_TOOL, {})
#: Срез хода «иди за мной»: тулы движения перед группами, как на стенде.
SLICE = ("speak_text", "memory_save", "memory_search", "get_current_time", "search_web", "play_animation",
         "navigate_to_waypoint", "move_direction", kn.APPROACH_TOOL, FOLLOW, "list_waypoints", kn.STOP_TOOL)
#: Данные исходов тула - как их кладёт ``rob_box_mcp_tools.tools.follow`` (поверх аргументов вызова).
COUNTS = {"followed_s": 59.0, "goal_updates": 90, "follow_counts": {"frames": 300, "points": 290, "matched": 280}}
STOPPED = {kn.NAV_OUTCOME_FIELD: kn.FOLLOW_STOPPED, kn.NAV_TARGET_FIELD: "человек", "name": None, **COUNTS}
LOST = {kn.NAV_OUTCOME_FIELD: kn.FOLLOW_LOST, "reason": kn.FOLLOW_LOST, kn.NAV_TARGET_FIELD: "человек", "name": None,
        **COUNTS}
STOP_CONFIRMED = ("done", {kn.NAV_OUTCOME_FIELD: kn.STOP_CONFIRMED})


@pytest.fixture(autouse=True)
def short_window(monkeypatch):
    monkeypatch.setattr(kn, "TRIP_START_WINDOW_S", WINDOW_S)


def _snap():
    return SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=OWNERS)


def _result(status, data, reason=None):
    """Исход тула, как его собирает исполнитель: аргументы вызова, данные тула поверх (``execute.owner_event``)."""
    return ActionResult("turn-1", 0, "personality", FOLLOW, kn.TOOL_CLASSES[FOLLOW], status, reason, data)


def _said(status, data, reason=None):
    told = phrase_from_result(_result(status, data, reason))
    return told.text if told is not None else None


# -- ядро знает тул -----------------------------------------------------------------------------------------------


def test_follow_is_a_motion_by_the_persons_words_with_a_late_outcome():
    assert kn.TOOL_CLASSES[FOLLOW] == "action.motion"
    assert FOLLOW in kn.MOTION_TOOLS and FOLLOW in kn.LATE_SPOKEN_TOOLS
    assert FOLLOW not in kn.CHAIN_TRIP_TOOLS, "у слежения нет приезда: ни слов, ни поручения по приезде"
    assert FOLLOW in kn.TRIP_REPLACES_STOP, "цель слежения сама вытесняет идущую поездку"
    assert owner_of(FOLLOW) == "navigation"
    assert get_tool(FOLLOW).parameters["properties"].keys() == {"name", "distance"}
    assert wait_s(FOLLOW, "action.motion", promise=True) == kn.TRIP_START_WINDOW_S
    assert wait_s(FOLLOW, "action.motion") == kn.TRIP_WAIT_S


@pytest.mark.parametrize("text", [
    "за мной", "За мной!", "давай за мной", "а теперь за мною", "иди за мной", "езжай за Машей", "следуй за мной",
    "следуйте за мной", "последуй за Васей", "можешь следовать за мной",
])
def test_follow_words_put_the_tool_into_the_slice_before_the_groups(text):
    assert motion_named(text) and follow_named(text)
    assert kn.MOTION_GROUP in groups_for(_snap(), text)
    assert FOLLOW in _driven(True, follow=True) and FOLLOW not in _driven(False, follow=True)


@pytest.mark.parametrize("text", ["поезжай к лестнице, потом включи музыку", "подъедь ко мне", "едь в точку зал"])
def test_a_trip_without_following_words_leaves_the_follow_at_the_tail(text):
    """Слежение перед группами - только по просьбе ехать следом: иначе на «поезжай …, потом включи музыку» оно заняло бы
    место заказа музыки (срез не больше 12 тулов)."""
    assert motion_named(text) and not follow_named(text)
    assert FOLLOW not in _driven(True, follow_named(text)) and kn.APPROACH_TOOL in _driven(True)


@pytest.mark.parametrize("text", [
    "повторяй за мной: раз, два, три", "смотри за мной", "включи следующий трек", "кто следующий?",
    "исследуй эту комнату",
])
def test_the_same_words_elsewhere_do_not_drive(text):
    assert not motion_named(text)


def test_the_navigation_group_stays_small_and_saving_a_place_has_its_own():
    navigation = kn.TOOL_GROUPS[kn.MOTION_GROUP].tools
    assert FOLLOW in navigation and len(navigation) <= 6
    assert "save_waypoint" not in navigation and "save_waypoint" in kn.TOOL_GROUPS[kn.WAYPOINT_SAVE_GROUP].tools
    for text in ("Робот, запомни это место как хил-один", "Робот, добавь в точку зал"):
        assert kn.WAYPOINT_SAVE_GROUP in groups_for(_snap(), text)
        assert "save_waypoint" in {tool.name for tool in available_tools(_snap(), text=text)}


def test_the_trip_rule_of_the_prompt_knows_whom_the_robot_follows():
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == "trip"]
    assert "`following`" in rule.text


# -- команда ---------------------------------------------------------------------------------------------------------


def test_follow_alone_and_with_its_short_plan_is_valid():
    alone = parse({"actions": [{"tool": FOLLOW, "args": {}}]})
    assert validate(alone, SLICE) == alone
    planned = parse({"speech": "Иду за тобой!", "actions": [{"tool": FOLLOW, "args": {"name": "Маша"}}]})
    assert validate(planned, SLICE) == planned and plans_trip(planned), "слова рядом - короткий план, как у поездки"


def test_follow_beside_a_trip_is_two_motions_in_one_command():
    command = parse({"actions": [{"tool": FOLLOW, "args": {}}, {"tool": "navigate_to_waypoint",
                                                                 "args": {"waypoint": "кухня"}}]})
    verdict = validate(command, SLICE)
    assert isinstance(verdict, Invalid) and verdict.reason == "single_action_class"


def test_follow_has_no_brief_on_arrival():
    command = parse({"actions": [{"tool": FOLLOW, "args": {}, kn.STOP_BRIEF_FIELD: "поздоровайся"}]})
    verdict = validate(command, SLICE)
    assert isinstance(verdict, Invalid) and verdict.reason == kn.VIOLATION_STOP_BRIEF


def test_stop_before_follow_in_one_command_is_dropped():
    command = parse({"actions": [{"tool": kn.STOP_TOOL, "args": {}}, {"tool": FOLLOW, "args": {}}]})
    verdict = validate(command, SLICE)
    assert not isinstance(verdict, Invalid)
    assert [call.tool for call in verdict.actions] == [FOLLOW]


# -- фразы исхода по данным тула ------------------------------------------------------------------------------------


@pytest.mark.parametrize("args, said", [
    ({}, "Еду за тобой."),
    ({"name": "", "distance": 1.2}, "Еду за тобой."),
    ({"name": "Маша"}, "Еду следом: Маша."),
])
def test_the_promise_names_whom_the_robot_follows_by_the_call(args, said):
    assert _said("pending", args) == said


@pytest.mark.parametrize("data, said", [
    (STOPPED, "Больше не еду следом — остановился."),
    (LOST, "Потерял тебя из виду — стою."),
    ({**LOST, "name": "Маша", kn.NAV_TARGET_FIELD: "Маша"}, "Маша, потерял тебя из виду — стою."),
    ({**LOST, kn.NAV_OUTCOME_FIELD: kn.FOLLOW_TIMEOUT, "reason": kn.FOLLOW_TIMEOUT}, "Долго еду следом — остановился."),
])
def test_the_end_of_following_is_said_by_the_tool_data(data, said):
    status = "done" if data[kn.NAV_OUTCOME_FIELD] == kn.FOLLOW_STOPPED else "rejected"
    assert _said(status, data, reason=data.get("reason")) == said


def _refused(kind, **extra):
    return {"name": "", "distance": 1.2, kn.NAV_TARGET_FIELD: "человек", kn.NAV_OUTCOME_FIELD: kind, **extra}


@pytest.mark.parametrize("data, said", [
    (_refused(kn.APPROACH_NO_PERSON), "Не вижу перед собой человека."),
    (_refused(kn.APPROACH_NOT_IN_VIEW, name="Маша", target="Маша"), "Маша сейчас не в кадре."),
    (_refused(kn.APPROACH_UNKNOWN_NAME, name="Вася", target="Вася"), "Не знаю человека по имени Вася."),
    (_refused(kn.APPROACH_VISION_SILENT), "Камера сейчас ничего не присылает."),
    (_refused("aborted"), "Не могу ехать следом: навигация прервалась — стою."),
    (_refused(kn.NAV_LOCALIZATION_GUARD), "Перестал ехать следом: потерял, где нахожусь на карте, — стою."),
    (_refused("lock_held"), "Руль занят, не поеду."),
    (_refused("server_unavailable"), "Не могу поехать."),
])
def test_refusals_before_the_start_are_the_approach_words_and_nav2_breaks_are_its_own(data, said):
    assert _said("rejected", data, reason=data[kn.NAV_OUTCOME_FIELD]) == said


def test_a_preempted_follow_is_silent():
    assert phrase_key(_result("rejected", _refused(kn.NAV_PREEMPTED), reason=kn.NAV_PREEMPTED)) is None


def test_every_outcome_has_a_phrase_and_the_contract_values_hold():
    """Виды исхода - контракт с тулом (``rob_box_mcp_tools.tools.follow``): строки те же, что тул кладёт в данные."""
    assert (kn.FOLLOW_STOPPED, kn.FOLLOW_LOST, kn.FOLLOW_TIMEOUT) == ("stopped", "follow_lost", "timeout")
    assert kn.FOLLOW_FAILURE_OUTCOMES == (kn.FOLLOW_LOST, kn.FOLLOW_TIMEOUT)
    assert kn.FOLLOW_STOPPED in kn.HALTED_OUTCOMES and kn.NAV_CANCELED in kn.HALTED_OUTCOMES
    for table in (kn.FOLLOW_DONE, kn.FOLLOW_FAILED, kn.FOLLOW_STARTED):
        for key in table.all_keys():
            assert key in phrases.catalog(), key
    assert not set(kn.FOLLOW_FAILURE_OUTCOMES) & set(kn.APPROACH_FAILURE_OUTCOMES)


# -- исполнитель: обещание, поздний итог, свой стоп ------------------------------------------------------------------


def test_following_is_promised_and_its_end_comes_late():
    async def scenario():
        trips = Trips({FOLLOW: ("rejected", LOST)}, held=(FOLLOW,))
        [promise] = await trips.executor.run([FOLLOW_ME], SNAP, "t1")
        on_the_way = trips.executor.trips()
        trips.release()
        await _settled(trips)
        return trips, promise, on_the_way

    trips, promise, on_the_way = asyncio.run(scenario())
    assert promise.status == "pending" and phrase_from_result(promise).text == "Еду за тобой."
    assert [request.tool for request in on_the_way] == [FOLLOW], "робот в пути: стоп в срезе, раздел trip в снимке"
    [lost] = trips.late
    assert phrase_from_result(lost).text == "Потерял тебя из виду — стою."
    assert phrase_from_result(lost).emotion == "sad"


def test_refusal_inside_the_start_window_is_said_in_the_turn():
    async def scenario():
        trips = Trips({FOLLOW: ("rejected", {**_refused(kn.APPROACH_NO_PERSON), "reason": kn.APPROACH_NO_PERSON})},
                      held=())
        out = await trips.executor.run([FOLLOW_ME], SNAP, "t1")
        await asyncio.sleep(WINDOW_S * 2)
        return trips, out

    trips, [result] = asyncio.run(scenario())
    assert phrase_from_result(result).text == "Не вижу перед собой человека." and trips.late == []


def test_following_ended_by_the_agents_own_stop_says_nothing_late():
    async def scenario():
        trips = Trips({FOLLOW: ("done", STOPPED), kn.STOP_TOOL: STOP_CONFIRMED}, held=(FOLLOW,))
        await trips.executor.run([FOLLOW_ME], SNAP, "t1")
        [stopped] = await trips.executor.run([STOP], SNAP, "t2")
        trips.release()
        await asyncio.sleep(WINDOW_S * 2)
        return trips, stopped

    trips, stopped = asyncio.run(scenario())
    assert phrase_from_result(stopped).text == "Останавливаюсь."
    assert trips.late == [], "«Больше не еду следом» после «Останавливаюсь.» - второй раз об одном"
    assert trips.executor.trips() == ()


def test_following_ended_by_someone_else_is_said_late():
    """Слежение кончил ТАРС или кнопка мостика: стопа этого агента не было - робот говорит, почему встал."""

    async def scenario():
        trips = Trips({FOLLOW: ("done", STOPPED)}, held=(FOLLOW,))
        await trips.executor.run([FOLLOW_ME], SNAP, "t1")
        trips.release()
        await _settled(trips)
        return trips

    [late] = asyncio.run(scenario()).late
    assert phrase_from_result(late).text == "Больше не еду следом — остановился."


@pytest.mark.parametrize("call, following", [(FOLLOW_MASHA, "Маша"), (FOLLOW_ME, kn.FOLLOW_ANYONE)])
def test_the_snapshot_says_whom_the_robot_follows(call, following):
    async def scenario():
        trips = Trips({FOLLOW: ("done", STOPPED)}, held=(FOLLOW,))
        await trips.executor.run([call], SNAP, "t1")
        seen = trip_view(trips.executor.trips())
        trips.release()
        await _settled(trips)
        return seen

    assert asyncio.run(scenario()) == {"driving": True, "following": following}


# -- ход: «За мной!» ------------------------------------------------------------------------------------------------


class FollowPorts(Ports):
    """Порты хода с настоящим исполнителем; «стой» (``stop_motion``) кончает слежение исходом ``stopped``."""

    def __init__(self, answers, outcome):
        super().__init__(answers, {FOLLOW: outcome}, held=(FOLLOW,))

    def intent(self, turn_id, epoch, kind):
        self.intents.append(kind)
        if kind == "stop_motion":
            self.trips.outcomes[FOLLOW] = ("done", STOPPED)
            self.trips.release()


@pytest.fixture
def follow_visible(monkeypatch):
    """Тул в срезе голоса, как у робота после включения (в каталоге пакета он пока скрыт, как в каталоге робота)."""
    tools_for = tools_view.tools_for
    monkeypatch.setattr(tools_view, "tools_for", lambda spec, owners=None: (*tools_for(spec, owners), FOLLOW))


def test_with_the_follow_visible_a_trip_and_music_keep_their_places(follow_visible):
    """Каталог робота показывает слежение (после включения): срез «поезжай к лестнице, потом включи музыку» - с поездкой
    и заказом музыки; «иди за мной» - со слежением перед группами."""
    trip = [tool.name for tool in available_tools(_snap(), text="Робот, поезжай к лестнице, потом включи музыку")]
    assert {"navigate_to_waypoint", "request_music"} <= set(trip) and len(trip) <= kn.TOOLS_VISIBLE_MAX
    follow_me = [tool.name for tool in available_tools(_snap(), text="Робот, иди за мной и включи музыку")]
    assert FOLLOW in follow_me and follow_me.index(FOLLOW) < follow_me.index("stop_music")


def test_follow_me_says_going_at_once_and_the_loss_when_it_happens(follow_visible):
    async def scenario():
        ports = FollowPorts([_answer(FOLLOW_ME)], ("rejected", LOST))
        engine = _engine(ports)
        await engine.run(Addressed("Робот, за мной!", VOICE))
        closed_with = _texts(ports)
        ports.trips.release()
        await _settled(ports.trips)
        return ports, closed_with

    ports, closed_with = asyncio.run(scenario())
    assert closed_with == ["Еду за тобой."]
    assert _texts(ports) == ["Еду за тобой.", "Потерял тебя из виду — стою."]


def test_stop_while_following_is_not_followed_by_another_phrase(follow_visible):
    async def scenario():
        ports = FollowPorts([_answer(FOLLOW_ME)], ("rejected", LOST))
        engine = _engine(ports)
        await engine.run(Addressed("Робот, иди за мной", VOICE))
        await engine.run(Addressed("Робот, стой", VOICE))
        await asyncio.sleep(0.05)
        return ports

    ports = asyncio.run(scenario())
    assert "stop_motion" in ports.intents and ports.trips.late == []
    assert not any("следом" in text for text in _texts(ports))
