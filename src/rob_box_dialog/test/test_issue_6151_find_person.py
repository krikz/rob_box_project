"""Поиск знакомого по журналу встреч - тул ``find_person`` (rob_box_project#6151; контракт vector 17.12.2026 17:45Z).

Слово владельца 17.12.2026 15:54Z: «найди Максима». Тул робота (``rob_box_mcp_tools.tools.find_person``, влит скрытым)
смотрит в кадр, нет - объезжает места из журнала встреч (rob_box_project#6146) по вероятности и смотрит там; увидел -
подъезд, как у ``approach_person``. Поиск - до 480 с плюс подъезд: итог через минуты, как у поездки. Ядру нужно знать
тул: класс действия и владельца, место в срезе по глаголу поиска, обещание по окну старта, фразы исхода по данным (у
каждого вида отказа свои поля) и раздел снимка «в пути».

Исполнитель, разбор команды и движок хода - настоящие; тул и модель - заглушки (как ``test_issue_6074_follow_object``).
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
from rob_box_dialog.tools_view import available_tools, find_named, motion_named
from rob_box_dialog.turn import trip_view
from test_issue_5632_long_trips import SNAP, WINDOW_S, Ports, Trips, _answer, _engine, _settled, _texts

FIND = kn.FIND_TOOL
MAXIM = ToolCall(FIND, {kn.APPROACH_NAME_FIELD: "Максим"})
#: Срез хода «найди Максима» - поиск перед группами.
SLICE = ("speak_text", "memory_save", "memory_search", "get_current_time", "search_web", "play_animation", FIND,
         "navigate_to_waypoint", "move_direction", kn.APPROACH_TOOL, kn.FOLLOW_TOOL, "list_waypoints", kn.STOP_TOOL)
#: Поля поиска, что тул кладёт в каждый исход (поверх аргументов вызова).
SEARCH = {kn.APPROACH_NAME_FIELD: "Максим", kn.NAV_TARGET_FIELD: "Максим", "places": 3, "distance": 1.2,
          kn.FIND_JOURNAL_FIELD: "ok", "places_known": 2, "places_checked": 2, "searched_s": 61.5}
FOUND_HERE = {**SEARCH, kn.APPROACH_TURN_ONLY_FIELD: False, kn.FIND_FOUND_AT_FIELD: kn.FIND_HERE, "places_checked": 0}
FOUND_THERE = {**SEARCH, kn.APPROACH_TURN_ONLY_FIELD: False, kn.FIND_FOUND_AT_FIELD: kn.FIND_AT_PLACE,
               "place": {"x": 4.0, "y": -1.5, "probability": 0.62}}
NOT_FOUND = {**SEARCH, kn.NAV_OUTCOME_FIELD: kn.FIND_NOT_FOUND, "reason": kn.FIND_NOT_FOUND,
             kn.FIND_SEEN_WORDS_FIELD: "вчера в 23:33", kn.FIND_SEEN_PLACE_FIELD: "холл", "last_seen_place_m": 1.4}


@pytest.fixture(autouse=True)
def short_window(monkeypatch):
    monkeypatch.setattr(kn, "TRIP_START_WINDOW_S", WINDOW_S)


def _snap():
    return SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=OWNERS)


def _result(status, data, reason=None):
    return ActionResult("turn-1", 0, "personality", FIND, kn.TOOL_CLASSES[FIND], status, reason, data)


def _said(status, data, reason=None):
    told = phrase_from_result(_result(status, data, reason))
    return told.text if told is not None else None


# -- ядро знает тул -----------------------------------------------------------------------------------------------


def test_finding_a_person_is_a_trip_to_a_target_with_a_late_outcome():
    assert kn.TOOL_CLASSES[FIND] == "action.motion"
    assert FIND in kn.MOTION_TOOLS and FIND in kn.LATE_SPOKEN_TOOLS and FIND not in kn.FOLLOW_TOOLS
    assert FIND in kn.CHAIN_TRIP_TOOLS, "поиск кончается подъездом: приезд есть, поручение по приезде - тоже"
    assert FIND in kn.TRIP_REPLACES_STOP and FIND in kn.CHAIN_PLAN_HOLD_TOOLS
    assert owner_of(FIND) == "navigation"
    tool = get_tool(FIND)
    assert tool.parameters["properties"].keys() == {kn.APPROACH_NAME_FIELD, "places", "distance"}
    assert tool.parameters["required"] == [kn.APPROACH_NAME_FIELD]
    # видимость модели - данные продукта (каталог робота включает тул вместе с пином ядра), не правило ядра
    assert wait_s(FIND, "action.motion", promise=True) == kn.TRIP_START_WINDOW_S
    assert wait_s(FIND, "action.motion") == kn.TRIP_WAIT_S


@pytest.mark.parametrize("text", ["найди Максима", "Робот, поищи Петра Сергеевича", "найди мне Ольгу",
                                  "разыщи Машу, пожалуйста", "можешь найти Тимура?"])
def test_asking_to_find_someone_opens_the_search(text):
    assert find_named(text)


@pytest.mark.parametrize("text", ["где Маша?", "где туалет", "найденыш", "поиск по фото", "подъедь к Маше"])
def test_other_words_do_not_open_the_search(text):
    assert not find_named(text)


def test_the_navigation_group_stays_small():
    navigation = kn.TOOL_GROUPS[kn.MOTION_GROUP].tools
    assert FIND not in navigation and len(navigation) <= 6


def test_the_trip_rule_of_the_prompt_knows_the_search():
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == "trip"]
    assert "`searching`" in rule.text and "`following`" in rule.text


# -- команда ------------------------------------------------------------------------------------------------------


def test_a_search_alone_and_with_a_brief_on_arrival_is_valid():
    alone = parse({"actions": [{"tool": FIND, "args": {kn.APPROACH_NAME_FIELD: "Максим"}}]})
    assert validate(alone, SLICE) == alone
    briefed = parse({"actions": [{"tool": FIND, "args": {kn.APPROACH_NAME_FIELD: "Максим"},
                                  kn.STOP_BRIEF_FIELD: "скажи, что обед готов"}]})
    assert validate(briefed, SLICE) == briefed


def test_a_search_beside_another_trip_is_two_motions():
    both = parse({"actions": [{"tool": FIND, "args": {kn.APPROACH_NAME_FIELD: "Максим"}},
                              {"tool": kn.FOLLOW_TOOL, "args": {}}]})
    verdict = validate(both, SLICE)
    assert isinstance(verdict, Invalid) and verdict.reason == "single_action_class"


# -- фразы исхода по данным тула ------------------------------------------------------------------------------------


@pytest.mark.parametrize("data, said", [
    ({kn.APPROACH_NAME_FIELD: "Максим"}, "Ищу: Максим."),
    ({kn.APPROACH_NAME_FIELD: "Пётр Сергеевич", "places": 5}, "Ищу: Пётр Сергеевич."),
    ({}, "Ищу."),
])
def test_the_promise_names_whom_the_robot_looks_for(data, said):
    assert _said("pending", data) == said


@pytest.mark.parametrize("data, said", [
    (FOUND_HERE, "Подъехал: передо мной Максим."),
    ({**FOUND_HERE, kn.APPROACH_TURN_ONLY_FIELD: True}, "Повернулся: Максим и так рядом."),
    (FOUND_THERE, "Нашёл: Максим."),
    ({**FOUND_THERE, kn.APPROACH_TURN_ONLY_FIELD: True}, "Нашёл: Максим."),
    ({**FOUND_THERE, kn.APPROACH_NAME_FIELD: None}, "Нашёл."),
])
def test_found_says_where_and_whom(data, said):
    assert _said("done", data) == said


@pytest.mark.parametrize("data, said", [
    (NOT_FOUND, "Не нашёл: Максим. Последний раз видел вчера в 23:33 у точки холл."),
    ({**NOT_FOUND, kn.FIND_SEEN_PLACE_FIELD: None}, "Не нашёл: Максим. Последний раз видел вчера в 23:33."),
    ({**NOT_FOUND, kn.FIND_SEEN_WORDS_FIELD: "", kn.FIND_SEEN_PLACE_FIELD: None}, "Не нашёл: Максим."),
    ({**NOT_FOUND, kn.FIND_SEEN_WORDS_FIELD: "сегодня в 16:33"},
     "Не нашёл: Максим. Последний раз видел сегодня в 16:33 у точки холл."),
])
def test_not_found_tells_when_and_where_the_person_was_seen_last(data, said):
    assert _said("rejected", data, reason=kn.FIND_NOT_FOUND) == said


def _never(journal, **extra):
    return {**SEARCH, kn.NAV_OUTCOME_FIELD: kn.FIND_NEVER_SEEN, "reason": kn.FIND_NEVER_SEEN,
            kn.FIND_JOURNAL_FIELD: journal, "places_known": 0, "places_checked": 0, **extra}


@pytest.mark.parametrize("data, said", [
    (_never(kn.FIND_JOURNAL_EMPTY), "Не встречал на этой карте: Максим."),
    (_never(kn.FIND_JOURNAL_EMPTY, name=None), "Не встречал такого человека на этой карте."),
    (_never(kn.FIND_JOURNAL_NO_MAP), "Не могу искать: карта не выбрана."),
    (_never(kn.FIND_JOURNAL_ERROR), "Не могу искать: журнал встреч не читается."),
])
def test_never_seen_says_what_is_with_the_journal(data, said):
    assert _said("rejected", data, reason=kn.FIND_NEVER_SEEN) == said


def _refused(kind, **extra):
    return {kn.APPROACH_NAME_FIELD: None, kn.NAV_TARGET_FIELD: "Максима", "places": 3, kn.NAV_OUTCOME_FIELD: kind,
            **extra}


@pytest.mark.parametrize("data, said", [
    (_refused(kn.APPROACH_UNKNOWN_NAME), "Не знаю человека по имени Максима."),
    (_refused(kn.APPROACH_PEOPLE_UNAVAILABLE), "Не могу узнать лица: служба лиц не отвечает."),
    (_refused(kn.APPROACH_VISION_SILENT), "Камера сейчас ничего не присылает."),
    (_refused("lock_held"), "Руль занят, не поеду."),
    (_refused("server_unavailable"), "Не могу поехать."),
])
def test_refusals_before_and_on_the_way_are_the_approach_and_motion_phrases(data, said):
    assert _said("rejected", data, reason=data[kn.NAV_OUTCOME_FIELD]) == said


def test_a_preempted_search_is_silent():
    assert phrase_key(_result("rejected", _refused(kn.NAV_PREEMPTED), reason=kn.NAV_PREEMPTED)) is None


def test_every_outcome_has_a_phrase_and_the_contract_values_hold():
    """Значения - контракт с тулом робота (vector, 17.12.2026 17:45Z: тул берёт их из ядра через ``getattr``)."""
    assert (kn.FIND_TOOL, kn.FIND_NOT_FOUND, kn.FIND_NEVER_SEEN) == ("find_person", "person_not_found",
                                                                       "person_never_seen")
    assert (kn.FIND_FOUND_AT_FIELD, kn.FIND_HERE, kn.FIND_AT_PLACE) == ("found_at", "here", "place")
    assert (kn.FIND_SEEN_WORDS_FIELD, kn.FIND_SEEN_PLACE_FIELD) == ("last_seen_words", "last_seen_place")
    assert (kn.FIND_JOURNAL_FIELD, kn.FIND_JOURNAL_STATES) == ("journal", ("empty", "no_map", "error"))
    for table in (kn.FIND_DONE, kn.FIND_FAILED, kn.FIND_STARTED):
        for key in kn.phrase_keys(table):
            assert key in phrases.catalog(), key
    assert kn.TOOL_PHRASES[FIND] is kn.FIND_TOOL_PHRASES


# -- исполнитель: обещание, поздний итог, снимок ---------------------------------------------------------------------


def test_the_search_is_promised_and_its_end_comes_late():
    async def scenario():
        trips = Trips({FIND: ("done", FOUND_THERE)}, held=(FIND,))
        [promise] = await trips.executor.run([MAXIM], SNAP, "t1")
        seen = trip_view(trips.executor.trips())
        trips.release()
        await _settled(trips)
        return trips, promise, seen

    trips, promise, seen = asyncio.run(scenario())
    assert promise.status == "pending" and phrase_from_result(promise).text == "Ищу: Максим."
    assert seen == {"driving": True, "searching": "Максим"}, "снимок: кого ищет робот - имя вызова"
    [found] = trips.late
    assert phrase_from_result(found).text == "Нашёл: Максим."


# -- ход: «Робот, найди Максима» -------------------------------------------------------------------------------------


@pytest.fixture
def search_visible(monkeypatch):
    """Тул в срезе голоса, как у робота после включения (в каталоге пакета он скрыт)."""
    tools_for = tools_view.tools_for
    monkeypatch.setattr(tools_view, "tools_for", lambda spec, owners=None: (*tools_for(spec, owners), FIND))


def test_with_the_tool_visible_find_offers_only_the_search_without_a_motion_verb(search_visible):
    offered = [tool.name for tool in available_tools(_snap(), text="Робот, найди Максима")]
    assert not motion_named("Робот, найди Максима")
    assert FIND in offered and "navigate_to_waypoint" not in offered and kn.APPROACH_TOOL not in offered
    other = [tool.name for tool in available_tools(_snap(), text="Робот, который час?")]
    assert FIND not in other


def _chat():
    return SessionSnapshot(agent="telegram", session_id="t", epoch=0, started_at=0.0, owners=OWNERS)


@pytest.mark.parametrize("snap, agent, text, group", [
    (_chat(), "telegram", "найди похожих на 71cda108", kn.FACES_GROUP),
    (_chat(), "telegram", "найди дубли", kn.FACES_GROUP),
    (_snap(), "personality", "найди трек про енота", "music"),
], ids=["similar_faces", "duplicates", "track"])
def test_find_with_words_of_a_group_does_not_push_the_group_out_of_the_slice(search_visible, snap, agent, text, group):
    """«Найди похожих» у чата (лица) и «найди трек» (музыка) - глагол поиска, но не поиск человека: поиск впереди
    вытеснял из среза последний тул группы (каталог робота 17.12.2026: склейка лиц ``merge_people``). Тул поиска -
    после групп, если влезает."""
    offered = [tool.name for tool in available_tools(snap, None, agent, text)]
    allowed = set(tools_view.tools_for(tools_view.agent_spec(agent), OWNERS))
    members = [name for name in kn.TOOL_GROUPS[group].tools if name in allowed]
    assert members and set(members) <= set(offered), "группа в срезе целиком"
    if FIND in offered:
        assert offered.index(FIND) > max(offered.index(name) for name in members), "поиск - после группы"


def test_find_without_words_of_a_group_still_stands_before_the_groups(search_visible):
    offered = [tool.name for tool in available_tools(_snap(), text="Робот, поищи Петра Сергеевича")]
    assert offered.index(FIND) == len(kn.TOOLS_ALWAYS)


def test_find_maxim_promises_at_once_and_says_the_end_when_it_happens(search_visible):
    async def scenario():
        ports = Ports([_answer(MAXIM)], {FIND: ("rejected", NOT_FOUND)}, held=(FIND,))
        engine = _engine(ports)
        await engine.run(Addressed("Робот, найди Максима", VOICE))
        closed_with = _texts(ports)
        ports.trips.release()
        await _settled(ports.trips)
        return ports, closed_with

    ports, closed_with = asyncio.run(scenario())
    assert closed_with == ["Ищу: Максим."]
    assert _texts(ports) == ["Ищу: Максим.", "Не нашёл: Максим. Последний раз видел вчера в 23:33 у точки холл."]
