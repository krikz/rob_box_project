"""Разворот к людям рядом - тул ``face_group`` в ядре (rob_box_project#6270, гид; тул vector, #6282).

Проба гида на стенде 19.12.2026 03:55Z: робот не разворачивался к гостям. Правило экскурсии (0.7.168) учило слепому
развороту ``move_direction`` на 180°, а гости на встрече стоят сбоку-сзади от старта. Тул ``face_group`` находит людей
лидаром и поворачивается к середине группы (``expected`` - к стольким ближайшим), никого не видно - 180°
(``source=default``); ``turn=false`` - только счёт (``people``). Ядру нужно: класс и владелец, шаг вереницы с
поручением по приезде, место в срезе (слова экскурсии и ход остановки), фразы исхода, правило экскурсии.

LLM нет: ответы модели - заготовки, владельцы - заглушки (``stop_stand``). Тул в каталоге пакета скрыт, как у робота
до открытия: здесь он видим (``face_group_visible``).
"""

import asyncio

import pytest

from rob_box_core.tool_catalog import CATALOG_SOURCE, PACKAGE_SOURCE, get_tool
from rob_box_dialog import action_chain as ac
from rob_box_dialog import knowledge as kn
from rob_box_dialog import tools_view
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, parse, validate
from rob_box_dialog.owners import owner_of
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.tools_view import available_tools, group_named, stop_slice
from rob_box_dialog.turn import Answer, outcome_phrase, settle, stop_place
from stop_stand import Ports, engine_for, trip, words  # noqa: E402 — стенд рядом

FACE = kn.FACE_GROUP_TOOL
LOOK_AROUND = "Повернись к гостям, посмотри, все ли двое здесь, и коротко расскажи о столовой."


@pytest.fixture(autouse=True)
def face_group_visible(monkeypatch):
    """Тул в срезе голоса, как у робота после открытия (в каталогах пакета и робота до пина он скрыт)."""
    tools_for = tools_view.tools_for
    monkeypatch.setattr(tools_view, "tools_for", lambda spec, owners=None: (*tools_for(spec, owners), FACE))


@pytest.fixture(autouse=True)
def _quick(monkeypatch):
    monkeypatch.setattr(kn, "STOP_SPEECH_POLL_S", 0.01)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


def result(status="done", **data):
    return ActionResult("t1/0", 0, "personality", FACE, kn.TOOL_CLASSES[FACE], status, None, data)


# --- тул в ядре -----------------------------------------------------------------------------------------------------


def test_face_group_is_a_motion_step_with_a_brief_its_owner_is_navigation():
    assert kn.TOOL_CLASSES[FACE] == "action.motion"
    assert FACE in kn.MOTION_TOOLS and FACE in kn.CHAIN_TRIP_TOOLS, "у шага-разворота бывает поручение по приезде"
    assert FACE in kn.STOP_MOTION_TOOLS and FACE in kn.TURN_IN_PLACE_TOOLS
    assert FACE not in kn.TRIP_ASK_TOOLS, "поворот на месте - не поездка, вопроса «Поехать?» нет"
    assert owner_of(FACE) == "navigation"


def test_the_package_catalog_has_the_tool_hidden_as_on_the_robot_before_opening():
    """В каталоге пакета тул скрыт, как у робота до открытия; у робота он открыт с пином ядра 0.7.169 - тест идёт с
    обоими каталогами (тесты робота читают каталог продукта по env)."""
    entry = get_tool(FACE)
    if CATALOG_SOURCE == PACKAGE_SOURCE:
        assert entry.llm_visible is False
    props = entry.parameters["properties"]
    assert props["expected"]["type"] == "integer" and props["turn"]["type"] == "boolean"
    assert "angle" in get_tool(kn.MOVE_DIRECTION_TOOL).parameters["properties"], "каталог пакета догнал робота (#6137)"


def test_a_tour_command_with_the_turn_to_people_is_valid():
    cmd = parse({"actions": [{"tool": FACE, "args": {"expected": 2}},
                             {"tool": kn.APPROACH_TOOL, "args": {}, kn.STOP_BRIEF_FIELD: "Поздоровайся с гостями."},
                             trip("столовая", LOOK_AROUND), trip("холл", "Попрощайся с гостями.")]})
    checked = validate(cmd, [FACE, kn.APPROACH_TOOL, "navigate_to_waypoint"])
    assert isinstance(checked, Command), checked
    assert ac.runs_as_chain(checked.actions) and not ac.over_limit(ac.chain_of(checked.actions))


# --- срез -----------------------------------------------------------------------------------------------------------


def _names(text):
    return [entry.name for entry in available_tools(Session("personality").snapshot, text=text)]


def test_tour_words_with_a_motion_verb_put_the_turn_to_people_in_the_slice():
    assert group_named("встреть гостей") and group_named("экскурсия по этажу") and not group_named("едь в зал")
    assert FACE in _names("Робот, ты гид: встреть двоих гостей, развернись к ним и проведи их в столовую.")
    assert FACE not in _names("Робот, поезжай в столовую."), "без слов экскурсии - нет"
    assert FACE not in _names("Робот, к нам пришли гости."), "без глагола движения - нет: база не едет по словам"


def test_the_stop_turn_sees_the_turn_to_people():
    snapshot = Session("personality").snapshot
    offered = available_tools(snapshot, text="[приехал: столовая. Поручение себе по приезде: повернись к гостям]")
    assert FACE in [entry.name for entry in stop_slice(offered, snapshot)]


# --- фразы исхода ---------------------------------------------------------------------------------------------------


def test_outcome_phrases_tell_the_turn_or_the_count():
    assert outcome_phrase([result(kind="turn", source="lidar", people=2, turned_deg=160)]) == "Повернулся к вам."
    assert outcome_phrase([result(kind="turn", source="default", people=0, turned_deg=180)]) == \
        "Развернулся: людей рядом не вижу."
    assert outcome_phrase([result(source="lidar", people=2, turn=False)]) == "Рядом вижу людей: 2."


# --- вереница -------------------------------------------------------------------------------------------------------


def test_the_place_of_a_turn_to_people_is_the_trip_before_it():
    chain = ac.chain_of(parse({"actions": [trip("столовая"), {"tool": FACE, "args": {"expected": 2},
                                                              kn.STOP_BRIEF_FIELD: LOOK_AROUND}]}).actions)
    assert stop_place(chain, 1) == "столовая"


def test_at_the_stop_the_turn_comes_back_to_the_model_and_then_it_speaks():
    """Поручение по приезде «повернись к гостям…»: ход остановки поворачивается одним действием, исход (сколько
    людей видит лидар) возвращается модели, фразы кода о повороте нет - говорит модель."""
    turn_to = Answer(parse({"actions": [{"tool": FACE, "args": {"expected": 2}}]}), "stub")
    ports = Ports([Answer(parse({"speech": "Идём в столовую!", "actions": [trip("столовая", LOOK_AROUND)]}), "stub"),
                   turn_to, words("Все здесь! Это столовая, тут обедают.")])

    async def main():
        engine = engine_for(ports)
        await engine.run(Addressed("Робот, ты гид: проведи гостей в столовую, развернись к ним и расскажи.", VOICE))
        await asyncio.wait_for(settle(engine), 10.0)

    asyncio.run(main())
    went = [row[1] for row in ports.log if row[0] == "go"]
    assert went == ["столовая", FACE]
    said = [row[1] for row in ports.log if row[0] == "say"]
    assert "Все здесь! Это столовая, тут обедают." in said
    assert not any(text.startswith("Повернулся") for text in said), "исход поворота ушёл модели, а не в динамики"
    tools_at_stop = ports.asked[1][1]
    assert FACE in tools_at_stop


# --- правило --------------------------------------------------------------------------------------------------------


def test_the_tour_rule_names_the_turn_to_people_in_words_not_by_the_hidden_name():
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == "tour"]
    assert "use the turn-to-people tool when you have it" in rule.text
    assert "give it how many you lead" in rule.text
    assert FACE not in rule.text, "имя скрытого тула учило бы модель звать то, чего у неё нет (#1810)"
