"""Цель маршрута вместо числа точек: «продай пять газет» (rob_box_project#6270, шаг 2, первая версия).

Слово владельца (ТГ 18.12.2026 22:39Z): «интересно, чтоб было не определённое количество точек, а какая-то цель,
например продай пять товаров». Стенд HIL 18.12.2026 23:17Z (ядро 0.7.161): «продай пять газет» - модель разложила
жёсткий маршрут из пяти точек, по газете на точку; продано 4 из 5 - дальше не поехала, в холл не вернулась, итога не
сказала.

Первая версия: у команды поле ``goal`` (что и сколько), маршрут к ней - поездки с поручением по приезде и дорога
обратно; ход на остановке и ответ людей там отмечают сделанное полем ``goal_done``; цель выполнена - вереница не едет
на оставшиеся остановки со словами (последний шаг - дорога обратно - едет), итог «Продано N из M.» говорит код.

LLM нет: ответы модели - заготовки, владельцы - заглушки (``stop_stand``).
"""

import asyncio

import pytest

from rob_box_dialog import action_chain as ac
from rob_box_dialog import command as cm
from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, Form, Goal, parse, validate
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, _Turn, command_form, settle
from stop_stand import LOOK, SPEAK, TRIP, Checked, Ports, engine_for, trip, words  # noqa: E402

TOOLS = [TRIP, "list_waypoints", "memory_save", "memory_search", LOOK, SPEAK]
SELL = "Предложи газету тем, кто там есть, коротко и весело, спроси «Берёте?»."
GOAL = {"kind": "sell", "target": 3, "item": "газета"}
ORDER = "Робот, ты кот Бегемот: продай три газеты, езди по этажу, пока не продашь, и вернись в холл."


@pytest.fixture(autouse=True)
def _short_reply_windows(monkeypatch):
    """Никто не отвечает: окно ответа на остановке - один шаг опроса."""
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


def route(goal=GOAL, places=("столовая", "аудитория 101", "аудитория 102", "деканат")):
    """Маршрут коммивояжёра с целью: остановки с поручением продать и дорога обратно в холл."""
    raw = {"speech": "Пошёл продавать газеты.", "actions": [trip(p, SELL) for p in places] + [trip("холл")]}
    if goal is not None:
        raw[kn.GOAL_FIELD] = goal
    return parse(raw)


def sold(text, done=None):
    """Ответ модели в ходе на остановке: слова и сколько продано."""
    raw = {"speech": text}
    if done is not None:
        raw[kn.GOAL_DONE_FIELD] = done
    return Answer(parse(raw), "stub")


def note(done, target=3, item=" (газета)"):
    return " " + kn.GOAL_NOTE.format(verb=kn.GOAL_VERBS["sell"], target=target, item=item, done=done)


# --- схема и промпт ------------------------------------------------------------------------------------------------


def test_command_schema_has_the_goal_and_the_count_with_their_limits():
    props = kn.command_schema()["properties"]
    goal = props[kn.GOAL_FIELD]
    assert goal["properties"]["kind"]["enum"] == list(kn.GOAL_KINDS) and goal["required"] == ["kind", "target"]
    assert goal["properties"]["target"] == {"type": "integer", "minimum": 1, "maximum": kn.GOAL_TARGET_MAX}
    assert props[kn.GOAL_DONE_FIELD] == {"type": "integer", "minimum": 0, "maximum": kn.GOAL_TARGET_MAX}
    assert {kn.GOAL_FIELD, kn.GOAL_DONE_FIELD} <= set(kn.FORM_FIELDS)


def test_prompt_tells_the_goal_route_and_closes_lines_with_the_fields():
    fragment = kn.prompt_fragment()
    assert "- goal: цель с числом («продай пять газет»" in fragment and "по точке на штуку не раскладывай" in fragment
    assert "- goal_done: сколько по цели маршрута сделано в этом ходе" in fragment
    closed = kn.prompt_fragment(cm.form_schema(kn.command_schema("json"), Form(goal=False, goal_done=False)))
    assert "- goal:" not in closed and "- goal_done:" not in closed


def test_every_goal_kind_has_a_verb_and_a_result_phrase():
    for kind in kn.GOAL_KINDS:
        assert kn.GOAL_VERBS[kind]
        assert phrases.text(kn.GOAL_RESULT_PHRASES[kind], done=4, target=5).endswith("4 из 5.")


# --- разбор ----------------------------------------------------------------------------------------------------------


def test_goal_and_count_are_parsed_and_survive_the_round_trip():
    cmd = route()
    assert cmd.goal == Goal("sell", 3, "газета") and not cmd.dropped
    done = parse({"speech": "Держите!", kn.GOAL_DONE_FIELD: 2})
    assert done.goal_done == 2
    for parsed in (cmd, done):
        assert parse(cm.to_args(parsed)) == parsed


@pytest.mark.parametrize("bad", [
    {"kind": "buy", "target": 3}, {"kind": "sell", "target": 0}, {"kind": "sell", "target": kn.GOAL_TARGET_MAX + 1},
    {"kind": "sell", "target": "3"}, {"kind": "sell", "target": True}, {"kind": "sell", "target": 3, "item": 5},
    {"target": 3}, "продай три", 3,
])
def test_a_broken_goal_is_dropped_not_the_route(bad):
    cmd = route(goal=bad)
    assert isinstance(cmd, Command) and cmd.goal is None and kn.GOAL_FIELD in cmd.dropped
    assert len(cmd.actions) == 5, "поездки маршрута едут и без счёта"


@pytest.mark.parametrize("bad", [-1, kn.GOAL_TARGET_MAX + 1, "2", True, 1.5])
def test_a_broken_count_is_dropped_not_the_answer(bad):
    cmd = parse({"speech": "Держите!", kn.GOAL_DONE_FIELD: bad})
    assert isinstance(cmd, Command) and cmd.goal_done is None and kn.GOAL_DONE_FIELD in cmd.dropped
    assert cmd.speech == "Держите!"


def test_long_item_is_cut_to_its_limit():
    long_item = "г" * (kn.GOAL_ITEM_MAX_CHARS + 10)
    assert route(goal={"kind": "give", "target": 2, "item": long_item}).goal.item == "г" * kn.GOAL_ITEM_MAX_CHARS


# --- проверка команды ----------------------------------------------------------------------------------------------


def test_goal_without_a_route_is_dropped():
    cmd = parse({"speech": "Сейчас продам.", kn.GOAL_FIELD: GOAL})
    checked = validate(cmd, TOOLS)
    assert isinstance(checked, Command) and checked.goal is None and kn.GOAL_FIELD in checked.dropped


def test_goal_and_count_where_the_form_closed_them_are_dropped():
    checked = validate(route(), TOOLS, form=Form(goal=False))
    assert isinstance(checked, Command) and checked.goal is None and kn.GOAL_FIELD in checked.dropped
    answer = validate(parse({"speech": "Держите!", kn.GOAL_DONE_FIELD: 1}), TOOLS, form=Form(goal_done=False))
    assert isinstance(answer, Command) and answer.goal_done is None and kn.GOAL_DONE_FIELD in answer.dropped


def test_goal_route_is_a_valid_chain():
    checked = validate(route(), TOOLS)
    assert isinstance(checked, Command) and checked.goal == Goal("sell", 3, "газета")
    assert ac.runs_as_chain(checked.actions)


# --- форма хода -------------------------------------------------------------------------------------------------------


def _form(source, goal_open=False, text="продай три газеты"):
    return command_form(_Turn("t1", 0, text, source, deadline=None), Session("personality").snapshot,
                        goal_open=goal_open)


def test_a_person_may_set_a_goal_the_stop_turn_may_not():
    assert _form(VOICE).goal is True
    assert _form(kn.STOP_SOURCE).goal is False and _form(kn.STOP_REPLY_SOURCE).goal is False


def test_the_count_is_open_only_while_a_goal_route_runs():
    assert _form(VOICE).goal_done is False and kn.GOAL_DONE_FIELD in _form(VOICE).closed()
    assert _form(kn.STOP_SOURCE, goal_open=True).goal_done is True
    assert _form(VOICE, goal_open=True).goal_done is True, "«робот, беру две» с вейком на остановке - тоже продажа"


# --- вереница с целью ----------------------------------------------------------------------------------------------


def drive(ports, text=ORDER):
    async def main():
        engine = engine_for(ports)
        agg = await engine.run(Addressed(text, VOICE))
        await settle(engine)
        return engine, agg

    return asyncio.run(main())


def test_goal_met_the_route_skips_the_rest_of_the_stops_goes_back_and_says_the_result():
    """Цель 3: в столовой взяли одну, в 101-й - ни одной, в 102-й - две. В деканат робот не едет, в холл - едет,
    итог - «Продано 3 из 3.»."""
    ports = Ports([Answer(route(), "stub"), sold("Держите, свежая!", 1), sold("Жаль, в другой раз."),
                   sold("Две - пожалуйста!", 2)])
    engine, _agg = drive(ports)
    went = [row[1] for row in ports.log if row[0] == "go"]
    assert went == ["столовая", "аудитория 101", "аудитория 102", "холл"], "в деканат - мимо: цель выполнена"
    said = [row[1] for row in ports.log if row[0] == "say"]
    assert said[-1].endswith(phrases.text(kn.GOAL_RESULT_PHRASES["sell"], done=3, target=3))
    assert not engine.chains


def test_each_stop_turn_sees_how_much_is_done():
    ports = Ports([Answer(route(), "stub"), sold("Держите!", 1), sold("Жаль."), sold("Две!", 2)])
    drive(ports)
    stops = [messages[-1]["content"] for messages, _tools in ports.asked[1:]]
    assert stops[0].endswith(note(0)) and stops[1].endswith(note(1)) and stops[2].endswith(note(1))
    assert kn.STOP_NOTE.format(place="столовая", brief=SELL) in stops[0], "пометка приезда - на месте, цель - после"


def test_goal_not_met_the_route_goes_to_the_end_and_says_how_much():
    """Места плана кончились, цель не выполнена: модель на «куда ещё» (шаг 2б) промолчала - робот едет обратно."""
    ports = Ports([Answer(route(), "stub"), sold("Держите!", 1), sold("Жаль."), sold("Жаль."), sold("Жаль."),
                   Answer(parse({"passed": "nothing_to_say"}), "stub")])
    drive(ports)
    went = [row[1] for row in ports.log if row[0] == "go"]
    assert went == ["столовая", "аудитория 101", "аудитория 102", "деканат", "холл"]
    said = [row[1] for row in ports.log if row[0] == "say"]
    assert said[-1].endswith(phrases.text(kn.GOAL_RESULT_PHRASES["sell"], done=1, target=3))


def test_the_last_step_goes_even_if_it_is_a_stop_with_words():
    """Маршрут без дороги обратно: последняя точка - тоже остановка; по выполненной цели робот всё равно туда едет -
    последний шаг плана не пропускается."""
    cmd = parse({"actions": [trip("столовая", SELL), trip("аудитория 101", SELL)], kn.GOAL_FIELD: GOAL | {"target": 1}})
    ports = Ports([Answer(cmd, "stub"), sold("Держите!", 1), sold("Тут никого.")])
    drive(ports)
    assert [row[1] for row in ports.log if row[0] == "go"] == ["столовая", "аудитория 101"]


def test_route_without_a_goal_is_as_before():
    ports = Ports([Answer(route(goal=None), "stub"), words("Держите!"), words("Жаль."), words("Две!"),
                   words("Никого.")])
    drive(ports)
    went = [row[1] for row in ports.log if row[0] == "go"]
    assert went == ["столовая", "аудитория 101", "аудитория 102", "деканат", "холл"]
    assert not any("Продано" in row[1] for row in ports.log if row[0] == "say")
    assert not any("цель маршрута" in messages[-1]["content"] for messages, _tools in ports.asked)


def test_the_bridge_accepts_the_count_in_the_stop_turn():
    """Через проверку моста, как на роботе: в ходе на остановке форма открывает ``goal_done`` - счёт доходит."""
    ports = Checked([Answer(route(), "stub"), sold("Держите!", 2), sold("Ещё одну!", 1)])
    drive(ports)
    assert ports.judged[1:3] == [[], []], "ответы хода на остановке прошли проверку"
    went = [row[1] for row in ports.log if row[0] == "go"]
    assert went == ["столовая", "аудитория 101", "холл"], "три продано на двух остановках - дальше мимо"
