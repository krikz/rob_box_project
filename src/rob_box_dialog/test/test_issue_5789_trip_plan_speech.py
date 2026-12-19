"""«Едь в деканат»: модель пишет «Еду в деканат.» рядом с поездкой - это план поездки, а не речь при действиях
(rob_box_project#5789).

Сеанс владельца на стенде этажа 14.12.2026, ядро 0.7.62, журнал ``voice-assistant``:

    15:24:17.542 STT «робокс едет в деканат и узнает числится ли он или нет»
    15:24:17.972 ответ модели {"speech": "Еду в деканат.", "actions": [navigate_to_waypoint деканат]}
    15:24:18.520 verdict=invalid:speech_with_actions, повтор (789 мс) - модель убрала speech
    15:24:22.328 TTS «Еду к точке деканат.» - первые слова через 4,8 с после реплики

Та же команда со словами на приезд шла вереницей, и речь модели звучала планом через 1,7 с. Модель оба раза
написала то, что код потом сказал сам, - на три секунды позже и после лишнего запроса.

Теперь речь рядом с одной поездкой звучит сразу, до вызова тула; обещание кода «Еду к точке …» после окна старта не
повторяется; отказ за окно старта и поздний итог говорит код, как раньше. Исполнитель и движок - настоящие (обвязка
``test_issue_5632_long_trips``), тулы и модель - заглушки.
"""

import asyncio
import logging
from types import SimpleNamespace

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, Invalid, ToolCall, parse, plans_trip, validate
from rob_box_dialog.session import Session
from rob_box_dialog.turn import TurnEngine, voice_trip_plan
from test_issue_5632_long_trips import ALREADY, POINT, TRIP, UNKNOWN, WINDOW_S, Ports, _answer, _engine, _settled, _texts

#: Ответ модели из сеанса дословно и речь к поездке в точку обвязки.
LIVE = {"speech": "Еду в деканат.", "actions": [{"tool": "navigate_to_waypoint", "args": {"waypoint": "деканат"}}]}
PLAN = "Еду в аудиторию двести двенадцать."
SLICE = ("memory_save", "memory_search", "get_current_time", "search_web", "play_animation", "navigate_to_waypoint",
         "navigate_to_coordinates", "move_direction", "list_waypoints", "save_waypoint", "stop_navigation",
         "get_current_pose", "play_sound", "stop_music")


@pytest.fixture(autouse=True)
def short_window(monkeypatch):
    monkeypatch.setattr(kn, "TRIP_START_WINDOW_S", WINDOW_S)


# ---------------------------------------------------------------------------------------------------------------
# 1. валидатор: речь рядом с одной поездкой - план, а не нарушение
# ---------------------------------------------------------------------------------------------------------------


def test_live_reply_is_a_valid_command_with_its_speech():
    result = validate(parse(LIVE), SLICE)
    assert isinstance(result, Command), getattr(result, "reason", result)
    assert result.speech == "Еду в деканат." and [a.tool for a in result.actions] == ["navigate_to_waypoint"]


@pytest.mark.parametrize("call", [
    {"tool": "navigate_to_waypoint", "args": {"waypoint": "деканат"}},
    {"tool": "navigate_to_coordinates", "args": {"x": 1.0, "y": 2.0}},
])
def test_every_trip_to_a_goal_takes_a_plan(call):
    assert call["tool"] in kn.LATE_SPOKEN_TOOLS
    result = validate(parse({"speech": "Еду.", "actions": [call]}), SLICE)
    assert isinstance(result, Command) and plans_trip(result)


def _command(speech, *calls):
    return Command(speech=speech, actions=tuple(calls))


@pytest.mark.parametrize("cmd,plans", [
    (_command(PLAN, TRIP), True),
    (_command(None, TRIP), False),                                                   # без речи плана нет
    (_command(PLAN, TRIP, ToolCall("memory_save", {"fact": "x"})), True),            # тихое действие рядом не мешает
    (_command(PLAN, ToolCall("navigate_to_waypoint", {"waypoint": "а"}, say="Привет!")), False),   # слова остановки - вереница
    (_command(PLAN, TRIP, ToolCall("navigate_to_waypoint", {"waypoint": "б"})), False),            # две поездки - маршрут
    (_command(PLAN, ToolCall("move_direction", {"direction": "вперёд"})), False),    # короткий манёвр - не поездка к цели
    (_command(PLAN, TRIP, ToolCall("stop_music", {})), False),                       # второе громкое действие
    (_command(PLAN, TRIP, ToolCall("play_sound", {"sound": "robot_affirm"})), True),  # звук - тихое действие (#4320)
    (_command(PLAN), False),
])
def test_plans_trip_table(cmd, plans):
    assert plans_trip(cmd) is plans


@pytest.mark.parametrize("speech", ["Приехал в деканат.", "Готово, доехал до деканата.", "Подъехал к деканату."])
def test_words_about_arrival_in_the_plan_are_a_violation(speech):
    """План звучит ДО поездки: «приехал» в нём - неправда, хотя тул поездки в команде есть."""
    result = validate(parse({**LIVE, "speech": speech}), SLICE)
    assert isinstance(result, Invalid) and result.reason == kn.VIOLATION_DONE_CLAIM
    assert "в плане до шагов" in result.all[0].detail


@pytest.mark.parametrize("call", [
    {"tool": "stop_music", "args": {}},
    {"tool": "move_direction", "args": {"direction": "вперёд"}},
])
def test_speech_next_to_another_loud_action_is_still_a_violation(call):
    result = validate(parse({"speech": "Вот, пожалуйста.", "actions": [call]}), SLICE)
    assert isinstance(result, Invalid) and result.reason == kn.VIOLATION_SPEECH_WITH_ACTIONS


def test_trip_and_another_loud_action_with_speech_is_not_a_one_trip_plan():
    """Поездка и запись точки одной командой - два шага вереницы: речь - её план до шагов, это правило старше
    этой правки."""
    calls = [LIVE["actions"][0], {"tool": "save_waypoint", "args": {"name": "диван"}}]
    result = validate(parse({"speech": "Сейчас съезжу и запомню там диван.", "actions": calls}), SLICE)
    assert isinstance(result, Command) and not plans_trip(result)


def test_promise_in_the_plan_is_judged_because_the_plan_is_heard():
    """Речь плана звучит - значит, её обещания судятся: «включу музыку» без тула музыки рядом с поездкой - нарушение."""
    result = validate(parse({**LIVE, "speech": "Еду в деканат и включу там музыку."}),
                      (*SLICE, "request_music", "stop_music"))
    assert isinstance(result, Invalid) and kn.VIOLATION_MUSIC_PROMISE in {v.reason for v in result.all}


def test_prompt_shows_the_plan_of_one_trip():
    assert "«Еду в деканат.»" in kn.prompt_fragment()


# ---------------------------------------------------------------------------------------------------------------
# 2. ход: план звучит до поездки, обещание кода его не повторяет
# ---------------------------------------------------------------------------------------------------------------


class EarlyPorts(Ports):
    """Порты обвязки #5632, что помнят, сколько реплик прозвучало к моменту вызова тула."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.said_before_call = []

    async def execute(self, actions, snapshot, turn_id):
        self.said_before_call.append(_texts(self))
        return await super().execute(actions, snapshot, turn_id)


def _drive(ports, engine=None):
    async def scenario():
        machine = engine or _engine(ports)
        agg = await machine.run(Addressed("Робот, едь в аудиторию 212", VOICE))
        closed_with = _texts(ports)
        ports.trips.release()
        await _settled(ports.trips)
        return agg, closed_with

    return asyncio.run(scenario())


def test_plan_sounds_before_the_tool_is_called_and_is_not_repeated_by_the_code(caplog):
    ports = EarlyPorts([_answer(TRIP, speech=PLAN)])
    with caplog.at_level(logging.INFO):
        agg, closed_with = _drive(ports)
    assert "не звучит" not in caplog.text, "журнал не зовёт сказанный план речью, что не прозвучала"
    assert ports.said_before_call == [[PLAN]], "речь модели звучит до вызова тула поездки, а не после окна старта"
    assert closed_with == [PLAN], "обещание кода «Еду к точке …» не повторяет сказанное"
    assert (agg.stage, agg.status) == ("done", "finished")
    assert _texts(ports) == [PLAN, f"Приехал на точку {POINT}."], "итог по приезде говорит код, как раньше"
    assert ports.modes == [True], "поездка осталась обычной: ход ждёт окно старта, не весь путь"


def test_without_speech_the_code_promises_as_before():
    ports = EarlyPorts([_answer(TRIP)])
    _drive(ports)
    assert ports.said_before_call == [[]]
    assert _texts(ports) == [f"Еду к точке {POINT}.", f"Приехал на точку {POINT}."]


@pytest.mark.parametrize("outcome,said", [
    (("rejected", UNKNOWN), f"Не знаю точку {POINT}."),
    (("done", ALREADY), f"Я уже на точке {POINT}."),
])
def test_outcome_inside_the_start_window_follows_the_plan(outcome, said):
    """Отказ или «уже на точке» приходит за окно старта: план уже сказан, следом - честная фраза кода об исходе."""
    ports = EarlyPorts([_answer(TRIP, speech=PLAN)], {"navigate_to_waypoint": outcome}, held=())
    _drive(ports)
    assert _texts(ports) == [PLAN, said]
    if outcome[0] == "rejected":
        assert ports.said[-1][1] == "sad"


def test_late_failure_is_still_said_by_the_code():
    aborted = {"outcome": "aborted", "reason": "aborted", "target": POINT}
    ports = EarlyPorts([_answer(TRIP, speech=PLAN)], {"navigate_to_waypoint": ("rejected", aborted)})
    _drive(ports)
    assert _texts(ports) == [PLAN, f"Не доехал до точки {POINT}: навигация прервалась."]


def _greeting(speech):
    """Поездка и знакомство одной командой: ``register_speaker`` - тихое действие со своей фразой успеха."""
    meet = ToolCall("register_speaker", {"name": "Борис"})
    ports = EarlyPorts([_answer(TRIP, meet, speech=speech)])
    _drive(ports)
    return _texts(ports)


def test_quiet_action_next_to_the_trip_stays_quiet_under_the_plan():
    """Речь модели прозвучала (план) - простой успех тихого действия рядом молчит, как рядом с любой звучащей речью
    (``respond.audible``), и обещание кода не возвращается."""
    assert _greeting(PLAN) == [PLAN, f"Приехал на точку {POINT}."]


def test_quiet_action_without_speech_is_reported_by_the_code_as_before():
    said = _greeting(None)
    assert said[0] != PLAN and f"Еду к точке {POINT}." in said[0] and "Борис" in said[0]


def test_trip_already_made_in_this_turn_gets_no_plan():
    """Поездка в этом ходе уже исполнена (повтор модели, к исполнению её нет): плана нет, речь остаётся в команде."""
    said = []
    engine = SimpleNamespace(session=SimpleNamespace(snapshot=SimpleNamespace(agent="personality")),
                             _say=lambda *args: said.append(args[1]))
    turn = SimpleNamespace(trip_voiced=False)
    cmd = _command(PLAN, TRIP)
    assert voice_trip_plan(engine, turn, cmd, ()) is cmd and said == [] and turn.trip_voiced is False
    spoken = voice_trip_plan(engine, turn, cmd, (TRIP,))
    assert said == [PLAN] and turn.trip_voiced is True and spoken.speech is None and spoken.actions == cmd.actions


def test_chat_agent_keeps_the_code_line_next_to_the_model_text():
    """Чат Telegram: речь - текст в чат рядом с фразой кода о поездке, как было; план до тула там не вводится."""
    ports = EarlyPorts([_answer(TRIP, speech=PLAN)])
    ids = iter(f"t{n}" for n in range(1, 100))
    engine = ports.bind(TurnEngine(Session(kn.TEXT_CHANNEL_AGENT), ports, system_prompt="Ты робот.",
                                   new_id=lambda: next(ids)))
    _drive(ports, engine)
    assert ports.said_before_call == [[]]
    assert _texts(ports)[:2] == [f"Еду к точке {POINT}.", PLAN]
