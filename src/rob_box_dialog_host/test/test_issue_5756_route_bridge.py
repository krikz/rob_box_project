"""Мост команд и маршрут с остановками: ответы модели со стенда дословно проходят без повтора (rob_box_project#5756).

Стенд этажа 14.12.2026, ядро 0.7.60, DeepSeek в режиме ``tool_choice``:

    12:30:32Z «Робот, поезжай к лестнице, потом скажи привет»
              ответ:  {"speech": "Сейчас поеду к лестнице и скажу привет.", "actions": [navigate_to_waypoint, speak_text]}
              вердикт ``invalid:speech_with_actions``, повтор без ``speech`` - снова ``speech_with_actions`` (мост
              переложил слова тула речи в ``speech``); спасена одна поездка, «Привет!» не прозвучал;
    12:32:45Z «Робот, поезжай в аудиторию 201, потом к лестнице»
              две поездки - ``invalid:single_action_class``, на повторе модель оставила одну.

Фейковый провайдер стоит за НАСТОЯЩИМ мостом (схема запроса, разбор, проверка, повтор).
"""

import asyncio

from rob_box_dialog import action_chain
from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command, Invalid
from rob_box_dialog.command import ToolCall as CommandCall
from rob_box_dialog.owners import OWNERS
from rob_box_dialog_host import command_bridge
from rob_box_dialog_host.command_bridge import CommandModeLLM
from rob_box_llm.provider import LLMMessage, LLMResponse, ProviderCapabilities, ToolCall
from rob_box_llm.providers.fake import FakeLLMProvider

#: Срез хода со стенда (``tools(12)`` в логе, без самого ``command``) и тул речи, который срез несёт всегда.
SLICE = ("speak_text", "memory_save", "memory_search", "get_current_time", "search_web", "play_animation",
         "navigate_to_waypoint", "list_waypoints", "move_direction", "save_waypoint", "stop_navigation",
         "get_current_pose")
TRIP_STAIRS = {"tool": "navigate_to_waypoint", "args": {"waypoint": "лестница"}}
HELLO = {"tool": "speak_text", "args": {"text": "Привет!"}}
#: Ответы модели дословно.
REPLY_12_30_32 = {"speech": "Сейчас поеду к лестнице и скажу привет.", "actions": [TRIP_STAIRS, HELLO]}
RETRY_12_30_34 = {"actions": [TRIP_STAIRS, HELLO]}
REPLY_12_32_45 = {"actions": [{"tool": "navigate_to_waypoint", "args": {"waypoint": "аудитория 201"}}, TRIP_STAIRS]}


def _ask(reply, heard):
    """Один запрос хода через мост: команда хода, строки лога моста и сколько раз спросили модель."""
    log, asked = [], []

    async def model(msgs, tools, settings) -> LLMResponse:
        asked.append([tool["function"]["name"] for tool in tools])
        return LLMResponse(content="", tool_calls=(ToolCall("c1", kn.COMMAND_TOOL, reply),), finish_reason="tool_calls")

    inner = FakeLLMProvider(on_complete=model, name="deepseek",
                            capabilities=ProviderCapabilities(tools=True, tool_choice=True))
    bridge = CommandModeLLM(inner, log=log.append, owners=OWNERS)
    messages = [LLMMessage(role="system", content="Ты робот."), LLMMessage(role="user", content=heard)]
    response = asyncio.run(bridge.complete(messages, tools=command_bridge._schemas(SLICE)))
    return response.command, log, asked


def test_live_reply_with_a_greeting_after_the_trip_is_a_valid_route_command():
    command, log, asked = _ask(REPLY_12_30_32, "Робот, поезжай к лестнице, потом скажи привет")
    assert isinstance(command, Command) and len(asked) == 1, "повтора нет: ответ модели валиден как есть"
    assert command.speech == REPLY_12_30_32["speech"]  # план до шагов
    (step,) = command.actions
    assert (step.tool, step.args["waypoint"], step.say) == ("navigate_to_waypoint", "лестница", "Привет!")
    assert action_chain.runs_as_chain(command.actions)
    (line,) = [row for row in log if command_bridge.COMMAND_LOG_MARK in row and "verdict=" in row]
    assert "verdict=command" in line and "actions=['navigate_to_waypoint'] stop_speech=1" in line
    assert "speech_dropped=0" in line, "план вереницы звучит до шагов: это не отброшенная речь"


def test_live_retry_without_speech_keeps_the_greeting_for_the_arrival_too():
    command, _log, asked = _ask(RETRY_12_30_34, "Робот, поезжай к лестнице, потом скажи привет")
    assert isinstance(command, Command) and len(asked) == 1
    assert command.speech is None and command.actions[0].say == "Привет!"


def test_words_before_the_first_trip_are_the_plan_and_words_after_it_stay_with_the_trip():
    reply = {"actions": [{"tool": "speak_text", "args": {"text": "Объеду кабинеты."}}, TRIP_STAIRS, HELLO]}
    command, _log, asked = _ask(reply, "Робот, поезжай к лестнице и скажи там привет")
    assert isinstance(command, Command) and len(asked) == 1
    assert command.speech == "Объеду кабинеты." and [(a.tool, a.say) for a in command.actions] == [
        ("navigate_to_waypoint", "Привет!")]


def test_live_reply_with_two_trips_is_a_route_and_needs_no_retry():
    command, log, asked = _ask(REPLY_12_32_45, "Робот, поезжай в аудиторию 201, потом к лестнице")
    assert isinstance(command, Command) and len(asked) == 1
    assert [a.args["waypoint"] for a in command.actions] == ["аудитория 201", "лестница"]
    assert not [row for row in log if "single_action_class" in row]


def test_history_shows_salvaged_trips_with_their_words_as_the_model_wrote_them():
    """Продолжение запроса данными (``model_call``): спасённые действия отвергнутой команды - в той же форме, что у
    валидной, слова остановки идут тулом речи за своей поездкой."""
    salvage = (CommandCall("navigate_to_waypoint", {"waypoint": "лестница"}, say="Привет!"),)
    call = command_bridge.model_call(Invalid("done_claim", salvage=salvage))
    assert call.arguments == {"actions": [TRIP_STAIRS, HELLO]}
    assert command_bridge.model_call(Invalid("done_claim")).arguments == {}


def test_request_tells_the_model_how_to_speak_at_a_stop():
    """Схема запроса называет тул речи среди ``actions[].tool``, а добавка о форме ответа - когда его звать."""
    seen = {}

    async def model(msgs, tools, settings) -> LLMResponse:
        seen["system"] = msgs[0].content
        seen["command"] = next(tool for tool in tools if tool["function"]["name"] == kn.COMMAND_TOOL)
        return LLMResponse(content="", tool_calls=(ToolCall("c1", kn.COMMAND_TOOL, REPLY_12_32_45),),
                           finish_reason="tool_calls")

    inner = FakeLLMProvider(on_complete=model, name="deepseek",
                            capabilities=ProviderCapabilities(tools=True, tool_choice=True))
    bridge = CommandModeLLM(inner, owners=OWNERS)
    messages = [LLMMessage(role="system", content="Ты робот."), LLMMessage(role="user", content="поезжай")]
    asyncio.run(bridge.complete(messages, tools=command_bridge._schemas(SLICE)))
    offered = seen["command"]["function"]["parameters"]["properties"]["actions"]["items"]["properties"]["tool"]["enum"]
    assert "speak_text" in offered and "navigate_to_waypoint" in offered
    assert "сразу ПОСЛЕ этой поездки" in seen["system"] and "маршрут" in seen["system"]
