"""Мост команд: «Еду в деканат.» рядом с поездкой проходит с первого ответа модели (rob_box_project#5789).

Сеанс владельца на стенде этажа 14.12.2026, DeepSeek в режиме ``tool_choice``: два ответа модели на простую команду
поездки были отбиты ``speech_with_actions`` и стоили второго запроса (789 и 989 мс). Фейковый провайдер стоит за
НАСТОЯЩИМ мостом (схема запроса, разбор, проверка, повтор).
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command, Invalid
from rob_box_dialog.owners import OWNERS
from rob_box_dialog_host import command_bridge
from rob_box_dialog_host.command_bridge import CommandModeLLM
from rob_box_llm.provider import LLMMessage, LLMResponse, ProviderCapabilities, ToolCall
from rob_box_llm.providers.fake import FakeLLMProvider

#: Срез хода со стенда (``tools(12)`` в логе, без самого ``command``) и тул речи, который срез несёт всегда.
SLICE = ("speak_text", "memory_save", "memory_search", "get_current_time", "search_web", "play_animation",
         "navigate_to_waypoint", "move_direction", "list_waypoints", "save_waypoint", "stop_navigation",
         "get_current_pose")
#: Ответы модели дословно.
REPLY_15_24_17 = {"speech": "Еду в деканат.",
                  "actions": [{"tool": "navigate_to_waypoint", "args": {"waypoint": "деканат"}}]}
REPLY_15_25_45 = {"speech": "Еду в столовую. Пирожок сам купить не смогу, денег и рук у меня нет.",
                  "actions": [{"tool": "navigate_to_waypoint", "args": {"waypoint": "столовая"}}]}


def _ask(replies, heard):
    log, left = [], list(replies)

    async def model(msgs, schemas, settings) -> LLMResponse:
        reply = left.pop(0)
        return LLMResponse(content="", tool_calls=(ToolCall("c1", kn.COMMAND_TOOL, reply),), finish_reason="tool_calls")

    inner = FakeLLMProvider(on_complete=model, name="deepseek",
                            capabilities=ProviderCapabilities(tools=True, tool_choice=True))
    bridge = CommandModeLLM(inner, log=log.append, owners=OWNERS)
    messages = [LLMMessage(role="system", content="Ты робот."), LLMMessage(role="user", content=heard)]
    response = asyncio.run(bridge.complete(messages, tools=command_bridge._schemas(SLICE)))
    return response.command, log, len(replies) - len(left)


@pytest.mark.parametrize("reply,heard", [
    (REPLY_15_24_17, "едет в деканат и узнает числится ли он или нет"),
    (REPLY_15_25_45, "поедь в столовой и купи пирожок"),
])
def test_live_reply_with_a_plan_next_to_the_trip_needs_no_retry(reply, heard):
    command, log, asked = _ask([reply], heard)
    assert asked == 1 and isinstance(command, Command), "повтора нет: ответ модели валиден как есть"
    assert command.speech == reply["speech"] and [a.tool for a in command.actions] == ["navigate_to_waypoint"]
    lines = [row for row in log if command_bridge.COMMAND_LOG_MARK in row]
    assert not [row for row in lines if "retry=" in row]
    (line,) = [row for row in lines if "verdict=" in row]
    assert "verdict=command" in line and "speech_dropped=0" in line, "план поездки звучит: это не отброшенная речь"


def test_arrival_words_in_the_plan_still_cost_a_retry():
    lie = {**REPLY_15_24_17, "speech": "Приехал в деканат."}
    command, _log, asked = _ask([lie, {"actions": REPLY_15_24_17["actions"]}], "едет в деканат")
    assert asked == 2 and isinstance(command, Command) and command.speech is None


def test_speech_next_to_a_short_manoeuvre_is_still_dropped_in_the_log():
    reply = {"speech": "Вот, еду вперёд.", "actions": [{"tool": "move_direction", "args": {"direction": "forward"}}]}
    command, log, _asked = _ask([reply, reply], "едь вперёд")
    assert isinstance(command, (Command, Invalid))
    assert [row for row in log if "speech_with_actions" in row], "короткий манёвр планом не объявляется"
