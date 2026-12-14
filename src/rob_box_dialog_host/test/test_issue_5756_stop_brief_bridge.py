"""Мост команд: поручение по приезде (поле ``then`` у поездки) доходит до хода целым (rob_box_project#5756, шаг 2).

Слово владельца 14.12.2026 18:19Z: «едь до кафедры, глянь, Фёдор Иванович там? если там - передай, чтобы он шёл сюда».
Фейковый провайдер стоит за НАСТОЯЩИМ мостом: схема запроса, разбор, проверка, строка лога.
"""

import asyncio

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command
from rob_box_dialog.owners import OWNERS
from rob_box_dialog_host import command_bridge
from rob_box_dialog_host.command_bridge import CommandModeLLM
from rob_box_llm.provider import LLMMessage, LLMResponse, ProviderCapabilities, ToolCall
from rob_box_llm.providers.fake import FakeLLMProvider

SLICE = ("speak_text", "memory_save", "memory_search", "get_current_time", "search_web", "play_animation",
         "navigate_to_waypoint", "move_direction", "list_waypoints", "save_waypoint", "stop_navigation",
         "get_current_pose")
HEARD = "едь до кафедры, глянь, Фёдор Иванович там? если там, передай, чтобы шёл в мастерскую, и возвращайся"
BRIEF = "Глянь, там ли Фёдор Иванович. Если там - скажи ему зайти в мастерскую."
REPORT = "Доложи, передал ли."


def trip(name, then=None, words=None):
    items = [{"tool": "navigate_to_waypoint", "args": {"waypoint": name}}]
    if then:
        items[0][kn.STOP_BRIEF_FIELD] = then
    if words:
        items.append({"tool": "speak_text", "args": {"text": words}})
    return items


def _ask(reply):
    log, seen = [], []

    async def model(msgs, schemas, settings) -> LLMResponse:
        seen.append(schemas)
        return LLMResponse(content="", tool_calls=(ToolCall("c1", kn.COMMAND_TOOL, reply),), finish_reason="tool_calls")

    inner = FakeLLMProvider(on_complete=model, name="deepseek",
                            capabilities=ProviderCapabilities(tools=True, tool_choice=True))
    bridge = CommandModeLLM(inner, log=log.append, owners=OWNERS)
    messages = [LLMMessage(role="system", content="Ты робот."), LLMMessage(role="user", content=HEARD)]
    response = asyncio.run(bridge.complete(messages, tools=command_bridge._schemas(SLICE)))
    lines = [row for row in log if command_bridge.COMMAND_LOG_MARK in row and "verdict=" in row]
    return response.command, lines, seen


def test_errand_reply_with_briefs_passes_the_bridge_at_once_and_keeps_them():
    reply = {"speech": "Еду на кафедру, гляну Фёдора Ивановича.",
             "actions": trip("кафедра", BRIEF) + trip("мастерская", REPORT)}
    command, lines, seen = _ask(reply)
    assert len(seen) == 1 and isinstance(command, Command), "повтора нет: ответ модели валиден как есть"
    briefs = [(a.tool, a.then) for a in command.actions]
    assert briefs == [("navigate_to_waypoint", BRIEF), ("navigate_to_waypoint", REPORT)]
    assert command.speech == reply["speech"]
    (line,) = lines
    assert "verdict=command" in line and " stop_brief=2" in line and "stop_speech" not in line
    assert "speech_dropped=0" in line, "речь рядом с поручением - план маршрута, она звучит"


def test_model_is_shown_the_field_in_the_schema_of_the_command():
    _command, _lines, seen = _ask({"actions": trip("кафедра", BRIEF)})
    (schema,) = [tool for tool in seen[0] if tool["function"]["name"] == kn.COMMAND_TOOL]
    item = schema["function"]["parameters"]["properties"]["actions"]["items"]["properties"]
    assert item[kn.STOP_BRIEF_FIELD]["maxLength"] == kn.STOP_BRIEF_MAX_CHARS


def test_log_line_counts_ready_words_and_briefs_apart():
    command, lines, _seen = _ask({"actions": trip("кафедра", BRIEF, words="Добрый день!") + trip("мастерская")})
    assert isinstance(command, Command) and command.actions[0].say == "Добрый день!"
    assert " stop_speech=1 stop_brief=1" in lines[0]


def test_plain_route_has_no_brief_mark_in_the_log():
    _command, lines, _seen = _ask({"actions": trip("кафедра") + trip("мастерская")})
    assert "stop_brief" not in lines[0] and "stop_speech" not in lines[0]
