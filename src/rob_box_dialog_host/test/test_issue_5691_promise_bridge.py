"""Мост команд: обещание «Поеду …» без тула поездки не проходит повтор (rob_box_project#5691).

Сеанс владельца на стенде этажа 14.12.2026, ядро 0.7.62, DeepSeek в режиме ``tool_choice``, срез хода без тулов
движения (форма «поедет» стояла после «теперь» и командой не читалась):

    15:37:29Z ответ:  {"speech": "Еду в аудиторию двести семь.", "actions": [speak_text те же слова]}
              вердикт ``invalid:done_claim`` («speech утверждает motion без тула»), повтор;
    15:37:31Z ответ:  {"speech": "Поеду в аудиторию двести семь и поздравлю всех с Китайским Новым годом."}
              вердикт ``speech`` - слова прозвучали, робот остался стоять.

Фейковый провайдер стоит за НАСТОЯЩИМ мостом (схема запроса, разбор, проверка, повтор).
"""

import asyncio

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command, Invalid
from rob_box_dialog.owners import OWNERS
from rob_box_dialog_host import command_bridge
from rob_box_dialog_host.command_bridge import CommandModeLLM
from rob_box_llm.provider import LLMMessage, LLMResponse, ProviderCapabilities, ToolCall
from rob_box_llm.providers.fake import FakeLLMProvider

#: Срез хода со стенда (``tools(10)`` в логе, без самого ``command``) и тул речи, который срез несёт всегда.
SLICE = ("speak_text", "memory_save", "memory_search", "get_current_time", "search_web", "play_animation",
         "get_robot_status", "get_battery_level", "get_perception_context", "listen_for_response")
HEARD = ("теперь поедет в аудиторию двести семь и поздравь всех с китайскими героями новым годом на китайском "
         "языке")
#: Ответы модели дословно.
REPLY_15_37_29 = {"speech": "Еду в аудиторию двести семь.",
                  "actions": [{"tool": "speak_text", "args": {"text": "Еду в аудиторию двести семь."}}]}
RETRY_15_37_31 = {"speech": "Поеду в аудиторию двести семь и поздравлю всех с Китайским Новым годом."}


def _ask(replies, tools=SLICE):
    """Запрос хода через мост: модель отвечает заготовками по порядку. Итог хода, строки лога, число запросов."""
    log, left = [], list(replies)

    async def model(msgs, schemas, settings) -> LLMResponse:
        reply = left.pop(0)
        return LLMResponse(content="", tool_calls=(ToolCall("c1", kn.COMMAND_TOOL, reply),), finish_reason="tool_calls")

    inner = FakeLLMProvider(on_complete=model, name="deepseek",
                            capabilities=ProviderCapabilities(tools=True, tool_choice=True))
    bridge = CommandModeLLM(inner, log=log.append, owners=OWNERS)
    messages = [LLMMessage(role="system", content="Ты робот."), LLMMessage(role="user", content=HEARD)]
    response = asyncio.run(bridge.complete(messages, tools=command_bridge._schemas(tools)))
    return response.command, log, len(replies) - len(left)


def test_live_promise_after_the_retry_is_not_a_valid_speech():
    command, log, asked = _ask([REPLY_15_37_29, RETRY_15_37_31])
    assert asked == 2
    assert isinstance(command, Invalid) and command.reason == kn.VIOLATION_DONE_CLAIM, command
    verdicts = [row for row in log if command_bridge.COMMAND_LOG_MARK in row and "verdict=" in row]
    assert "verdict=invalid:done_claim" in verdicts[-1] and "verdict=speech" not in verdicts[-1]


def test_an_honest_refusal_after_the_retry_is_voiced():
    """Модель на повторе сказала, что поехать не может: это речь без обещания - она проходит."""
    honest = {"speech": "Поехать сейчас не могу: скажи «поезжай в аудиторию двести семь»."}
    command, _log, asked = _ask([REPLY_15_37_29, honest])
    assert asked == 2 and isinstance(command, Command) and command.speech == honest["speech"]


def test_the_promise_with_the_trip_needs_no_retry():
    """Срез с тулами движения (форма после «теперь» теперь команда): та же речь рядом с поездкой - план маршрута."""
    trip = {"tool": "navigate_to_waypoint", "args": {"waypoint": "аудитория 207"}}
    greet = {"tool": "speak_text", "args": {"text": "Xin nian kuai le!"}}
    reply = {"speech": RETRY_15_37_31["speech"], "actions": [trip, greet]}
    command, _log, asked = _ask([reply], tools=(*SLICE, "navigate_to_waypoint", "move_direction"))
    assert asked == 1 and isinstance(command, Command)
    assert command.speech == reply["speech"] and command.actions[0].say == "Xin nian kuai le!"
