"""Модель обещает музыку, а тулов музыки в срезе хода не было: мост открывает их и спрашивает ещё раз
(rob_box_project#5485).

Живой сеанс на роботе 11.12.2026: на «Робот, врубай токкату баха на органе на синтезаторе» срез хода был без музыки
(``tools(10)``: память, время, поиск, анимация, статус, батарея, восприятие, вопрос), модель ответила «Токкату Баха на
органе врубаю.» - и это прозвучало. Тул вне среза мост уже открывал (``tool_not_available``, #3960); обещание тула,
которого модель не видела, - тот же случай: подсказка «позови тул» бесполезна, пока тула нет в запросе.

Фейковый провайдер стоит за НАСТОЯЩИМ мостом (схема запроса, разбор, проверка, расширение, повтор). Регресс-тест
откатывает правку и показывает, что без неё музыка не заказывается.
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command, Invalid, Violation
from rob_box_dialog.owners import OWNERS
from rob_box_dialog_host import command_bridge
from rob_box_dialog_host.command_bridge import CommandModeLLM, unseen_promise_tools
from rob_box_llm.provider import LLMMessage, LLMResponse, ProviderCapabilities, ToolCall
from rob_box_llm.providers.fake import FakeLLMProvider

HEARD = "Робот, врубай токкату баха на органе на синтезаторе"
SAID = "Токкату Баха на органе врубаю."
#: Срез того хода (``tools(10)`` в логе, без самого ``command``): ни одного тула музыки
SLICE_OF_THE_SESSION = ("memory_save", "memory_search", "get_current_time", "search_web", "play_animation",
                        "get_robot_status", "get_battery_level", "get_perception_context", "listen_for_response")
ORDER = {"tool": "request_music", "args": {"intent": "melody", "text": HEARD, "engine": "synth"}}
WIDENED = "в запрос добавлены тулы"


class _Model:
    """«Модель» сеанса: видит ``request_music`` - заказывает, не видит - обещает словами (как DeepSeek 11.12)."""

    def __init__(self) -> None:
        self.seen: list = []

    async def __call__(self, msgs, tools, settings) -> LLMResponse:
        names = [tool["function"]["name"] for tool in tools]
        self.seen.append(names)
        args = {"actions": [ORDER]} if "request_music" in names else {"speech": SAID}
        return LLMResponse(content="", tool_calls=(ToolCall("c1", kn.COMMAND_TOOL, args),), finish_reason="tool_calls")


def _ask(model: _Model, offered=SLICE_OF_THE_SESSION):
    """Один запрос хода через мост: ответ и строки его лога."""
    log: list = []
    inner = FakeLLMProvider(on_complete=model, name="deepseek",
                            capabilities=ProviderCapabilities(tools=True, tool_choice=True))
    bridge = CommandModeLLM(inner, log=log.append, owners=OWNERS)
    messages = [LLMMessage(role="system", content="Ты робот."), LLMMessage(role="user", content=HEARD)]
    response = asyncio.run(bridge.complete(messages, tools=command_bridge._schemas(offered)))
    return response.command, log


def test_a_promise_of_music_the_model_could_not_keep_opens_the_music_tools_and_asks_again():
    model = _Model()
    command, log = _ask(model)
    assert isinstance(command, Command) and [a.tool for a in command.actions] == ["request_music"]
    first, second = model.seen
    assert "request_music" not in first and "request_music" in second
    (widened,) = [line for line in log if WIDENED in line]
    assert "request_music" in widened and "tool_not_available →" in widened  # строку читает сухой стенд


def test_without_the_fix_the_same_turn_orders_no_music(monkeypatch):
    """Откат правки: модель дважды получает срез без музыки и оба раза только обещает."""
    monkeypatch.setattr(command_bridge, "unseen_promise_tools", lambda invalid, available: [])
    model = _Model()
    command, log = _ask(model)
    assert not isinstance(command, Command) or "request_music" not in [a.tool for a in command.actions]
    assert all("request_music" not in names for names in model.seen)
    assert not [line for line in log if WIDENED in line]


def test_a_promise_with_the_music_tools_in_the_slice_is_an_ordinary_retry():
    """Тул обещания в срезе был: модель его видела и не позвала - это повтор с подсказкой, а не расширение."""

    class _Stubborn(_Model):
        async def __call__(self, msgs, tools, settings) -> LLMResponse:
            self.seen.append([tool["function"]["name"] for tool in tools])
            return LLMResponse(content="", tool_calls=(ToolCall("c1", kn.COMMAND_TOOL, {"speech": SAID}),),
                               finish_reason="tool_calls")

    model = _Stubborn()
    _command, log = _ask(model, offered=(*SLICE_OF_THE_SESSION, "request_music"))
    assert not [line for line in log if WIDENED in line]
    assert [line for line in log if "retry=1" in line and kn.VIOLATION_MUSIC_PROMISE in line]
    assert len({tuple(names) for names in model.seen}) == 1  # срез тот же на всех попытках


# ---------------------------------------------------------------------------------------------------------------
# само правило: какие тулы мост открывает по нарушению
# ---------------------------------------------------------------------------------------------------------------

PROMISE = Violation(kn.VIOLATION_MUSIC_PROMISE, "speech обещает start без тула", kn.MUSIC_PROMISES["start"].tools)


def test_the_first_tool_that_keeps_the_promise_is_asked_for_when_none_was_in_the_slice():
    invalid = Invalid(PROMISE.reason, PROMISE.detail, (PROMISE,))
    assert unseen_promise_tools(invalid, SLICE_OF_THE_SESSION) == ["request_music"]


@pytest.mark.parametrize("seen", ["request_music", "dj_set", "edit_music"])
def test_nothing_is_asked_for_when_any_tool_of_the_promise_was_in_the_slice(seen):
    invalid = Invalid(PROMISE.reason, PROMISE.detail, (PROMISE,))
    assert unseen_promise_tools(invalid, (*SLICE_OF_THE_SESSION, seen)) == []


def test_other_violations_ask_for_nothing():
    other = Violation("too_long", "speech длиннее, чем звучит", ("request_music",))
    assert unseen_promise_tools(Invalid(other.reason, other.detail, (other,)), SLICE_OF_THE_SESSION) == []
    assert unseen_promise_tools(Invalid(kn.VIOLATION_MUSIC_PROMISE, "speech обещает volume без тула"), ()) == []
