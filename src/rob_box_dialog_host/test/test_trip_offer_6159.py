"""Поездка вне среза - предложение, а не повтор с нарушением (rob_box_project#6159).

Стенд HIL 17.12.2026 18:25Z: на «Роббокс, из санузла сигаретами тянет — разберись и доложи начальнику» модель позвала
``navigate_to_waypoint``, которого в срезе не было (глагола движения нет), мост повторил запрос с нарушением
``tool_not_available`` - и робот сказал «ехать не могу». Слово владельца (ТГ 18:51Z): «лучше в таком случае он
переспросит и ждёт подтверждения». Теперь такой ответ в ходе, где форма это разрешает (``Form.trip_offer``), уходит
ходу командой с пометкой ``Command.unasked`` - ход спросит «Поехать: санузел?».

Фейковый провайдер стоит за НАСТОЯЩИМ мостом (схема запроса, разбор, проверка, повтор).
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command, Form, Invalid, Violation, turn_form
from rob_box_dialog.owners import OWNERS
from rob_box_dialog_host import command_bridge
from rob_box_dialog_host.command_bridge import CommandModeLLM, unasked_trips
from rob_box_llm.provider import LLMMessage, LLMResponse, ProviderCapabilities, ToolCall
from rob_box_llm.providers.fake import FakeLLMProvider

HEARD = "Роббокс, из санузла сигаретами тянет — разберись и доложи начальнику"
#: Срез хода без глагола движения: тулов поездки в нём нет.
SLICE = ("memory_save", "memory_search", "get_current_time", "get_perception_context", "play_animation")
TRIP = "navigate_to_waypoint"
BRIEF = "Глянь, курит ли там кто."
GO = {"tool": TRIP, "args": {"waypoint": "санузел"}, kn.STOP_BRIEF_FIELD: BRIEF}
STEP = {"tool": kn.MOVE_DIRECTION_TOOL, "args": {"direction": "вперёд", "distance": 1.0}}
OFFERING = Form(passed=False, trip_offer=True)


class _Model:
    """«Модель» хода: на каждый запрос - одна и та же команда (речь плана и действия)."""

    def __init__(self, *actions, speech="Загляну в санузел."):
        self.seen: list = []
        self.args = {"speech": speech, "actions": list(actions)}

    async def __call__(self, msgs, tools, settings) -> LLMResponse:
        self.seen.append([tool["function"]["name"] for tool in tools])
        call = ToolCall(f"c{len(self.seen)}", kn.COMMAND_TOOL, dict(self.args))
        return LLMResponse(content="", tool_calls=(call,), finish_reason="tool_calls")


def _ask(model, form=OFFERING, offered=SLICE):
    """Один запрос хода через мост в форме ``form``: команда хода и строки лога моста."""
    log: list = []
    inner = FakeLLMProvider(on_complete=model, name="deepseek",
                            capabilities=ProviderCapabilities(tools=True, tool_choice=True))
    bridge = CommandModeLLM(inner, log=log.append, owners=OWNERS)
    messages = [LLMMessage(role="system", content="Ты робот."), LLMMessage(role="user", content=HEARD)]

    async def main():
        with turn_form(form):
            return await bridge.complete(messages, tools=command_bridge._schemas(offered))

    return asyncio.run(main()).command, log


def test_trip_outside_the_slice_goes_to_the_turn_as_an_offer_without_a_retry():
    model = _Model(GO)
    command, log = _ask(model)
    assert isinstance(command, Command) and command.unasked == (TRIP,)
    assert [(a.tool, a.args["waypoint"], a.then) for a in command.actions] == [(TRIP, "санузел", BRIEF)]
    assert command.speech == "Загляну в санузел."
    assert len(model.seen) == 1, "повтора с нарушением нет"
    assert any(f"unasked=['{TRIP}']" in line for line in log), "строка 🧾 называет предложенную поездку"


def test_outside_a_turn_that_may_offer_the_trip_is_retried_as_before():
    """Форма без разрешения (подхват, остановка маршрута, вне хода): мост повторяет запрос с нарушением, как раньше."""
    model = _Model(GO)
    command, _ = _ask(model, form=Form(passed=False))
    assert len(model.seen) == 1 + kn.COMMAND_RETRIES_MAX
    assert not (isinstance(command, Command) and command.unasked)


def test_a_step_on_the_spot_is_never_offered():
    """Шаг на метр (``move_direction``) - только по глаголу человека: не предложение, а повтор."""
    model = _Model(STEP)
    command, _ = _ask(model)
    assert len(model.seen) == 1 + kn.COMMAND_RETRIES_MAX
    assert not (isinstance(command, Command) and command.unasked)


def test_trip_in_the_slice_is_an_ordinary_command():
    command, _ = _ask(_Model(GO), offered=SLICE + (TRIP,))
    assert isinstance(command, Command) and command.unasked == () and command.actions[0].tool == TRIP


def _not_available(*tools, other=()):
    violations = tuple(Violation("tool_not_available", tool) for tool in tools) + tuple(Violation(r) for r in other)
    return Invalid(violations[0].reason, violations[0].detail, violations)


@pytest.mark.parametrize("invalid, form, expected", [
    (_not_available(TRIP), OFFERING, (TRIP,)),
    (_not_available(TRIP, TRIP, kn.APPROACH_TOOL), OFFERING, (TRIP, kn.APPROACH_TOOL)),
    (_not_available(TRIP), Form(), ()),
    (_not_available(kn.MOVE_DIRECTION_TOOL), OFFERING, ()),
    (_not_available(TRIP, "request_music"), OFFERING, ()),
    (_not_available(TRIP, other=(kn.VIOLATION_SPEECH_TOO_LONG,)), OFFERING, ()),
], ids=["trip", "two_trips", "form_closed", "step", "with_music", "with_other_violation"])
def test_which_answers_become_an_offer(invalid, form, expected):
    with turn_form(form):
        assert unasked_trips(invalid, kn.AGENTS[0], OWNERS) == expected


def test_a_product_without_navigation_offers_nothing():
    with turn_form(OFFERING):
        assert unasked_trips(_not_available(TRIP), kn.AGENTS[0], ("speech", "hearing")) == ()


def test_form_closes_the_offer_by_default():
    assert Form().trip_offer is False
