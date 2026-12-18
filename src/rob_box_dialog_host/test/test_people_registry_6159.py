"""Имена знакомых лиц для хода и мост команд (rob_box_project#6159; тема - vector, rob_box_project#6188).

Хост читает тему ``/perception/people/names`` в :class:`PeopleRegistry`, ход берёт имена и клички портом
``V2Ports.people`` и несёт их в форме команды; поиск человека по имени не из них - нарушение, и мост повторяет запрос
с именами в перечне, а не отдаёт ходу «Поехать: …, потом начальник?» (стенд HIL 18.12.2026 01:40Z).

Фейковый провайдер стоит за НАСТОЯЩИМ мостом (схема запроса, разбор, проверка, повтор).
"""

import asyncio
import json

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command, Form, turn_form
from rob_box_dialog.owners import OWNERS
from rob_box_dialog_host import command_bridge, latched_registry
from rob_box_dialog_host.command_bridge import CommandModeLLM
from rob_box_dialog_host.dialog_v2_ports import V2Ports
from rob_box_dialog_host.people_registry import TOPIC, PeopleRegistry, parse
from rob_box_llm.provider import LLMMessage, LLMResponse, ProviderCapabilities, ToolCall
from rob_box_llm.providers.fake import FakeLLMProvider

MESSAGE = json.dumps({"version": 1, "stamp": 1.0, "people": [
    {"name": "Максим", "aliases": []},
    {"name": "Пётр Сергеевич", "aliases": ["Седой усач"]},
    {"name": "Седой усач", "aliases": []},
]}, ensure_ascii=False)
NAMES = ("Максим", "Пётр Сергеевич", "Седой усач")


class Clock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


def test_the_message_of_the_topic_gives_names_and_aliases_once():
    assert TOPIC == "/perception/people/names"
    assert parse(MESSAGE) == NAMES


@pytest.mark.parametrize("text", [
    json.dumps({"version": 1, "people": []}),
    json.dumps({"version": 1, "people": [{"name": " ", "aliases": [""]}, "Маша"]}),
    "не JSON", None, json.dumps(["Маша"]),
], ids=["empty", "no_names", "not_json", "none", "not_object"])
def test_what_the_registry_does_not_know(text):
    assert parse(text) is None


def test_the_registry_forgets_a_silent_topic():
    clock = Clock()
    registry = PeopleRegistry(clock)
    registry.feed(MESSAGE)
    clock.now += latched_registry.STALE_S - 1
    assert registry.names() == NAMES
    clock.now += 2
    assert registry.names() is None


def test_the_port_gives_the_names_of_the_host():
    registry = PeopleRegistry(Clock())
    registry.feed(MESSAGE)
    assert V2Ports(None, None, None, None, people=registry.names).people() == NAMES
    assert V2Ports(None, None, None, None).people() is None, "хост без темы - не знает"


class _Model:
    """«Модель» хода: на каждый запрос - поиск «начальника»; запоминает последнее сообщение запроса."""

    def __init__(self):
        self.calls = 0
        self.last = ""

    async def __call__(self, msgs, tools, settings) -> LLMResponse:
        self.calls += 1
        self.last = str(getattr(msgs[-1], "content", ""))
        args = {"actions": [{"tool": kn.FIND_TOOL, "args": {"name": "начальник"}}]}
        return LLMResponse(content="", tool_calls=(ToolCall(f"c{self.calls}", kn.COMMAND_TOOL, args),),
                           finish_reason="tool_calls")


def test_a_role_is_retried_with_the_names_even_where_trips_are_offered():
    model = _Model()
    inner = FakeLLMProvider(on_complete=model, name="deepseek",
                            capabilities=ProviderCapabilities(tools=True, tool_choice=True))
    bridge = CommandModeLLM(inner, log=[].append, owners=OWNERS)
    messages = [LLMMessage(role="system", content="Ты робот."),
                LLMMessage(role="user", content="Роббокс, разберись и доложи начальнику")]

    async def main():
        with turn_form(Form(passed=False, trip_offer=True, people=NAMES)):
            return await bridge.complete(messages, tools=command_bridge._schemas(("memory_save",)))

    command = asyncio.run(main()).command
    assert model.calls == 1 + kn.COMMAND_RETRIES_MAX, "не предложение «Поехать?», а повтор с нарушением"
    assert not (isinstance(command, Command) and command.unasked)
    assert "у знакомых нет" in model.last and "Допустимо: Максим, Пётр Сергеевич, Седой усач" in model.last
