"""Реестр точек активной карты для хода и мост команд (rob_box_project#6159; договорённость с vector 18.12.2026 01:13Z).

Хост читает тему ``/navigation/waypoints`` (контракт #5694) в :class:`WaypointRegistry`, ход берёт имена портом
``V2Ports.waypoints`` и несёт их в форме команды; поездка к точке не из них - нарушение, и мост повторяет запрос с
точками в перечне, а не отдаёт ходу предложение «Поехать: …?» к несуществующей точке (стенд HIL 18.12.2026 00:22Z:
«кабинет начальника»).

Фейковый провайдер стоит за НАСТОЯЩИМ мостом (схема запроса, разбор, проверка, повтор).
"""

import asyncio
import json

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command, Form, turn_form
from rob_box_dialog.owners import OWNERS
from rob_box_dialog_host import command_bridge
from rob_box_dialog_host.command_bridge import CommandModeLLM
from rob_box_dialog_host.dialog_v2_ports import V2Ports
from rob_box_dialog_host.waypoint_registry import STALE_S, TOPIC, WaypointRegistry, parse
from rob_box_llm.provider import LLMMessage, LLMResponse, ProviderCapabilities, ToolCall
from rob_box_llm.providers.fake import FakeLLMProvider

FLOOR = ("аудитория 101", "санузел", "холл")
MESSAGE = json.dumps({"version": 1, "map": "этаж полный", "frame_id": "map", "stamp": 1.0,
                      "waypoints": [{"name": name, "x": 0.0, "y": 0.0, "yaw": 0.0} for name in FLOOR]},
                     ensure_ascii=False)


class Clock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


# -- разбор темы и свежесть -------------------------------------------------------------------------------------------


def test_the_message_of_the_topic_gives_the_names():
    assert TOPIC == "/navigation/waypoints"
    assert parse(MESSAGE) == FLOOR


@pytest.mark.parametrize("text", [
    json.dumps({"version": 1, "map": "", "waypoints": []}),
    json.dumps({"version": 1, "map": "этаж", "waypoints": []}),
    json.dumps({"version": 1, "map": "этаж", "waypoints": [{"name": " "}, "холл"]}),
    "не JSON", None, json.dumps(["холл"]),
], ids=["no_map", "empty", "no_names", "not_json", "none", "not_object"])
def test_what_the_registry_does_not_know(text):
    assert parse(text) is None


def test_the_registry_forgets_a_silent_topic():
    clock = Clock()
    registry = WaypointRegistry(clock)
    assert registry.names() is None, "сообщений не было"
    registry.feed(MESSAGE)
    clock.now += STALE_S - 1
    assert registry.names() == FLOOR
    clock.now += 2
    assert registry.names() is None, "тема молчит дольше STALE_S"
    registry.feed(MESSAGE)
    registry.feed(json.dumps({"version": 1, "map": "", "waypoints": []}))
    assert registry.names() is None, "карту сняли - не прежний список"


def test_the_port_gives_the_names_of_the_host():
    registry = WaypointRegistry(Clock())
    registry.feed(MESSAGE)
    assert V2Ports(None, None, None, None, waypoints=registry.names).waypoints() == FLOOR
    assert V2Ports(None, None, None, None).waypoints() is None, "хост без темы - не знает"


# -- мост: выдуманная точка - повтор с перечнем, не предложение -------------------------------------------------------


class _Model:
    """«Модель» хода: на каждый запрос - поездка к «кабинету начальника»; запоминает последнее сообщение запроса."""

    def __init__(self):
        self.calls = 0
        self.last = ""

    async def __call__(self, msgs, tools, settings) -> LLMResponse:
        self.calls += 1
        self.last = str(getattr(msgs[-1], "content", ""))
        args = {"actions": [{"tool": "navigate_to_waypoint", "args": {"waypoint": "кабинет начальника"}}]}
        return LLMResponse(content="", tool_calls=(ToolCall(f"c{self.calls}", kn.COMMAND_TOOL, args),),
                           finish_reason="tool_calls")


def test_an_invented_point_is_retried_with_the_points_of_the_map_even_where_trips_are_offered():
    model = _Model()
    inner = FakeLLMProvider(on_complete=model, name="deepseek",
                            capabilities=ProviderCapabilities(tools=True, tool_choice=True))
    bridge = CommandModeLLM(inner, log=[].append, owners=OWNERS)
    messages = [LLMMessage(role="system", content="Ты робот."),
                LLMMessage(role="user", content="Роббокс, разберись и доложи начальнику")]

    async def main():
        with turn_form(Form(passed=False, trip_offer=True, waypoints=FLOOR)):
            return await bridge.complete(messages, tools=command_bridge._schemas(("memory_save",)))

    command = asyncio.run(main()).command
    assert model.calls == 1 + kn.COMMAND_RETRIES_MAX, "не предложение «Поехать?», а повтор с нарушением"
    assert not (isinstance(command, Command) and command.unasked)
    assert "на карте нет" in model.last and "Допустимо: аудитория 101, санузел, холл" in model.last
