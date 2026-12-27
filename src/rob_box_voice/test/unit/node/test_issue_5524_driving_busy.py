"""Признак «робот в пути» доходит от исполнителя Личности до валидатора команды (#5524).

Ядро 0.7.61: пока тул поездки не ответил, «Еду к точке 212» на «куда ты едешь?» - правда (``Busy.driving``), а не слова
без действия. Признак знает исполнитель голосового агента (``V2Ports.trips_in_flight``); валидатору его несёт ``busy``
моста, который собирает ``dialog_node.build_llm``. Чату и пульту признак не даётся: поездок, начатых не ими, их
исполнители не видят, а поездки Личности - не их действие.
"""

from __future__ import annotations

import sys
import types
from types import SimpleNamespace

import pytest

from rob_box_core.msg_stub import install_dialog_msgs_stub

M = install_dialog_msgs_stub()
try:  # настоящий rosidl-пакет (CI) или заглушка сервиса DialogControl (Windows), как в test_dialog_node.py
    import rob_box_dialog_msgs.srv  # noqa: F401
except ImportError:
    _srv = types.ModuleType("rob_box_dialog_msgs.srv")
    _request = type("Request", (), {"ACTION_HOLD": 0, "ACTION_RESUME": 1, "ACTION_RESET": 2})
    _srv.DialogControl = type("DialogControl", (), {"Request": _request})
    sys.modules["rob_box_dialog_msgs.srv"] = _srv
    sys.modules["rob_box_dialog_msgs"].srv = _srv

from rob_box_dialog import knowledge as kn  # noqa: E402
from rob_box_dialog.command import Busy, Command, Invalid, validate  # noqa: E402
from rob_box_dialog.session import Session  # noqa: E402
from rob_box_dialog.turn import ChainRun  # noqa: E402
from rob_box_voice import dialog_node as dn  # noqa: E402
from rob_box_voice.core import plan_host  # noqa: E402

GOING = Command(speech="Еду к точке аудитория 212.")


class _Ports:
    def __init__(self, trips):
        self.trips = trips

    def trips_in_flight(self):
        return self.trips


def _node(ports=None):
    """Нода для ``perform_busy``: выступления нет, звучит Yandex; ``_ports`` - порты Личности (или их ещё нет)."""
    node = SimpleNamespace(_tool_executor=None, _actual_tts_provider="yandex", _session=None)
    if ports is not None:
        node._ports = ports
    return node


@pytest.mark.parametrize("node,expected", [
    (_node(), False),
    (_node(SimpleNamespace()), False),
    (_node(_Ports(())), False),
    (_node(_Ports(("поездка",))), True),
], ids=["ports_not_built_yet", "ports_without_the_port", "at_rest", "trip_in_flight"])
def test_on_the_way_reads_the_trips_of_the_voice_agent(node, expected):
    assert plan_host.on_the_way(node) is expected


@pytest.mark.parametrize("ahead, expected", [(("аудитория 101",), True), ((), False)])
def test_stop_of_a_route_is_still_on_the_way_while_there_are_places_ahead(ahead, expected):
    """Робот стоит на остановке маршрута (ADR-0165 §9.2): «дальше поеду в аудиторию 101» - правда, пока есть куда."""
    node, session = _node(_Ports(())), Session("personality")
    turn = SimpleNamespace(epoch=session.snapshot.epoch)
    node._engine = SimpleNamespace(session=session, chains={object(): ChainRun(turn, moves=True, ahead=ahead)})
    assert plan_host.on_the_way(node) is expected


def test_perform_busy_carries_the_flag_and_is_at_rest_by_default():
    node = _node()
    assert plan_host.perform_busy(node).driving is False
    assert plan_host.perform_busy(node, driving=True).driving is True
    assert plan_host.perform_busy(node, driving=True).voices == plan_host.perform_busy(node).voices


def _busy_of(monkeypatch, node, agent):
    """``busy`` моста агента, как его собирает ``build_llm`` (цепочку LLM и промпт подменяем: нужна только проводка)."""
    seen = {}

    def assemble(chain, counter, **kwargs):
        seen.update(kwargs)
        return "llm", "prompt"

    monkeypatch.setattr(dn, "assemble_llm", assemble)
    monkeypatch.setattr(dn, "agent_prompt", lambda node, agent: "prompt")
    monkeypatch.setattr(dn, "_settings", lambda node, prefix: None)
    node.get_parameter = lambda name: SimpleNamespace(value="deepseek")
    node.get_logger = lambda: SimpleNamespace(info=lambda line: None)
    node.product_profile = SimpleNamespace(owners=())
    dn.build_llm(node, counter=None, agent=agent)
    assert seen["agent"] == agent
    return seen["busy"]


def test_voice_agent_bridge_learns_the_robot_is_driving_at_the_moment_of_the_check(monkeypatch):
    ports = _Ports(())
    busy = _busy_of(monkeypatch, _node(ports), kn.AGENTS[0])
    assert isinstance(busy(), Busy) and busy().driving is False
    assert isinstance(validate(GOING, list(kn.TOOLS_ALWAYS), busy=busy()), Invalid), "стоя «еду» - слова без действия"
    ports.trips = ("поездка",)  # тул поездки ушёл и ещё не ответил: признак читается на каждой проверке заново
    assert busy().driving is True
    assert validate(GOING, list(kn.TOOLS_ALWAYS), busy=busy()) == GOING


def test_chat_bridge_is_not_told_about_the_trips_of_the_voice_agent(monkeypatch):
    busy = _busy_of(monkeypatch, _node(_Ports(("поездка",))), kn.TEXT_CHANNEL_AGENT)
    assert busy().driving is False
