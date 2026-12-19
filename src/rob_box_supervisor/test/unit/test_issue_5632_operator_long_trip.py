"""ТАРС и долгая поездка (#5632): «поезжай в аудиторию 212» — «Еду к точке …» сразу, «Приехал …» тем же запросом.

До правки у оператора поездка дольше 10 с кончалась «Не могу поехать», пока робот ехал: транспорт тулов супервизора
ждал любой тул 10 с (``ROSMCPToolProvider`` без ``tool_timeouts``), а ход — до 120 с при потолке ожидания ROS-потока
в 70 с. Теперь ход закрывается обещанием по окну старта (ядро диалога 0.7.60), итог тула приходит поздним исходом и
уходит оператору вторым ``command_result`` того же запроса; транспорт ждёт итог столько же, сколько исполнитель.
"""

from __future__ import annotations

import ast
import asyncio
import pathlib
import time

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command, ToolCall
from rob_box_dialog.execute import Executor, OwnerEvent, transport_timeouts
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine
from rob_box_supervisor import operator_turns as ot

SUPERVISOR_NODE = pathlib.Path(__file__).resolve().parents[2] / "rob_box_supervisor" / "supervisor_node.py"
POINT = "аудитория 212"
ARRIVED = {"outcome": "succeeded", "arrival": kn.NAV_ARRIVED, "elapsed_s": 366.0, "target": POINT}
#: Окно старта поездки в тесте, с.
WINDOW_S = 0.05


class TripBase:
    """Порты v2 в тесте: модель зовёт поездку, тул отвечает ``done``, когда тест его отпустит (:meth:`release`)."""

    def __init__(self):
        self.on_late = None
        self.executor = Executor(self._send, on_late=lambda result: self.on_late and self.on_late(result))
        self._gate = None
        self._loop = None

    async def ask(self, messages, tools, timeout_s):
        self.tools = [tool.name for tool in tools]
        return Answer(Command(actions=(ToolCall("navigate_to_waypoint", {"waypoint": POINT}),)), "fake", 1, 10)

    async def execute(self, actions, snapshot, turn_id):
        return await self.executor.run(actions, snapshot, turn_id)

    async def _send(self, request):
        self._loop, self._gate = asyncio.get_running_loop(), asyncio.Event()
        await self._gate.wait()
        self.executor.on_event(OwnerEvent(request.turn_id, "done", None, {**dict(request.args), **ARRIVED}))

    def release(self):
        self._loop.call_soon_threadsafe(self._gate.set)

    def cancel_speech(self, epoch, reason, boundary="as_requested"):
        pass

    def intent(self, turn_id, epoch, kind):
        pass


@pytest.fixture
def host(monkeypatch):
    monkeypatch.setattr(kn, "TRIP_START_WINDOW_S", WINDOW_S)
    base = TripBase()
    ports = ot.OperatorPorts(base, log=lambda _line: None)
    base.on_late = ports.late
    engine = TurnEngine(Session(ot.OPERATOR, clock=time.time), ports, system_prompt="ТАРС")
    made = ot.OperatorHost(engine, ports, base.executor, log=lambda _line: None)
    made.base, made.late = base, []
    ports.on_late = lambda rid, result, text: made.late.append((rid, result.status, text))
    yield made
    made.shutdown()


def _wait_for(done, timeout_s=3.0):
    until = time.monotonic() + timeout_s
    while not done() and time.monotonic() < until:
        time.sleep(0.01)


def test_operator_gets_the_promise_at_once_and_the_arrival_by_the_same_request(host):
    started = time.monotonic()
    out = host.run_payload({"text": "поезжай в аудиторию 212", "source": "quest", "request_id": "q:5632"})
    assert time.monotonic() - started < 3.0, "ход не ждёт поездку: ROS-поток супервизора свободен"
    assert "navigate_to_waypoint" in host.base.tools
    assert out["ok"] is True and out["summary"] == f"Еду к точке {POINT}."
    assert out["tool_calls"] == [{"name": "navigate_to_waypoint", "status": "pending", "reason": ""}]
    assert host.late == []
    host.tick()  # таймер сроков обещаний реплик: поездку он не закрывает
    assert host.base.executor.promised() == ()
    host.base.release()
    _wait_for(lambda: host.late)
    assert host.late == [("q:5632", "done", f"Приехал на точку {POINT}.")]


def _calls(name: str) -> list:
    tree = ast.parse(SUPERVISOR_NODE.read_text(encoding="utf-8"))
    build = next(node for node in ast.walk(tree)
                 if isinstance(node, ast.FunctionDef) and node.name == "_build_operator_tools")
    return [node for node in ast.walk(build) if isinstance(node, ast.Call) and getattr(node.func, "id", "") == name]


def test_operator_transport_waits_for_a_tool_as_long_as_the_turn_executor():
    """Транспорт тулов ТАРС собран со сроками исполнителя (``transport_timeouts``), а не с 10 с по умолчанию."""
    providers = _calls("ROSMCPToolProvider")
    assert providers, "ROSMCPToolProvider не создаётся в _build_operator_tools"
    for call in providers:
        waits = {keyword.arg: keyword.value for keyword in call.keywords}.get("tool_timeouts")
        assert isinstance(waits, ast.Call) and getattr(waits.func, "id", "") == "transport_timeouts"
    waits = transport_timeouts()
    for tool in kn.LATE_SPOKEN_TOOLS:
        assert waits[tool] > kn.TRIP_TOOL_CEILING_S, "транспорт несёт итог поездки дольше, чем тул её ждёт"
    assert waits["move_direction"] > 10.0
