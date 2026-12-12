"""Команды супервизора (руль, режим) не останавливают цикл сервера WebSocket (#5594).

Узел консоли ждёт ответ супервизора на команду до ``SUPERVISOR_EXECUTE_TIMEOUT_S``. Раньше обработчик звал мост
прямо в цикле сервера: на время ожидания вставали ответы на ping и кадры всех сеансов. Теперь мост зовётся
в рабочем потоке, а команда сеанса выполняется отдельной задачей — приём кадров сеанса её не ждёт.
"""

from __future__ import annotations

import asyncio
import json
import time

import msgpack
import pytest
from aiohttp import WSMsgType
from aiohttp.test_utils import TestClient, TestServer

from rob_box_quest.protocol.frame import FrameType, decode_frame, encode_frame
from rob_box_quest.server.ws_server import NoOpBridge, WSSServer, build_app

pytestmark = pytest.mark.asyncio

SUPERVISOR_DELAY_S = 0.4


class _SlowSupervisorBridge(NoOpBridge):
    """Мост, у которого ответ супервизора на заявку приходит через ``SUPERVISOR_DELAY_S``."""

    def __init__(self) -> None:
        super().__init__()
        self.calls: list = []

    def supervisor_acquire_floor(self, client_id, floor):
        self.calls.append(("acquire", "start"))
        time.sleep(SUPERVISOR_DELAY_S)  # так ждёт ответ сервиса ROS настоящий мост
        self.calls.append(("acquire", "end"))
        return {"granted": True, "applied": True, "reason": "granted"}

    def supervisor_release_floor(self, client_id, floor):
        self.calls.append(("release", "start"))
        return {"granted": True, "applied": True, "reason": "released"}

    def supervisor_state(self):
        return {"mode": "off"}


@pytest.fixture
def fixed_pin(monkeypatch):
    pin = "123456"
    monkeypatch.setattr("rob_box_quest.server.ws_server.ACTIVE_PIN", pin)
    return pin


def _json_cmd(command: dict) -> bytes:
    return encode_frame(FrameType.JSON_CMD, 0, json.dumps(command).encode("utf-8"))


async def _enter(client, pin):
    ws = await client.ws_connect("/quest", protocols=("robbox-quest-v2",))
    hello = {"client_version": "0.1.0", "capabilities": ["webxr"], "session_pin": pin}
    await ws.send_bytes(encode_frame(FrameType.HELLO, 0, json.dumps(hello).encode("utf-8")))
    while True:
        msg = await ws.receive(timeout=1.0)
        if msg.type == WSMsgType.BINARY and decode_frame(msg.data)[0] == FrameType.WELCOME:
            return ws


async def _seconds_until(ws, wanted, timeout: float = 2.0) -> float:
    """Сколько секунд прошло до кадра, для которого ``wanted(тип, разобранное событие)`` истинно."""
    started = time.monotonic()
    while time.monotonic() - started < timeout:
        try:
            msg = await ws.receive(timeout=0.05)
        except asyncio.TimeoutError:
            continue
        if msg.type != WSMsgType.BINARY:
            continue
        ftype, _stream_id, payload = decode_frame(msg.data)
        event = json.loads(payload.decode("utf-8")) if ftype == FrameType.JSON_EVENT else {}
        if wanted(ftype, event):
            return time.monotonic() - started
    raise AssertionError(f"нужный кадр не пришёл за {timeout} с")


async def test_ping_is_answered_while_a_floor_request_waits_for_the_supervisor(fixed_pin):
    bridge = _SlowSupervisorBridge()
    server = WSSServer(bridge=bridge, pin=fixed_pin)
    async with TestClient(TestServer(build_app(server))) as client:
        ws = await _enter(client, fixed_pin)

        await ws.send_bytes(_json_cmd({"cmd": "avatar_acquire_floor", "kind": "teleop", "ts_ms": 1}))
        await ws.send_bytes(_json_cmd({"cmd": "ping", "ts_ms": 2}))

        pong_after = await _seconds_until(ws, lambda ftype, event: event.get("type") == "pong")
        answer_after = pong_after + await _seconds_until(
            ws, lambda ftype, event: event.get("type") == "supervisor_state"
        )

        assert pong_after < SUPERVISOR_DELAY_S / 2, "ping ждал конца команды супервизора"
        assert answer_after >= SUPERVISOR_DELAY_S * 0.9
        await ws.close()


async def test_binary_floor_request_does_not_hold_the_ping_either(fixed_pin):
    """Тот же путь двоичным кадром ``ACQUIRE_FLOOR`` (0x31)."""
    bridge = _SlowSupervisorBridge()
    server = WSSServer(bridge=bridge, pin=fixed_pin)
    async with TestClient(TestServer(build_app(server))) as client:
        ws = await _enter(client, fixed_pin)

        request = msgpack.packb({"floor": "teleop"}, use_bin_type=True)
        await ws.send_bytes(encode_frame(FrameType.ACQUIRE_FLOOR, 0, request))
        await ws.send_bytes(_json_cmd({"cmd": "ping", "ts_ms": 2}))

        pong_after = await _seconds_until(ws, lambda ftype, event: event.get("type") == "pong")
        await _seconds_until(ws, lambda ftype, event: ftype == FrameType.STATE_UPDATE)

        assert pong_after < SUPERVISOR_DELAY_S / 2
        await ws.close()


async def test_commands_of_one_session_keep_their_order(fixed_pin):
    """Отпускание, посланное сразу за заявкой, не обгоняет её."""
    bridge = _SlowSupervisorBridge()
    server = WSSServer(bridge=bridge, pin=fixed_pin)
    async with TestClient(TestServer(build_app(server))) as client:
        ws = await _enter(client, fixed_pin)

        await ws.send_bytes(_json_cmd({"cmd": "avatar_acquire_floor", "kind": "teleop", "ts_ms": 1}))
        await ws.send_bytes(_json_cmd({"cmd": "avatar_release_floor", "kind": "teleop", "ts_ms": 2}))
        for _ in range(2):
            await _seconds_until(ws, lambda ftype, event: event.get("type") == "supervisor_state")

        assert bridge.calls == [("acquire", "start"), ("acquire", "end"), ("release", "start")]
        await ws.close()


async def test_refused_floor_request_is_reported_with_its_reason(fixed_pin):
    """Отказ моста доходит до клиента ошибкой ``FLOOR_HELD`` с причиной и после переноса в рабочий поток."""

    class _RefusingBridge(NoOpBridge):
        def supervisor_acquire_floor(self, client_id, floor):
            return {"granted": False, "applied": True, "reason": "held_by_other", "held_by": "telegram:7"}

    server = WSSServer(bridge=_RefusingBridge(), pin=fixed_pin)
    async with TestClient(TestServer(build_app(server))) as client:
        ws = await _enter(client, fixed_pin)
        await ws.send_bytes(_json_cmd({"cmd": "avatar_acquire_floor", "kind": "teleop", "ts_ms": 1}))

        while True:
            msg = await ws.receive(timeout=1.0)
            if msg.type != WSMsgType.BINARY:
                continue
            ftype, _stream_id, payload = decode_frame(msg.data)
            if ftype == FrameType.ERROR:
                error = json.loads(payload.decode("utf-8"))
                break

        assert error == {"code": "FLOOR_HELD", "message": "held_by_other; held_by=telegram:7"}
        await ws.close()


async def test_granted_request_is_acknowledged_when_the_bridge_keeps_state_as_msgpack(fixed_pin):
    """Настоящий мост хранит снимок супервизора кадром msgpack: ответ на удавшуюся команду обязан дойти.

    До #5594 байты клались в JSON как есть, ``json.dumps`` падал, и клиент не получал ни ответа, ни ошибки.
    """
    state = {"mode": "off", "teleop_floor": {"client_id": "quest:abc", "since_ms": 1}, "version": 1}

    class _MsgpackStateBridge(NoOpBridge):
        def supervisor_acquire_floor(self, client_id, floor):
            return {"granted": True, "applied": True, "reason": "granted"}

        def supervisor_state(self):
            return msgpack.packb(state, use_bin_type=True)

    server = WSSServer(bridge=_MsgpackStateBridge(), pin=fixed_pin)
    async with TestClient(TestServer(build_app(server))) as client:
        ws = await _enter(client, fixed_pin)
        await ws.send_bytes(_json_cmd({"cmd": "avatar_acquire_floor", "kind": "teleop", "ts_ms": 1}))

        received = {}

        def is_answer(ftype, event) -> bool:
            if event.get("type") == "supervisor_state":
                received.update(event)
                return True
            return False

        await _seconds_until(ws, is_answer, timeout=1.0)

        assert received["state"] == state
        await ws.close()


async def test_crashed_command_is_logged_and_reported_to_the_client(fixed_pin, caplog):
    """Команда идёт отдельной задачей: её исключение не должно пропасть вместе с задачей."""

    class _BrokenStateBridge(NoOpBridge):
        def supervisor_acquire_floor(self, client_id, floor):
            return {"granted": True, "applied": True, "reason": "granted"}

        def supervisor_state(self):
            return object()  # в JSON не кладётся

    server = WSSServer(bridge=_BrokenStateBridge(), pin=fixed_pin)
    async with TestClient(TestServer(build_app(server))) as client:
        ws = await _enter(client, fixed_pin)
        with caplog.at_level("ERROR", logger="rob_box_quest.server.ws_server"):
            await ws.send_bytes(_json_cmd({"cmd": "avatar_acquire_floor", "kind": "teleop", "ts_ms": 1}))
            while True:
                msg = await ws.receive(timeout=1.0)
                if msg.type != WSMsgType.BINARY:
                    continue
                ftype, _stream_id, payload = decode_frame(msg.data)
                if ftype == FrameType.ERROR:
                    error = json.loads(payload.decode("utf-8"))
                    break

        assert error["code"] == "INTERNAL"
        assert "supervisor command" in error["message"]
        assert any("команда супервизора упала" in record.getMessage() for record in caplog.records)
        await ws.close()
