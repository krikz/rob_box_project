"""«СТОП» и «ОТМЕНА» мостика доходят до общего «стой» робота: поездка может быть не с пульта (robot_halt.py)."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock

import pytest

from rob_box_quest.server.session import ClientSession
from rob_box_quest.server.ws_server import NoOpBridge, WSSServer


class _Bridge(NoOpBridge):
    """Мост, у которого своих целей нет: робота везёт кто-то другой."""

    def __init__(self, robot_halt=None):
        self.calls = MagicMock()
        if robot_halt is not None:
            self.calls.robot_halt = robot_halt
            self.robot_halt = self.calls.robot_halt

    def publish_emergency(self):
        self.calls.publish_emergency()

    def emergency_stop(self):
        self.calls.emergency_stop()

    def nav_cancel(self, client_id):
        return False


def _server(bridge):
    server = WSSServer(bridge=bridge, pin="123456")
    server._send = AsyncMock()
    session = ClientSession(session_id="sess-halt")
    session.mark_authenticated("test", [])
    return server, SimpleNamespace(), session


async def _cancel_ack(bridge):
    server, ws, session = _server(bridge)
    await server._on_json_cmd(ws, session, {"cmd": "nav_cancel", "ts_ms": 1})
    return server._send.await_args.args[3]


@pytest.mark.asyncio
async def test_cancel_stops_a_trip_the_console_did_not_start():
    bridge = _Bridge(MagicMock(return_value=True))

    ack = await _cancel_ack(bridge)

    assert ack["had_goal"] is False and ack["stop_sent"] is True
    bridge.calls.robot_halt.assert_called_once_with("ОТМЕНА с мостика")


@pytest.mark.asyncio
@pytest.mark.parametrize("bridge", [_Bridge(), _Bridge(MagicMock(return_value=False))], ids=["нет дороги", "не ушло"])
async def test_cancel_does_not_claim_a_stop_that_was_not_sent(bridge):
    ack = await _cancel_ack(bridge)

    assert ack["had_goal"] is False and ack["stop_sent"] is False


@pytest.mark.asyncio
async def test_emergency_stop_brakes_first_and_then_stops_every_trip():
    bridge = _Bridge(MagicMock(return_value=True))
    server, ws, session = _server(bridge)

    await server._on_json_cmd(ws, session, {"cmd": "stop_emergency", "ts_ms": 1})

    order = [call[0] for call in bridge.calls.mock_calls]
    assert order == ["publish_emergency", "emergency_stop", "robot_halt"]
    bridge.calls.robot_halt.assert_called_once_with("СТОП с мостика")
