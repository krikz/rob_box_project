"""JSON_CMD dock / dock_cancel (#6302, плитка «СТАНЦИЯ»): гейт руля, ack/nack, отмена без гейта."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from rob_box_quest.protocol.frame import FrameType
from rob_box_quest.server.session import ClientSession
from rob_box_quest.server.ws_server import JSON_CMD_HANDLERS, NoOpBridge, WSSServer


class _Goals:
    """Цели консоли (``drive_goals.DriveGoals``) — та часть, что зовут команды стыковки."""

    def __init__(self, reason=None, had_goal=True):
        self.docks: list[tuple[str, int, str]] = []
        self.cancels: list[str] = []
        self._reason = reason
        self._had_goal = had_goal

    def dock_request(self, client_id, seq, action):
        self.docks.append((client_id, seq, action))
        return self._reason

    def dock_cancel(self, client_id):
        self.cancels.append(client_id)
        return self._had_goal


class _DockBridge(NoOpBridge):
    """Мост узла: цели консоли — у него как ``bridge.goals`` (как ``bridge.faces``)."""

    def __init__(self, reason=None, had_goal=True):
        self.goals = _Goals(reason, had_goal)


def _server(bridge, *, require_floor=False):
    server = WSSServer(bridge=bridge, pin="123456", require_teleop_floor=require_floor)
    server._send = AsyncMock()
    session = ClientSession(session_id="sess-dock")
    session.mark_authenticated("test", [])
    return server, SimpleNamespace(), session


def _dock(**over):
    body = {"cmd": "dock", "ts_ms": 1, "seq": 7, "action": "dock"}
    body.update(over)
    return body


def _sent_event(server):
    args = server._send.await_args.args
    assert args[1] == FrameType.JSON_EVENT
    return args[3]


def test_dock_commands_registered():
    assert JSON_CMD_HANDLERS["dock"].__name__ == "json_cmd_dock"
    assert JSON_CMD_HANDLERS["dock_cancel"].__name__ == "json_cmd_dock_cancel"


@pytest.mark.asyncio
@pytest.mark.parametrize("action", ["dock", "undock"])
async def test_dock_ack_and_forward(action):
    bridge = _DockBridge()
    server, ws, session = _server(bridge)
    await server._on_json_cmd(ws, session, _dock(action=action))
    assert bridge.goals.docks == [(session.server_client_id, 7, action)]
    event = _sent_event(server)
    assert (event["type"], event["seq"], event["action"]) == ("dock_ack", 7, action)
    assert isinstance(event["ts_ms"], int)


@pytest.mark.asyncio
async def test_dock_unknown_action_is_bad_payload_with_seq():
    bridge = _DockBridge()
    server, ws, session = _server(bridge)
    await server._on_json_cmd(ws, session, _dock(action="park"))
    assert bridge.goals.docks == []
    event = _sent_event(server)
    assert event == {"type": "dock_nack", "reason": "bad_payload", "seq": 7, "ts_ms": event["ts_ms"]}


@pytest.mark.asyncio
async def test_dock_without_seq_is_bad_payload_without_seq():
    server, ws, session = _server(_DockBridge())
    await server._on_json_cmd(ws, session, _dock(seq="x"))
    event = _sent_event(server)
    assert event["reason"] == "bad_payload"
    assert "seq" not in event


@pytest.mark.asyncio
async def test_dock_floor_gate_same_as_nav_goal():
    bridge = _DockBridge()
    server, ws, session = _server(bridge, require_floor=True)
    server._avatar_arbiter.try_acquire_floor("other-session")
    await server._on_json_cmd(ws, session, _dock())
    assert bridge.goals.docks == []
    assert _sent_event(server)["reason"] == "floor_held"


@pytest.mark.asyncio
async def test_dock_passes_gate_when_floor_held_by_session():
    bridge = _DockBridge()
    server, ws, session = _server(bridge, require_floor=True)
    server._avatar_arbiter.try_acquire_floor(session.session_id)
    await server._on_json_cmd(ws, session, _dock())
    assert len(bridge.goals.docks) == 1
    assert _sent_event(server)["type"] == "dock_ack"


@pytest.mark.asyncio
@pytest.mark.parametrize("reason", ["emergency_active", "dock_unavailable", "dock_busy"])
async def test_dock_bridge_reason_becomes_nack(reason):
    server, ws, session = _server(_DockBridge(reason=reason))
    await server._on_json_cmd(ws, session, _dock())
    event = _sent_event(server)
    assert (event["type"], event["reason"], event["seq"]) == ("dock_nack", reason, 7)


@pytest.mark.asyncio
async def test_dock_noop_bridge_is_honest_nack():
    server, ws, session = _server(NoOpBridge())
    await server._on_json_cmd(ws, session, _dock())
    assert _sent_event(server)["reason"] == "dock_unavailable"


@pytest.mark.asyncio
async def test_dock_bridge_exception_is_nack():
    class _BoomGoals(_Goals):
        def dock_request(self, client_id, seq, action):
            raise RuntimeError("x")

    bridge = _DockBridge()
    bridge.goals = _BoomGoals()
    server, ws, session = _server(bridge)
    await server._on_json_cmd(ws, session, _dock())
    assert _sent_event(server)["reason"] == "dock_unavailable"


@pytest.mark.asyncio
async def test_dock_on_bridge_without_dock_support_is_nack():
    class _Old:
        def feed_client_alive(self):
            pass

    server, ws, session = _server(_Old())
    await server._on_json_cmd(ws, session, _dock())
    assert _sent_event(server)["reason"] == "dock_unavailable"


@pytest.mark.asyncio
async def test_dock_cancel_bypasses_floor_gate():
    bridge = _DockBridge(had_goal=True)
    server, ws, session = _server(bridge, require_floor=True)
    server._avatar_arbiter.try_acquire_floor("other-session")
    await server._on_json_cmd(ws, session, {"cmd": "dock_cancel", "ts_ms": 1})
    assert bridge.goals.cancels == [session.server_client_id]
    event = _sent_event(server)
    assert event["type"] == "dock_cancel_ack" and event["had_goal"] is True


@pytest.mark.asyncio
async def test_dock_cancel_without_docking():
    server, ws, session = _server(_DockBridge(had_goal=False))
    await server._on_json_cmd(ws, session, {"cmd": "dock_cancel", "ts_ms": 1})
    assert _sent_event(server)["had_goal"] is False


@pytest.mark.asyncio
async def test_dock_cancel_bridge_exception_is_no_goal():
    class _BoomGoals(_Goals):
        def dock_cancel(self, client_id):
            raise RuntimeError("x")

    bridge = _DockBridge()
    bridge.goals = _BoomGoals()
    server, ws, session = _server(bridge)
    await server._on_json_cmd(ws, session, {"cmd": "dock_cancel", "ts_ms": 1})
    assert _sent_event(server)["had_goal"] is False


@pytest.mark.asyncio
async def test_dock_cancel_without_bridge_support():
    class _Old:
        def feed_client_alive(self):
            pass

    server, ws, session = _server(_Old())
    await server._on_json_cmd(ws, session, {"cmd": "dock_cancel", "ts_ms": 1})
    assert _sent_event(server)["had_goal"] is False
