"""Integration: SUBSCRIBE на поток без источника — subscribe_nack, stream_list — has_source (issue #5752)."""

import json
import time

import pytest
from aiohttp import WSMsgType
from aiohttp.test_utils import TestClient, TestServer

from rob_box_quest.protocol.frame import FrameType, decode_frame, encode_frame
from rob_box_quest.server.stream_sources import StreamSources
from rob_box_quest.server.ws_server import NoOpBridge, WSSServer, build_app

pytestmark = pytest.mark.asyncio


@pytest.fixture
def fixed_pin(monkeypatch):
    pin = "123456"
    monkeypatch.setattr("rob_box_quest.server.ws_server.ACTIVE_PIN", pin)
    return pin


@pytest.fixture
async def client(fixed_pin):
    server = WSSServer(bridge=NoOpBridge(), pin=fixed_pin)
    server.stream_sources = StreamSources(served=("camera_rear", "lidar_2d"), direct=("camera_oak_color",))
    async with TestClient(TestServer(build_app(server))) as http_client:
        yield http_client, server


async def _connect(http_client, pin):
    ws = await http_client.ws_connect("/quest")
    hello = {"client_version": "0.1.0", "capabilities": ["webxr"], "session_pin": pin}
    await ws.send_bytes(encode_frame(FrameType.HELLO, 0, json.dumps(hello).encode()))
    await _wait_for(ws, lambda ft, body: ft == FrameType.WELCOME)
    return ws


async def _wait_for(ws, pred, timeout=1.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = await ws.receive(timeout=timeout)
        if msg.type != WSMsgType.BINARY:
            continue
        ftype, _sid, payload = decode_frame(msg.data)
        body = None
        if ftype in (FrameType.JSON_EVENT, FrameType.WELCOME):
            body = json.loads(payload.decode("utf-8"))
        if pred(ftype, body):
            return body
    pytest.fail("expected frame not received")


def _reply_to(topic):
    return lambda ft, body: (
        ft == FrameType.JSON_EVENT
        and body.get("type") in ("subscribe_ack", "subscribe_nack")
        and body.get("topic") == topic
    )


async def test_subscribe_without_source_is_nacked_with_source_acked(client, fixed_pin):
    http_client, server = client
    ws = await _connect(http_client, fixed_pin)
    for topic in ("camera_front", "lidar_3d"):
        await ws.send_bytes(encode_frame(FrameType.SUBSCRIBE, 0, json.dumps({"topic": topic}).encode()))
        reply = await _wait_for(ws, _reply_to(topic))
        assert reply == {"type": "subscribe_nack", "topic": topic, "reason": "no_source"}
    await ws.send_bytes(encode_frame(FrameType.SUBSCRIBE, 0, json.dumps({"topic": "camera_rear"}).encode()))
    reply = await _wait_for(ws, _reply_to("camera_rear"))
    assert reply["type"] == "subscribe_ack"
    # Отказанный поток в подписках сеанса не числится.
    session = next(iter(server._sessions.values()))
    assert set(session.subscribed) == {"camera_rear"}
    await ws.close()


async def test_stream_list_says_which_streams_have_a_source(client, fixed_pin):
    http_client, _server = client
    ws = await _connect(http_client, fixed_pin)
    await ws.send_bytes(encode_frame(FrameType.JSON_CMD, 0, json.dumps({"cmd": "stream_list", "ts_ms": 1}).encode()))
    reply = await _wait_for(ws, lambda ft, body: ft == FrameType.JSON_EVENT and body.get("type") == "stream_list")
    flags = {item["topic"]: item["has_source"] for item in reply["items"]}
    assert flags["camera_rear"] is True
    assert flags["camera_oak_color"] is True
    assert flags["camera_front"] is False
    assert flags["person_detections"] is False
    await ws.close()
