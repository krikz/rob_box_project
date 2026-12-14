"""Integration: SUBSCRIBE.max_width на живом aiohttp WS (issue #5788)."""

import asyncio
import json
import time

import pytest
from aiohttp import WSMsgType
from aiohttp.test_utils import TestClient, TestServer

from rob_box_quest.protocol.frame import FrameType, decode_frame, encode_frame
from rob_box_quest.server.stream_size import jpeg_size
from rob_box_quest.server.ws_server import NoOpBridge, WSSServer, build_app

cv2 = pytest.importorskip("cv2", reason="уменьшение кадра требует cv2")
np = pytest.importorskip("numpy")

pytestmark = pytest.mark.asyncio


@pytest.fixture
def fixed_pin(monkeypatch):
    pin = "123456"
    monkeypatch.setattr("rob_box_quest.server.ws_server.ACTIVE_PIN", pin)
    return pin


@pytest.fixture
async def client(fixed_pin):
    server = WSSServer(bridge=NoOpBridge(), pin=fixed_pin)
    async with TestClient(TestServer(build_app(server))) as http_client:
        yield http_client, server


def _camera_jpeg(width=1280, height=720, shade=90):
    image = np.full((height, width, 3), shade, dtype=np.uint8)
    image[:, : width // 2] = (0, 0, 200)
    ok, encoded = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
    assert ok
    return bytes(encoded)


async def _connect(http_client, pin):
    ws = await http_client.ws_connect("/quest")
    hello = {"client_version": "0.1.0", "capabilities": ["webxr"], "session_pin": pin}
    await ws.send_bytes(encode_frame(FrameType.HELLO, 0, json.dumps(hello).encode()))
    await _wait_for(ws, lambda ft, body: ft == FrameType.WELCOME)
    return ws


async def _subscribe(ws, topic, **extra):
    payload = {"topic": topic, "quality": "med", **extra}
    await ws.send_bytes(encode_frame(FrameType.SUBSCRIBE, 0, json.dumps(payload).encode()))
    return await _wait_for(
        ws,
        lambda ft, body: ft == FrameType.JSON_EVENT
        and body.get("type") == "subscribe_ack"
        and body.get("topic") == topic,
    )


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


async def _collect_binary(ws, stream_id, duration):
    got = []
    deadline = time.monotonic() + duration
    while True:
        left = deadline - time.monotonic()
        if left <= 0:
            return got
        try:
            msg = await ws.receive(timeout=left)
        except asyncio.TimeoutError:
            return got
        if msg.type != WSMsgType.BINARY:
            continue
        ftype, sid, payload = decode_frame(msg.data)
        if ftype == FrameType.BINARY_FRAME and sid == stream_id:
            got.append(payload)


def _count_transcodes(server):
    """Счётчик настоящих перекодирований: сколько раз сервер звал уменьшение."""
    calls = []
    original = server._stream_sizer.resizer.resize

    def spy(payload, max_width):
        calls.append(max_width)
        return original(payload, max_width)

    server._stream_sizer.resizer.resize = spy
    return calls


async def test_ack_echoes_max_width_for_a_camera_stream(client, fixed_pin):
    http_client, _server = client
    ws = await _connect(http_client, fixed_pin)
    try:
        ack = await _subscribe(ws, "camera_rear", max_width=800)
        assert ack["max_width"] == 800
        # повторный SUBSCRIBE без max_width — размер снят, stream_id тот же
        ack2 = await _subscribe(ws, "camera_rear")
        assert "max_width" not in ack2
        assert ack2["stream_id"] == ack["stream_id"]
        # мусор и значения вне границ → как будто поля нет
        for garbage in ("wide", True, 50, 100_000, None):
            ack3 = await _subscribe(ws, "camera_rear", max_width=garbage)
            assert "max_width" not in ack3
    finally:
        await ws.close()


async def test_stream_without_pictures_has_no_width(client, fixed_pin):
    http_client, server = client
    ws = await _connect(http_client, fixed_pin)
    try:
        ack = await _subscribe(ws, "lidar_2d", max_width=800)
        assert "max_width" not in ack
        calls = _count_transcodes(server)
        server.broadcast_frame("lidar_2d", b"scan")
        got = await _collect_binary(ws, ack["stream_id"], duration=0.2)
        assert got == [b"scan"]
        assert calls == []
    finally:
        await ws.close()


async def test_wider_frame_is_shrunk_only_for_the_session_that_asked(client, fixed_pin):
    http_client, server = client
    asked = await _connect(http_client, fixed_pin)
    plain = await _connect(http_client, fixed_pin)
    try:
        ack_asked = await _subscribe(asked, "camera_rear", max_width=640)
        ack_plain = await _subscribe(plain, "camera_rear")
        frame = _camera_jpeg()

        server.broadcast_frame("camera_rear", frame)

        got_asked = await _collect_binary(asked, ack_asked["stream_id"], duration=0.3)
        got_plain = await _collect_binary(plain, ack_plain["stream_id"], duration=0.3)
        assert len(got_asked) == 1
        assert jpeg_size(got_asked[0]) == (640, 360)
        assert len(got_asked[0]) < len(frame)
        # Сеанс без max_width получает кадр робота байт в байт.
        assert got_plain == [frame]
    finally:
        await asked.close()
        await plain.close()


async def test_two_sessions_with_one_width_share_one_transcode(client, fixed_pin):
    http_client, server = client
    first = await _connect(http_client, fixed_pin)
    second = await _connect(http_client, fixed_pin)
    third = await _connect(http_client, fixed_pin)
    try:
        ack_first = await _subscribe(first, "camera_rear", max_width=800)
        ack_second = await _subscribe(second, "camera_rear", max_width=800)
        ack_third = await _subscribe(third, "camera_rear", max_width=320)
        calls = _count_transcodes(server)

        server.broadcast_frame("camera_rear", _camera_jpeg())
        server.broadcast_frame("camera_rear", _camera_jpeg(shade=140))

        got_first = await _collect_binary(first, ack_first["stream_id"], duration=0.3)
        got_second = await _collect_binary(second, ack_second["stream_id"], duration=0.3)
        got_third = await _collect_binary(third, ack_third["stream_id"], duration=0.3)
        # Два кадра × два разных размера = четыре перекодирования, а не шесть.
        assert sorted(calls) == [320, 320, 800, 800]
        assert got_first == got_second
        assert [jpeg_size(item) for item in got_first] == [(800, 450), (800, 450)]
        assert [jpeg_size(item) for item in got_third] == [(320, 180), (320, 180)]
    finally:
        await first.close()
        await second.close()
        await third.close()


async def test_frame_not_wider_than_asked_goes_out_byte_for_byte(client, fixed_pin):
    http_client, server = client
    ws = await _connect(http_client, fixed_pin)
    try:
        ack = await _subscribe(ws, "camera_rear", max_width=800)
        small = _camera_jpeg(width=640, height=360)

        server.broadcast_frame("camera_rear", small)

        got = await _collect_binary(ws, ack["stream_id"], duration=0.3)
        assert got == [small]
    finally:
        await ws.close()


async def test_resubscribe_without_max_width_returns_full_frames(client, fixed_pin):
    http_client, server = client
    ws = await _connect(http_client, fixed_pin)
    try:
        await _subscribe(ws, "camera_rear", max_width=640)
        ack = await _subscribe(ws, "camera_rear")
        frame = _camera_jpeg()

        server.broadcast_frame("camera_rear", frame)

        got = await _collect_binary(ws, ack["stream_id"], duration=0.3)
        assert got == [frame]
    finally:
        await ws.close()


async def test_resubscribe_changes_the_width(client, fixed_pin):
    http_client, server = client
    ws = await _connect(http_client, fixed_pin)
    try:
        await _subscribe(ws, "camera_rear", max_width=640)
        ack = await _subscribe(ws, "camera_rear", max_width=960)
        assert ack["max_width"] == 960

        server.broadcast_frame("camera_rear", _camera_jpeg())

        got = await _collect_binary(ws, ack["stream_id"], duration=0.3)
        assert [jpeg_size(item) for item in got] == [(960, 540)]
    finally:
        await ws.close()


async def test_unsubscribe_forgets_the_width(client, fixed_pin):
    http_client, server = client
    ws = await _connect(http_client, fixed_pin)
    try:
        await _subscribe(ws, "camera_rear", max_width=640)
        (session_id,) = server._sessions
        assert server._stream_sizer.limit(session_id, "camera_rear") == 640
        payload = json.dumps({"topic": "camera_rear"}).encode()
        await ws.send_bytes(encode_frame(FrameType.UNSUBSCRIBE, 0, payload))
        # UNSUBSCRIBE обрабатывается раньше, чем придёт ответ на следующий кадр: спрашиваем то, на что сервер отвечает.
        await _subscribe(ws, "lidar_2d")
        assert server._stream_sizer.limit(session_id, "camera_rear") is None
        ack = await _subscribe(ws, "camera_rear")
        frame = _camera_jpeg()

        server.broadcast_frame("camera_rear", frame)

        got = await _collect_binary(ws, ack["stream_id"], duration=0.3)
        assert got == [frame]
    finally:
        await ws.close()


async def test_without_cv2_ack_has_no_width_and_frames_go_as_is(client, fixed_pin):
    http_client, server = client
    server._stream_sizer.resizer._available = False
    ws = await _connect(http_client, fixed_pin)
    try:
        ack = await _subscribe(ws, "camera_rear", max_width=640)
        assert "max_width" not in ack
        frame = _camera_jpeg()

        server.broadcast_frame("camera_rear", frame)

        got = await _collect_binary(ws, ack["stream_id"], duration=0.3)
        assert got == [frame]
    finally:
        await ws.close()


async def test_payload_that_is_not_jpeg_survives_a_width_request(client, fixed_pin):
    http_client, server = client
    ws = await _connect(http_client, fixed_pin)
    try:
        ack = await _subscribe(ws, "camera_rear", max_width=640)
        server.broadcast_frame("camera_rear", b"not a jpeg")
        got = await _collect_binary(ws, ack["stream_id"], duration=0.3)
        assert got == [b"not a jpeg"]
    finally:
        await ws.close()


async def test_max_width_works_together_with_max_hz(client, fixed_pin):
    http_client, server = client
    ws = await _connect(http_client, fixed_pin)
    try:
        ack = await _subscribe(ws, "camera_rear", max_width=640, max_hz=2)
        assert ack["max_width"] == 640
        assert ack["max_hz"] == 2.0
        for shade in (60, 90, 120, 150, 180):
            server.broadcast_frame("camera_rear", _camera_jpeg(shade=shade))

        got = await _collect_binary(ws, ack["stream_id"], duration=0.8)
        # первый кадр — сразу, последний — через слот ожидания; оба уменьшены
        assert [jpeg_size(item) for item in got] == [(640, 360), (640, 360)]
    finally:
        await ws.close()


async def test_closed_session_leaves_no_width_behind(client, fixed_pin):
    http_client, server = client
    ws = await _connect(http_client, fixed_pin)
    await _subscribe(ws, "camera_rear", max_width=640)
    assert server._stream_sizer.session_count() == 1

    await ws.close()
    deadline = time.monotonic() + 1.0
    while server._stream_sizer.session_count() and time.monotonic() < deadline:
        await asyncio.sleep(0.02)

    assert server._stream_sizer.session_count() == 0
