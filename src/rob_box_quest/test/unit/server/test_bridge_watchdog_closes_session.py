"""Сторож моста закрывает и сеанс: руль не остаётся заблокированным при живом соединении (issue #5579).

Сторож моста (стоп робота, блокировка руля) проверяет тишину клиента раз в 0,1 с, сторож сеанса (закрытие сокета) —
раз в 0,3 с. Тишину чуть дольше порога мост замечал, а сторож сеанса мог пропустить. 12.12.2026 в 19:12Z на консоли
площадки (порог тогда был 0,6 с): тишина 0,73 с, сторож моста сработал, сеанс прожил ещё минуту — с рулём, который
снимает с блокировки только новый HELLO. Теперь срабатывание моста закрывает сеансы молчащих клиентов тем же кодом
4002.
"""

import ast
import asyncio
import json
import logging
import time
from pathlib import Path

import pytest
from aiohttp import WSMsgType
from aiohttp.test_utils import TestClient, TestServer

import rob_box_quest
from rob_box_quest.protocol.frame import FrameType, decode_frame, encode_frame
from rob_box_quest.server import ws_server as ws_server_module
from rob_box_quest.server.session import WATCHDOG_TIMEOUT_S
from rob_box_quest.server.ws_server import (
    NoOpBridge,
    WSSServer,
    build_app,
    close_sessions_on_client_silence,
)

WS_LOGGER = "rob_box_quest.server.ws_server"


@pytest.fixture
def fixed_pin(monkeypatch):
    pin = "123456"
    monkeypatch.setattr("rob_box_quest.server.ws_server.ACTIVE_PIN", pin)
    return pin


@pytest.fixture
async def stand(fixed_pin, monkeypatch):
    """Сервер, у которого сторож сеанса «спит»: тишину видит только тот, кто спросит сам.

    Растягиваем шаг проверки сторожа сеанса (``ws_server.WATCHDOG_CHECK_PERIOD_S``); порог тишины самого сеанса
    (``session.WATCHDOG_TIMEOUT_S``) не трогаем. Так воспроизводится случай «мост заметил, сеанс — нет».
    """
    monkeypatch.setattr(ws_server_module, "WATCHDOG_CHECK_PERIOD_S", 120.0)
    server = WSSServer(bridge=NoOpBridge(), pin=fixed_pin)
    async with TestClient(TestServer(build_app(server))) as client:
        server.set_send_loop(asyncio.get_running_loop())
        yield client, server


async def _enter(client, pin):
    ws = await client.ws_connect("/quest")
    payload = json.dumps({"client_version": "9.9.9", "capabilities": [], "session_pin": pin}).encode("utf-8")
    await ws.send_bytes(encode_frame(FrameType.HELLO, 0, payload))
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        msg = await ws.receive(timeout=1.0)
        if msg.type == WSMsgType.BINARY and decode_frame(msg.data)[0] == FrameType.WELCOME:
            return ws
    pytest.fail("WELCOME not received")


async def _ping(ws):
    payload = json.dumps({"type": "ping", "ts_ms": 0}).encode("utf-8")
    await ws.send_bytes(encode_frame(FrameType.JSON_EVENT, 0, payload))


async def _close_code(ws, timeout_s=2.0):
    """Дождаться закрытия сокета сервером; вернуть код закрытия (None — не закрыт за срок)."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            msg = await ws.receive(timeout=0.3)
        except asyncio.TimeoutError:
            continue
        if msg.type == WSMsgType.CLOSE:
            return msg.data
        if msg.type in (WSMsgType.CLOSED, WSMsgType.CLOSING):
            return ws.close_code
    return None


def _messages(caplog, fragment):
    return [r.getMessage() for r in caplog.records if r.name == WS_LOGGER and fragment in r.getMessage()]


async def _wait_message(caplog, fragment, timeout_s=2.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        found = _messages(caplog, fragment)
        if found:
            return found
        await asyncio.sleep(0.02)
    pytest.fail(f"нет строки журнала с «{fragment}»")


async def test_silent_session_is_closed_with_the_watchdog_code(stand, fixed_pin, caplog):
    caplog.set_level(logging.INFO, logger=WS_LOGGER)
    client, server = stand
    ws = await _enter(client, fixed_pin)
    await asyncio.sleep(WATCHDOG_TIMEOUT_S + 0.15)
    assert server.get_active_sessions() == 1, "сторож сеанса в этом стенде спит — сеанс обязан быть жив"

    # Как на роботе: сторож моста живёт в потоке ROS, а не в цикле событий сервера.
    scheduled = await asyncio.to_thread(close_sessions_on_client_silence, server)

    assert scheduled == 1
    assert await _close_code(ws) == 4002
    await ws.close()
    closed = await _wait_message(caplog, "quest: session closed ")
    assert " reason=watchdog " in closed[0]
    trips = _messages(caplog, "watchdog trip")
    assert len(trips) == 1, trips
    assert "(сторож моста)" in trips[0]
    # В строке — сколько клиент молчал на самом деле и порог, с которым это сравнили.
    silent_s = float(trips[0].split("silent=")[1].split("s")[0])
    assert WATCHDOG_TIMEOUT_S < silent_s < WATCHDOG_TIMEOUT_S + 1.0
    assert f"limit={WATCHDOG_TIMEOUT_S:.1f}s" in trips[0]


async def test_session_that_keeps_pinging_is_left_alone(stand, fixed_pin):
    client, server = stand
    silent = await _enter(client, fixed_pin)
    alive = await _enter(client, fixed_pin)
    deadline = time.monotonic() + WATCHDOG_TIMEOUT_S + 0.15
    while time.monotonic() < deadline:
        await _ping(alive)
        await asyncio.sleep(0.1)

    scheduled = await asyncio.to_thread(close_sessions_on_client_silence, server)

    assert scheduled == 1
    assert await _close_code(silent) == 4002
    # Живой сеанс работает дальше: на ping приходит pong.
    await _ping(alive)
    got_pong = False
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline and not got_pong:
        msg = await alive.receive(timeout=1.0)
        assert msg.type == WSMsgType.BINARY, f"живой сеанс закрыт: {msg.type}"
        ftype, _sid, payload = decode_frame(msg.data)
        got_pong = ftype == FrameType.JSON_EVENT and json.loads(payload.decode("utf-8")).get("type") == "pong"
    assert got_pong
    await silent.close()
    await alive.close()


async def test_session_before_hello_is_not_closed(stand):
    """До HELLO сторож не считается: сокет, который ещё не вошёл, мост не закрывает."""
    client, server = stand
    ws = await client.ws_connect("/quest")
    await asyncio.sleep(WATCHDOG_TIMEOUT_S + 0.15)

    assert await asyncio.to_thread(close_sessions_on_client_silence, server) == 0
    assert await _close_code(ws, timeout_s=0.4) is None
    await ws.close()


async def test_second_call_does_not_close_or_report_twice(stand, fixed_pin, caplog):
    caplog.set_level(logging.INFO, logger=WS_LOGGER)
    client, server = stand
    ws = await _enter(client, fixed_pin)
    await asyncio.sleep(WATCHDOG_TIMEOUT_S + 0.15)

    first = await asyncio.to_thread(close_sessions_on_client_silence, server)
    second = await asyncio.to_thread(close_sessions_on_client_silence, server)

    assert (first, second) == (1, 0)
    assert await _close_code(ws) == 4002
    await ws.close()
    await _wait_message(caplog, "quest: session closed ")
    assert len(_messages(caplog, "watchdog trip")) == 1


def test_without_a_server_loop_nothing_is_scheduled(fixed_pin):
    """Сервер ещё не запущен (нет цикла событий) — закрывать некого и нечем."""
    server = WSSServer(bridge=NoOpBridge(), pin=fixed_pin)

    assert close_sessions_on_client_silence(server) == 0


def test_node_closes_sessions_after_the_emergency_stop():
    """Тишина клиента в узле (``quest_node._on_client_silence``): стоп, блокировка руля и следом — закрытие сеансов.

    Разбираем исходник, а не импортируем узел: ему нужен ROS. Кого останавливать, а кого только закрыть, решает
    ``client_silence.console_was_driving`` (#5642) — проверено в ``test_client_silence.py``.
    """
    source = (Path(rob_box_quest.__file__).parent / "quest_node.py").read_text(encoding="utf-8")
    reaction = next(
        node
        for node in ast.parse(source).body
        if isinstance(node, ast.FunctionDef) and node.name == "_on_client_silence"
    )
    calls = [ast.unparse(node.func) for node in ast.walk(reaction) if isinstance(node, ast.Call)]

    assert "bridge.emergency_stop" in calls
    assert "close_sessions_on_client_silence" in calls
    lines = {
        ast.unparse(node.func): node.lineno
        for node in ast.walk(reaction)
        if isinstance(node, ast.Call)
        and ast.unparse(node.func) in ("bridge.emergency_stop", "close_sessions_on_client_silence")
    }
    assert lines["bridge.emergency_stop"] < lines["close_sessions_on_client_silence"]
    # Закрытие сеансов — вне ветки «консоль управляла»: молчащий зритель тоже закрывается.
    closing = next(
        node
        for node in reaction.body
        if isinstance(node, ast.Expr)
        and isinstance(node.value, ast.Call)
        and ast.unparse(node.value.func) == "close_sessions_on_client_silence"
    )
    assert closing in reaction.body
