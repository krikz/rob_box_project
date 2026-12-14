"""Журнал сеанса консоли (issue #5579).

12.12.2026 сторож сеанса трижды за 30 секунд закрыл соединение оператора, и по
журналу робота нельзя было сказать ни сколько сеансов было, ни чем они
кончились, ни кто молчал — клиент или сам сервер. Здесь проверяется, что:

* сеанс считает ping, самую долгую тишину между ними и опоздание таймера
  сторожа (``ClientSession``);
* при закрытии сервер пишет одну строку итога с причиной — для сторожа,
  неверного PIN, GOODBYE и обычного закрытия сокета.
"""

import asyncio
import json
import logging
import time

import pytest
from aiohttp import WSMsgType
from aiohttp.test_utils import TestClient, TestServer

from rob_box_quest.protocol.frame import FrameType, decode_frame, encode_frame
from rob_box_quest.server.session import WATCHDOG_TIMEOUT_S, ClientSession
from rob_box_quest.server.ws_server import NoOpBridge, WSSServer, build_app

WS_LOGGER = "rob_box_quest.server.ws_server"


# --- ClientSession: счётчики журнала ----------------------------------------


def _authenticated(at: float) -> ClientSession:
    session = ClientSession()
    session.mark_authenticated("0.1.0", [])
    # Отсчёт тишины — от рукопожатия; ставим его в известную точку.
    session.last_ping_monotonic = at
    session.created_monotonic = at
    return session


def test_feed_ping_counts_pings_and_keeps_longest_gap():
    session = _authenticated(at=100.0)

    session.feed_ping(now_monotonic=100.2)
    session.feed_ping(now_monotonic=100.75)
    session.feed_ping(now_monotonic=100.95)

    assert session.ping_count == 3
    assert session.max_ping_gap_s == pytest.approx(0.55)
    assert session.last_ping_monotonic == 100.95


def test_first_ping_gap_is_measured_from_hello():
    """Клиент, который после HELLO молчал 0,5 с, — уже почти у порога сторожа."""
    session = _authenticated(at=50.0)

    session.feed_ping(now_monotonic=50.5)

    assert session.max_ping_gap_s == pytest.approx(0.5)


def test_ping_before_hello_does_not_invent_a_gap():
    session = ClientSession()

    session.feed_ping(now_monotonic=10.0)

    assert session.ping_count == 1
    assert session.max_ping_gap_s == 0.0


def test_silent_for_is_zero_before_hello_and_grows_after():
    session = ClientSession()
    assert session.silent_for(now_monotonic=5.0) == 0.0

    session = _authenticated(at=100.0)
    assert session.silent_for(now_monotonic=100.7) == pytest.approx(0.7)


def test_note_loop_lag_keeps_maximum_and_ignores_early_wakeups():
    session = ClientSession()

    session.note_loop_lag(0.02)
    session.note_loop_lag(0.41)
    session.note_loop_lag(-0.001)
    session.note_loop_lag(0.05)

    assert session.max_loop_lag_s == pytest.approx(0.41)


def test_mark_closing_keeps_the_first_reason():
    """Сторож закрывает сокет, и следом приходит обрыв — причиной остаётся сторож."""
    session = ClientSession()

    session.mark_closing("watchdog")
    session.mark_closing("error")

    assert session.close_reason == "watchdog"


def test_journal_line_reports_how_the_session_lived():
    session = _authenticated(at=100.0)
    session.feed_ping(now_monotonic=100.2)
    session.feed_ping(now_monotonic=100.9)
    session.note_loop_lag(0.35)
    session.mark_closing("watchdog")

    line = session.journal_line(ws_close_code=4002, now_monotonic=101.6)

    assert line.startswith(f"session closed session_id={session.session_id} ")
    assert " reason=watchdog " in line
    assert " ws_code=4002 " in line
    assert " client=0.1.0 " in line
    assert " lived=1.6s " in line
    assert " pings=2 " in line
    assert " max_ping_gap=0.70s " in line
    assert " silent=0.70s " in line
    assert line.endswith(" loop_lag_max=0.35s")


def test_journal_line_without_named_reason_is_connection_closed():
    session = _authenticated(at=10.0)

    line = session.journal_line(ws_close_code=1001, now_monotonic=12.0)

    assert " reason=connection_closed " in line
    assert " ws_code=1001 " in line


# --- Сервер: строка итога при закрытии --------------------------------------


@pytest.fixture
def fixed_pin(monkeypatch):
    pin = "123456"
    monkeypatch.setattr("rob_box_quest.server.ws_server.ACTIVE_PIN", pin)
    return pin


@pytest.fixture
async def client(fixed_pin):
    server = WSSServer(bridge=NoOpBridge(), pin=fixed_pin)
    async with TestClient(TestServer(build_app(server))) as test_client:
        yield test_client


async def _hello(ws, pin):
    payload = json.dumps({"client_version": "9.9.9", "capabilities": [], "session_pin": pin}).encode("utf-8")
    await ws.send_bytes(encode_frame(FrameType.HELLO, 0, payload))


async def _wait_welcome(ws):
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        msg = await ws.receive(timeout=1.0)
        if msg.type == WSMsgType.BINARY and decode_frame(msg.data)[0] == FrameType.WELCOME:
            return
    pytest.fail("WELCOME not received")


async def _ping(ws):
    payload = json.dumps({"type": "ping", "ts_ms": 0}).encode("utf-8")
    await ws.send_bytes(encode_frame(FrameType.JSON_EVENT, 0, payload))


async def _wait_closed(ws, timeout_s):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            msg = await ws.receive(timeout=0.5)
        except asyncio.TimeoutError:
            continue
        if msg.type in (WSMsgType.CLOSE, WSMsgType.CLOSED, WSMsgType.CLOSING):
            return
    pytest.fail("server did not close the socket")


async def _journal_line(caplog, timeout_s=2.0):
    """Строка итога пишется сервером после закрытия сокета — ждём её."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        for record in caplog.records:
            message = record.getMessage()
            if record.name == WS_LOGGER and message.startswith("quest: session closed "):
                assert record.levelno == logging.INFO
                return message
        await asyncio.sleep(0.02)
    pytest.fail("no 'session closed' line in the journal")


@pytest.mark.asyncio
async def test_watchdog_close_is_journaled_with_silence_details(client, fixed_pin, caplog):
    caplog.set_level(logging.INFO, logger=WS_LOGGER)
    ws = await client.ws_connect("/quest")
    await _hello(ws, fixed_pin)
    await _wait_welcome(ws)

    # Молчим: сторож закрывает сокет после WATCHDOG_TIMEOUT_S.
    await _wait_closed(ws, WATCHDOG_TIMEOUT_S + 1.5)
    line = await _journal_line(caplog)
    await ws.close()

    # ws_code — код из ответного кадра клиента, а не наш 4002: причину несёт reason.
    assert " reason=watchdog " in line
    assert " client=9.9.9 " in line
    assert " pings=0 " in line
    trips = [r for r in caplog.records if r.name == WS_LOGGER and "watchdog trip" in r.getMessage()]
    assert len(trips) == 1
    assert trips[0].levelno == logging.WARNING
    trip = trips[0].getMessage()
    assert "silent=" in trip and f"limit={WATCHDOG_TIMEOUT_S:.1f}s" in trip
    assert "pings=0" in trip and "loop_lag_max=" in trip


@pytest.mark.asyncio
async def test_goodbye_is_journaled_as_goodbye_with_ping_count(client, fixed_pin, caplog):
    caplog.set_level(logging.INFO, logger=WS_LOGGER)
    ws = await client.ws_connect("/quest")
    await _hello(ws, fixed_pin)
    await _wait_welcome(ws)
    await _ping(ws)
    await _ping(ws)

    await ws.send_bytes(encode_frame(FrameType.GOODBYE, 0, b"{}"))
    await _wait_closed(ws, 1.5)
    line = await _journal_line(caplog)
    await ws.close()

    assert " reason=goodbye " in line
    assert " pings=2 " in line


@pytest.mark.asyncio
async def test_wrong_pin_is_journaled_as_auth_fail(client, caplog):
    caplog.set_level(logging.INFO, logger=WS_LOGGER)
    ws = await client.ws_connect("/quest")
    await _hello(ws, "000000")

    await _wait_closed(ws, 1.5)
    line = await _journal_line(caplog)
    await ws.close()

    assert " reason=auth_fail " in line
    assert " client=None " in line


@pytest.mark.asyncio
async def test_client_closing_the_socket_is_journaled_as_connection_closed(client, fixed_pin, caplog):
    caplog.set_level(logging.INFO, logger=WS_LOGGER)
    ws = await client.ws_connect("/quest")
    await _hello(ws, fixed_pin)
    await _wait_welcome(ws)
    await _ping(ws)

    await ws.close()
    line = await _journal_line(caplog)

    assert " reason=connection_closed " in line
    assert " pings=1 " in line
