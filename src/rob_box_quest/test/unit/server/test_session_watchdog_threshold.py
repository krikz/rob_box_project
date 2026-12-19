"""Порог сторожа сеанса — 1,5 с (issue #5579, решение владельца 14.12.2026, TG 07:57:46Z: «порог на полторы секунды ок»).

До этого порог был 0,6 с. Точка доступа площадки уходит с канала на 0,5–0,8 с (#5554), и каждая вторая такая заминка
рвала сеанс: вход заново, подписки заново, 2–4 с без картинки. За ночь 13–14.12.2026 сторож закрыл сеанс страницы
в шлеме 141 раз, каждый раз на 0,60–0,75 с тишины.

Это порог безопасности, поэтому здесь закреплено и то, что изменилось, и то, что меняться не должно:

* сеанс переживает секунду тишины и закрывается после полутора;
* тем же числом заведён сторож моста — иначе он закрывал бы сеанс раньше (``test_quest_bridge.py``);
* робот под рулём по-прежнему встаёт через 0,5 с без команд: dead-man телеопа от порога сеанса не зависит;
* консоль, которая вела робота, остаётся «управлявшей» к моменту срабатывания сторожа — с прежним запасом.
"""

import ast
import asyncio
import json
import time
from pathlib import Path

import pytest
from aiohttp import WSMsgType
from aiohttp.test_utils import TestClient, TestServer

import rob_box_quest
from rob_box_quest.core.teleop import DEADMAN_TIMEOUT_S
from rob_box_quest.protocol.frame import FrameType, decode_frame, encode_frame
from rob_box_quest.server import ws_server as ws_server_module
from rob_box_quest.server.client_silence import DRIVING_MEMORY_MARGIN_S, DRIVING_MEMORY_S, console_was_driving
from rob_box_quest.server.session import (
    HEARTBEAT_INTERVAL_S,
    WATCHDOG_CHECK_PERIOD_S,
    WATCHDOG_TIMEOUT_S,
    ClientSession,
)
from rob_box_quest.server.ws_server import NoOpBridge, WSSServer, build_app

PIN = "123456"


# --- Числа: что решено и что не тронуто --------------------------------------


def test_session_watchdog_is_one_and_a_half_seconds():
    """Порог безопасности: менять только по слову владельца (#5579)."""
    assert WATCHDOG_TIMEOUT_S == 1.5


def test_teleop_deadman_is_still_half_a_second():
    """Робот под рулём встаёт через 0,5 с без команд — как до смены порога сеанса."""
    assert DEADMAN_TIMEOUT_S == 0.5
    assert DEADMAN_TIMEOUT_S < WATCHDOG_TIMEOUT_S


def test_silence_is_checked_often_enough():
    """Шаг проверки не вырос вместе с порогом: опоздание сторожа сеанса — не больше 0,3 с."""
    assert WATCHDOG_CHECK_PERIOD_S <= 0.3
    assert WATCHDOG_CHECK_PERIOD_S < WATCHDOG_TIMEOUT_S


def test_server_heartbeat_fits_many_times_into_the_threshold():
    """Клиент тем же сроком сторожит приём: heartbeat сервера (0,2 с) обязан укладываться в него с запасом."""
    assert HEARTBEAT_INTERVAL_S * 3 < WATCHDOG_TIMEOUT_S


def test_operator_is_still_the_operator_when_the_watchdog_fires():
    """К срабатыванию сторожа последней команде руля уже 1,5 с — консоль всё ещё считается управлявшей роботом."""
    assert DRIVING_MEMORY_S == pytest.approx(WATCHDOG_TIMEOUT_S + DRIVING_MEMORY_MARGIN_S)
    assert DRIVING_MEMORY_MARGIN_S >= 1.4, "запас над порогом — не меньше прежнего (2,0 с памяти при пороге 0,6 с)"
    late_timer_s = 1.0
    assert console_was_driving(
        command_age_s=WATCHDOG_TIMEOUT_S + late_timer_s, arbiter_holder=None, nav_goal_active=False
    )


def test_bridge_watchdog_is_built_on_the_session_threshold():
    """Сторож моста живёт на пороге сеанса: с меньшим он закрывал бы сеансы раньше сторожа сеанса.

    Узлу нужен ROS, поэтому читаем исходник; в образе то же проверяет ``test_quest_bridge.py`` на живом мосте.
    """
    source = (Path(rob_box_quest.__file__).parent / "quest_node.py").read_text(encoding="utf-8")
    assert "from .server.session import WATCHDOG_TIMEOUT_S as SESSION_WATCHDOG_TIMEOUT_S" in source
    watchdogs = [
        node
        for node in ast.walk(ast.parse(source))
        if isinstance(node, ast.Call) and getattr(node.func, "id", None) == "Watchdog"
    ]
    assert len(watchdogs) == 1, "сторож моста в узле один"
    assert watchdogs[0].args == []
    (timeout,) = watchdogs[0].keywords
    assert timeout.arg == "timeout_s"
    assert isinstance(timeout.value, ast.Name) and timeout.value.id == "SESSION_WATCHDOG_TIMEOUT_S"


def test_session_trips_strictly_after_the_threshold():
    session = ClientSession()
    session.mark_authenticated("0.1.0", [])
    session.last_ping_monotonic = 100.0

    assert session.watchdog_tripped(now_monotonic=101.0) is False
    assert session.watchdog_tripped(now_monotonic=101.49) is False
    assert session.watchdog_tripped(now_monotonic=101.51) is True


# --- Сторож сеанса: с каким шагом он смотрит ---------------------------------


async def test_session_watchdog_sleeps_one_check_period_between_looks(monkeypatch):
    """Шаг — ``WATCHDOG_CHECK_PERIOD_S``, а не половина порога: иначе тишину замечали бы с опозданием до 0,75 с."""
    asked = []

    async def record_and_stop(delay):
        asked.append(delay)
        raise asyncio.CancelledError

    session = ClientSession()
    session.mark_authenticated("0.1.0", [])
    server = WSSServer(bridge=NoOpBridge(), pin=PIN)
    monkeypatch.setattr(ws_server_module.asyncio, "sleep", record_and_stop)

    await server._watchdog_loop(None, session)

    assert asked == [WATCHDOG_CHECK_PERIOD_S]


# --- Сервер: секунда тишины и полторы ----------------------------------------


@pytest.fixture
def fixed_pin(monkeypatch):
    monkeypatch.setattr("rob_box_quest.server.ws_server.ACTIVE_PIN", PIN)
    return PIN


async def _enter(test_client):
    ws = await test_client.ws_connect("/quest")
    hello = json.dumps({"client_version": "9.9.9", "capabilities": [], "session_pin": PIN}).encode("utf-8")
    await ws.send_bytes(encode_frame(FrameType.HELLO, 0, hello))
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        msg = await ws.receive(timeout=1.0)
        if msg.type == WSMsgType.BINARY and decode_frame(msg.data)[0] == FrameType.WELCOME:
            return ws
    pytest.fail("WELCOME not received")


async def _ping_gets_pong(ws, timeout_s=1.0):
    ping = json.dumps({"cmd": "ping", "ts_ms": 7}).encode("utf-8")
    await ws.send_bytes(encode_frame(FrameType.JSON_CMD, 0, ping))
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        msg = await ws.receive(timeout=timeout_s)
        if msg.type != WSMsgType.BINARY:
            return False
        frame_type, _stream_id, payload = decode_frame(msg.data)[:3]
        if frame_type == FrameType.JSON_EVENT and json.loads(bytes(payload).decode("utf-8")).get("type") == "pong":
            return True
    return False


async def test_one_second_of_silence_keeps_the_session(fixed_pin):
    """Заминка точки доступа (0,5–0,8 с) и секунда сверху: сеанс жив, на ping приходит pong."""
    server = WSSServer(bridge=NoOpBridge(), pin=fixed_pin)
    async with TestClient(TestServer(build_app(server))) as test_client:
        ws = await _enter(test_client)

        await asyncio.sleep(1.0)

        assert server.get_active_sessions() == 1
        assert await _ping_gets_pong(ws)
        await ws.close()


async def test_silence_longer_than_the_threshold_closes_with_the_watchdog_code(fixed_pin):
    server = WSSServer(bridge=NoOpBridge(), pin=fixed_pin)
    async with TestClient(TestServer(build_app(server))) as test_client:
        ws = await _enter(test_client)
        entered_at = time.monotonic()

        close_code = None
        deadline = entered_at + WATCHDOG_TIMEOUT_S + 2.0
        while close_code is None and time.monotonic() < deadline:
            try:
                msg = await ws.receive(timeout=0.3)
            except asyncio.TimeoutError:
                continue
            if msg.type == WSMsgType.CLOSE:
                close_code = msg.data
            elif msg.type in (WSMsgType.CLOSED, WSMsgType.CLOSING):
                close_code = ws.close_code
        silent_for = time.monotonic() - entered_at
        await ws.close()

    assert close_code == 4002
    assert silent_for > WATCHDOG_TIMEOUT_S - 0.05, f"сеанс закрыт слишком рано: через {silent_for:.2f} с"
