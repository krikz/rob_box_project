"""Regression tests for the table-driven JSON_CMD dispatcher (issue #2195)."""

from __future__ import annotations

import ast
import inspect
import logging
from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock

import pytest

from rob_box_quest.protocol.frame import FrameType
from rob_box_quest.server.session import ClientSession
from rob_box_quest.server.ws_server import JSON_CMD_HANDLERS, NoOpBridge, WSSServer

EXPECTED_JSON_COMMANDS = {
    "ping",
    "stream_list",
    "stream_select",
    "teleop_twist",
    "teleop_heartbeat",
    "stop_emergency",
    "reset_emergency",
    "voice_ptt_start",
    "voice_ptt_stop",
    "voice_mode",
    "voice_listen_start",
    "voice_listen_stop",
    "supervisor_acquire_floor",
    "supervisor_release_floor",
    "supervisor_get_state",
    # [voice-vr 09 / issue #2194] канонические имена (ADR-0080 §1.2),
    # влиты в develop до voice-vr 10 — avatar_get_state НЕ регистрируем
    # (senderless, удалён).
    "avatar_acquire_floor",
    "avatar_release_floor",
    "list_voices",
    "set_voice",
    "voice_pipeline",
    "preview_voice",
    # issue #3151 — Captain Bridge волна 2: nav-цель из VR.
    "nav_goal",
    "nav_cancel",
    # issues #5539, #5579 — сводка клиента об отрисовке и связи.
    "client_report",
    # issue #5672 — журнал страницы клиента.
    "client_journal",
    # ADR-0135 / #6033 — экран «ЛИЦА»: список и снимок у владельца лиц; #6051 — склейка дублей «ОБЪЕДИНИТЬ».
    "face_list",
    "face_photo",
    "face_merge",
    # #6302 — плитка «СТАНЦИЯ»: стыковка и съезд со станции, отмена.
    "dock",
    "dock_cancel",
    # Глаза робота смотрят туда, куда повёрнута голова оператора в шлеме.
    "head_pose",
}


@pytest.fixture
def dispatcher():
    server = WSSServer(bridge=NoOpBridge(), pin="123456")
    server._send = AsyncMock()
    server._send_error = AsyncMock()
    session = ClientSession(session_id="session-json-cmd")
    return server, SimpleNamespace(), session


def test_json_cmd_handler_table_covers_existing_dispatch_contract() -> None:
    assert set(JSON_CMD_HANDLERS) == EXPECTED_JSON_COMMANDS
    assert len(set(JSON_CMD_HANDLERS.values())) >= 15


def test_on_json_cmd_is_only_a_table_dispatcher() -> None:
    import textwrap

    source = textwrap.dedent(inspect.getsource(WSSServer._on_json_cmd))
    node = ast.parse(source)
    decisions = sum(
        isinstance(
            item,
            (
                ast.If,
                ast.For,
                ast.While,
                ast.Try,
                ast.BoolOp,
                ast.IfExp,
                ast.Match,
            ),
        )
        for item in ast.walk(node)
    )
    assert decisions <= 2


@pytest.mark.asyncio
async def test_json_cmd_dispatches_registered_handler(dispatcher, monkeypatch) -> None:
    server, ws, session = dispatcher
    handler = AsyncMock()
    monkeypatch.setitem(JSON_CMD_HANDLERS, "ping", handler)

    await server._on_json_cmd(ws, session, {"cmd": "ping", "ts_ms": 1})

    handler.assert_awaited_once_with(server, ws, session, {"cmd": "ping", "ts_ms": 1})


@pytest.mark.asyncio
async def test_json_cmd_ping_feeds_watchdog_and_echoes_pong(dispatcher) -> None:
    """Живой клиент шлёт JSON_CMD{cmd:ping}. Обработчик обязан и накормить
    сторож сессии, и вернуть pong с тем же ts_ms — иначе HUD теряет RTT."""
    server, ws, session = dispatcher
    session.mark_authenticated("0.1.0", ["webxr"])
    before = session.last_ping_monotonic

    await server._on_json_cmd(ws, session, {"cmd": "ping", "ts_ms": 1_700_000_000_123})

    assert session.last_ping_monotonic >= before
    server._send.assert_awaited_once()
    args = server._send.await_args.args
    assert args[1] == FrameType.JSON_EVENT
    assert args[3]["type"] == "pong"
    assert args[3]["ts_ms"] == 1_700_000_000_123
    assert args[3]["server_ts_ms"] > 1_700_000_000_000


@pytest.mark.asyncio
async def test_unknown_json_cmd_returns_terminal_error_and_warning(
    dispatcher, caplog
) -> None:
    server, ws, session = dispatcher

    with caplog.at_level(logging.WARNING):
        await server._on_json_cmd(ws, session, {"cmd": "not_registered"})

    from rob_box_quest.server.session import ErrorCode

    server._send_error.assert_awaited_once_with(
        ws,
        0,
        ErrorCode.UNKNOWN_COMMAND,
        "unknown JSON_CMD: 'not_registered'",
    )
    assert any(
        "not_registered" in record.message and "session-json-cmd" in record.message
        for record in caplog.records
    )


@pytest.mark.asyncio
async def test_set_voice_routes_directly_to_provider(dispatcher, monkeypatch) -> None:
    """ADR-0087 (2026-09-09, вариант (a)): ``set_voice`` cmd маршрут —
    это ТОЛЬКО AV-27 picker (``_json_cmd_set_voice_provider`` →
    ``bridge.set_voice``). Legacy AV-28 style/language ветка удалена
    вместе с ``_json_cmd_set_voice_style`` — никаких mode/style guess,
    никакого ``bridge.set_voice_preset``/``set_voice_language``.
    """
    server, ws, session = dispatcher
    monkeypatch.setattr(server, "_voice_rate_limit_check", lambda *_args: True)
    server.bridge.set_voice = MagicMock(return_value=(True, "alena", "", []))
    server.bridge.set_voice_preset = MagicMock()
    server.bridge.set_voice_language = MagicMock()

    # Самый «грязный» payload: был preset из whitelist + language —
    # раньше это уверенно отправлялось в style-ветку, теперь
    # picker-фоллбэк через ``_validate_voice_set_payload`` уже не
    # существует, и ``bridge.set_voice`` всё равно вызывается.
    await JSON_CMD_HANDLERS["set_voice"](
        server,
        ws,
        session,
        {"cmd": "set_voice", "voice_id": "alena", "preset": "lenin"},
    )

    server.bridge.set_voice.assert_called_once()
    server.bridge.set_voice_preset.assert_not_called()
    server.bridge.set_voice_language.assert_not_called()
    server._send_error.assert_not_awaited()
