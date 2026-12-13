"""Журнал страницы клиента — ``JSON_CMD{cmd: "client_journal"}`` (issue #5672).

Что проверяем:

* разбор: записи — непустые строки, управляющие знаки в них заменены пробелами, длина ограничена; не список или
  слишком много записей — отказ;
* обработчик: каждая запись — строка журнала узла с номером сеанса; роботу и клиенту не уходит ничего, сторожей
  команда не кормит;
* норма на сеанс: больше ``LINES_PER_WINDOW`` строк за минуту в журнал не идёт, о числе отброшенного — одна строка;
* команда есть в каталоге протокола и в таблице обработчиков.
"""

from __future__ import annotations

import logging
from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock

import pytest

from rob_box_core.bridge_protocol import COMMANDS
from rob_box_quest.server import client_journal
from rob_box_quest.server.client_journal import (
    LINES_PER_WINDOW,
    MAX_ENTRIES,
    MAX_ENTRY_CHARS,
    WINDOW_S,
    clean_entry,
    json_cmd_client_journal,
    parse_client_journal,
)
from rob_box_quest.server.session import ClientSession
from rob_box_quest.server.ws_server import JSON_CMD_HANDLERS, NoOpBridge

ENTRY = "2026-12-13T11:04:37.912Z b3 связь: reconnecting — socket closed: watchdog"


def _payload(entries):
    return {"cmd": "client_journal", "ts_ms": 1_797_160_000_000, "entries": entries}


# --- разбор -----------------------------------------------------------------


def test_parse_keeps_entries_in_order() -> None:
    assert parse_client_journal(_payload([ENTRY, "b3 связь: connected"])) == [ENTRY, "b3 связь: connected"]


def test_entry_cannot_start_a_new_journal_line() -> None:
    """Запись клиента не может выдать себя за строку сервера: перевод строки в ней — пробел."""
    forged = "b3 ошибка\n[INFO] [rob_box_quest.server.ws_server]: quest: WELCOME session_id=fake\r\x1b[0m"

    cleaned = clean_entry(forged)

    assert cleaned is not None
    assert "\n" not in cleaned and "\r" not in cleaned and "\x1b" not in cleaned
    assert cleaned.startswith("b3 ошибка [INFO] ")


def test_entry_is_cut_to_the_limit() -> None:
    cleaned = clean_entry("я" * (MAX_ENTRY_CHARS + 100))

    assert cleaned is not None
    assert len(cleaned) == MAX_ENTRY_CHARS


@pytest.mark.parametrize("value", [None, 5, 3.5, True, ["a"], {"s": "a"}, "", "   ", "\n\t"])
def test_not_a_text_entry_is_dropped(value) -> None:
    assert clean_entry(value) is None


def test_parse_drops_bad_entries_and_keeps_the_rest() -> None:
    assert parse_client_journal(_payload([ENTRY, None, 7, "", "b3 страница закрывается"])) == [
        ENTRY,
        "b3 страница закрывается",
    ]


@pytest.mark.parametrize("entries", [None, "одна строка", {"0": ENTRY}, 5])
def test_parse_rejects_entries_that_are_not_a_list(entries) -> None:
    assert parse_client_journal(_payload(entries)) is None


def test_parse_rejects_a_batch_over_the_limit() -> None:
    assert parse_client_journal(_payload([ENTRY] * MAX_ENTRIES)) is not None
    assert parse_client_journal(_payload([ENTRY] * (MAX_ENTRIES + 1))) is None


# --- обработчик -------------------------------------------------------------


@pytest.fixture
def handler_setup():
    bridge = MagicMock(spec=NoOpBridge)
    server = SimpleNamespace(bridge=bridge, _send=AsyncMock(), _send_error=AsyncMock())
    session = ClientSession(session_id="session-journal")
    session.mark_authenticated("0.1.0", ["webxr"])
    return server, SimpleNamespace(), session


@pytest.mark.asyncio
async def test_handler_writes_each_entry_as_a_journal_line_and_sends_nothing(handler_setup, caplog) -> None:
    server, ws, session = handler_setup
    ping_before = session.last_ping_monotonic

    with caplog.at_level(logging.INFO, logger=client_journal.__name__):
        await json_cmd_client_journal(server, ws, session, _payload([ENTRY, "b4 страница открыта: клиент 0.1.0"]))

    assert [record.getMessage() for record in caplog.records] == [
        f"quest: client_journal session_id=session-journal | {ENTRY}",
        "quest: client_journal session_id=session-journal | b4 страница открыта: клиент 0.1.0",
    ]
    # Ответа нет, роботу ничего не уходит, сторожей команда не кормит.
    server._send.assert_not_awaited()
    server._send_error.assert_not_awaited()
    assert server.bridge.method_calls == []
    assert session.last_ping_monotonic == ping_before
    assert session.ping_count == 0


@pytest.mark.asyncio
async def test_handler_says_when_the_batch_is_not_by_the_catalog(handler_setup, caplog) -> None:
    server, ws, session = handler_setup

    with caplog.at_level(logging.INFO, logger=client_journal.__name__):
        await json_cmd_client_journal(server, ws, session, _payload("не список"))

    records = list(caplog.records)
    assert len(records) == 1
    assert records[0].levelno == logging.WARNING
    assert "client_journal rejected session_id=session-journal" in records[0].getMessage()
    server._send_error.assert_not_awaited()


@pytest.mark.asyncio
async def test_empty_batch_writes_nothing(handler_setup, caplog) -> None:
    server, ws, session = handler_setup

    with caplog.at_level(logging.INFO, logger=client_journal.__name__):
        await json_cmd_client_journal(server, ws, session, _payload([]))

    assert caplog.records == []


@pytest.mark.asyncio
async def test_a_flooding_client_gets_a_limited_number_of_lines_per_minute(handler_setup, caplog, monkeypatch) -> None:
    server, ws, session = handler_setup
    clock = {"now": 500.0}
    monkeypatch.setattr(client_journal.time, "monotonic", lambda: clock["now"])
    batches = LINES_PER_WINDOW // MAX_ENTRIES + 2

    with caplog.at_level(logging.INFO, logger=client_journal.__name__):
        for _ in range(batches):
            await json_cmd_client_journal(server, ws, session, _payload([ENTRY] * MAX_ENTRIES))
            clock["now"] += 1.0
        written_in_first_minute = len(caplog.records)
        # Минута прошла: норма новая, а о том, что было отброшено, сказано одной строкой.
        clock["now"] += WINDOW_S
        await json_cmd_client_journal(server, ws, session, _payload([ENTRY]))

    assert written_in_first_minute == LINES_PER_WINDOW
    tail = [record for record in caplog.records[written_in_first_minute:]]
    assert [record.levelno for record in tail] == [logging.WARNING, logging.INFO]
    dropped = batches * MAX_ENTRIES - LINES_PER_WINDOW
    assert f"отброшено строк: {dropped}" in tail[0].getMessage()
    assert tail[1].getMessage().endswith(ENTRY)


# --- каталог ----------------------------------------------------------------


def test_command_is_in_the_catalog_and_in_the_dispatch_table() -> None:
    spec = next(command for command in COMMANDS if command.name == "client_journal")

    assert spec.server_dispatched is True
    assert spec.payload["entries"] == "list[str]"
    assert JSON_CMD_HANDLERS["client_journal"] is json_cmd_client_journal
