"""Отчёт клиента об отрисовке и связи — ``JSON_CMD{cmd: "client_report"}`` (issues #5539, #5579).

Что проверяем:

* разбор: обязательные поля, границы, типы; необязательные поля появляются только когда клиент их прислал;
* строка журнала: числа, по которым ищут причину ряби и разрывов, стоят в ней рядом;
* обработчик: одна строка на отчёт, не чаще раза в ``REPORT_MIN_INTERVAL_S``; роботу и клиенту не уходит ничего,
  сторожей команда не кормит;
* сеанс: тишина между ping считается за окно отчёта отдельно от итога сеанса.
"""

from __future__ import annotations

import logging
from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock

import pytest

from rob_box_core.bridge_protocol import COMMANDS
from rob_box_quest.server import client_report
from rob_box_quest.server.client_report import (
    REPORT_MIN_INTERVAL_S,
    ClientReport,
    json_cmd_client_report,
    parse_client_report,
    report_line,
)
from rob_box_quest.server.session import ClientSession
from rob_box_quest.server.ws_server import JSON_CMD_HANDLERS, NoOpBridge, WSSServer


def _payload(**overrides):
    """Отчёт шлема за десять секунд на 72 Гц — как его шлёт клиент."""
    payload = {
        "cmd": "client_report",
        "ts_ms": 1_797_141_000_000,
        "window_ms": 10_000,
        "xr": True,
        "frames": 720,
        "frame_p50_ms": 13.9,
        "frame_p95_ms": 14.1,
        "frame_max_ms": 27.8,
        "long_frames": 3,
        "stray_frames": 0,
        "render_p50_ms": 3.1,
        "render_p95_ms": 4.6,
        "render_max_ms": 9.9,
        "uploads": 233,
        "late_uploads": 0,
        "upload_bytes": 12_400_000,
        "worst_upload_bytes": 3_686_400,
        "ping_gap_max_ms": 212.0,
        "rtt_p50_ms": 4.0,
        "rtt_max_ms": 11.0,
        "xr_rate_hz": 72.0,
        "foveation": 1.0,
        "fb_width": 3616,
        "fb_height": 1920,
        "heap_mb": 143.2,
        "visibility": "visible",
    }
    payload.update(overrides)
    return payload


# --- разбор -----------------------------------------------------------------


def test_parse_full_report_keeps_every_field() -> None:
    report = parse_client_report(_payload())

    assert isinstance(report, ClientReport)
    assert report.xr is True
    assert report.window_ms == 10_000
    assert report.frames == 720
    assert report.frame_max_ms == 27.8
    assert report.late_uploads == 0
    assert report.worst_upload_bytes == 3_686_400
    assert report.ping_gap_max_ms == 212.0
    assert report.fb_width == 3616 and report.fb_height == 1920
    assert report.visibility == "visible"


def test_parse_report_without_optional_fields() -> None:
    """Вне VR клиент не знает частоту дисплея, фовеацию и буфер кадра — и не присылает их."""
    payload = _payload(xr=False)
    for name in ("rtt_p50_ms", "rtt_max_ms", "xr_rate_hz", "foveation", "fb_width", "fb_height", "heap_mb", "visibility"):
        del payload[name]

    report = parse_client_report(payload)

    assert report is not None
    assert report.xr is False
    assert report.xr_rate_hz is None
    assert report.foveation is None
    assert report.fb_width is None
    assert report.heap_mb is None
    assert report.visibility is None


@pytest.mark.parametrize(
    "missing",
    ["xr", "window_ms", "frames", "frame_p50_ms", "stray_frames", "render_max_ms", "uploads", "late_uploads", "ping_gap_max_ms"],
)
def test_parse_rejects_report_without_required_field(missing: str) -> None:
    payload = _payload()
    del payload[missing]

    assert parse_client_report(payload) is None


@pytest.mark.parametrize(
    "name, value",
    [
        ("frames", -1),
        ("frames", "720"),
        ("frames", True),
        ("frame_max_ms", float("nan")),
        ("frame_max_ms", float("inf")),
        ("window_ms", 10**9),
        ("late_uploads", None),
        ("xr", 1),
    ],
)
def test_parse_rejects_required_field_out_of_bounds(name: str, value) -> None:
    assert parse_client_report(_payload(**{name: value})) is None


@pytest.mark.parametrize(
    "name, value",
    [("foveation", 3.0), ("xr_rate_hz", "72"), ("fb_width", -1), ("heap_mb", float("nan")), ("visibility", "sleeping")],
)
def test_parse_drops_bad_optional_field_and_keeps_the_report(name: str, value) -> None:
    report = parse_client_report(_payload(**{name: value}))

    assert report is not None
    assert getattr(report, name) is None


def test_integer_fields_come_out_as_integers() -> None:
    report = parse_client_report(_payload(frames=720.0, uploads=233.0, fb_width=3616.0))

    assert report is not None
    assert isinstance(report.frames, int)
    assert isinstance(report.uploads, int)
    assert isinstance(report.fb_width, int)
    assert isinstance(report.frame_p50_ms, float)


# --- строка журнала ---------------------------------------------------------


def test_report_line_puts_render_and_link_numbers_side_by_side() -> None:
    report = parse_client_report(_payload())
    assert report is not None

    line = report_line("s-1", report, server_ping_gap_s=0.68)

    assert line == (
        "client_report session_id=s-1 xr=1 window=10.0s frames=720 fps=72.0"
        " frame_ms=13.9/14.1/27.8 long=3 stray=0 render_ms=3.1/4.6/9.9"
        " uploads=233 late=0 upload_mb=12.4 worst_mb=3.7"
        " ping_timer_gap=212ms server_ping_gap=680ms"
        " rtt_ms=4/11 xr_rate=72 foveation=1.00 fb=3616x1920 visibility=visible heap_mb=143"
    )


def test_report_line_without_optional_fields_ends_at_ping_gaps() -> None:
    payload = _payload(xr=False)
    for name in ("rtt_p50_ms", "rtt_max_ms", "xr_rate_hz", "foveation", "fb_width", "fb_height", "heap_mb", "visibility"):
        del payload[name]
    report = parse_client_report(payload)
    assert report is not None

    line = report_line("s-2", report, server_ping_gap_s=0.2)

    assert line.startswith("client_report session_id=s-2 xr=0 ")
    assert line.endswith("ping_timer_gap=212ms server_ping_gap=200ms")


def test_report_line_shows_render_calls_outside_xr_frames() -> None:
    """Второй цикл отрисовки в сеансе XR виден в строке числом вызовов (#5539)."""
    report = parse_client_report(_payload(frames=570, stray_frames=566))
    assert report is not None

    assert " frames=570 fps=57.0 " in report_line("s-4", report, server_ping_gap_s=0.2)
    assert " long=3 stray=566 render_ms=" in report_line("s-4", report, server_ping_gap_s=0.2)


def test_report_line_survives_zero_window() -> None:
    report = parse_client_report(_payload(window_ms=0))
    assert report is not None

    assert " fps=0.0 " in report_line("s-3", report, server_ping_gap_s=0.0)


# --- обработчик -------------------------------------------------------------


@pytest.fixture
def handler_setup():
    bridge = MagicMock(spec=NoOpBridge)
    server = SimpleNamespace(bridge=bridge, _send=AsyncMock(), _send_error=AsyncMock())
    session = ClientSession(session_id="session-report")
    session.mark_authenticated("0.1.0", ["webxr"])
    return server, SimpleNamespace(), session


@pytest.mark.asyncio
async def test_handler_writes_one_journal_line_and_sends_nothing(handler_setup, caplog) -> None:
    server, ws, session = handler_setup
    ping_before = session.last_ping_monotonic

    with caplog.at_level(logging.INFO, logger=client_report.__name__):
        await json_cmd_client_report(server, ws, session, _payload())

    lines = [record.getMessage() for record in caplog.records]
    assert len(lines) == 1
    assert lines[0].startswith("quest: client_report session_id=session-report xr=1 ")
    assert " late=0 " in lines[0]
    # Ответа нет, роботу ничего не уходит, сторожей команда не кормит.
    server._send.assert_not_awaited()
    server._send_error.assert_not_awaited()
    assert server.bridge.method_calls == []
    assert session.last_ping_monotonic == ping_before
    assert session.ping_count == 0


@pytest.mark.asyncio
async def test_handler_accepts_reports_no_more_often_than_the_limit(handler_setup, caplog, monkeypatch) -> None:
    server, ws, session = handler_setup
    clock = {"now": 100.0}
    monkeypatch.setattr(client_report.time, "monotonic", lambda: clock["now"])

    with caplog.at_level(logging.INFO, logger=client_report.__name__):
        await json_cmd_client_report(server, ws, session, _payload())
        clock["now"] += REPORT_MIN_INTERVAL_S - 0.1
        await json_cmd_client_report(server, ws, session, _payload(frames=1))
        clock["now"] += 0.2
        await json_cmd_client_report(server, ws, session, _payload(frames=2))

    lines = [record.getMessage() for record in caplog.records]
    assert len(lines) == 2
    assert " frames=720 " in lines[0]
    assert " frames=2 " in lines[1]


@pytest.mark.asyncio
async def test_handler_says_once_when_the_report_is_not_by_the_catalog(handler_setup, caplog) -> None:
    server, ws, session = handler_setup

    with caplog.at_level(logging.INFO, logger=client_report.__name__):
        await json_cmd_client_report(server, ws, session, _payload(frames="many"))
        # Второй мусорный отчёт сразу следом — под тем же ограничением частоты, что и годные.
        await json_cmd_client_report(server, ws, session, _payload(frames="many"))

    records = list(caplog.records)
    assert len(records) == 1
    assert records[0].levelno == logging.WARNING
    assert "client_report rejected session_id=session-report" in records[0].getMessage()
    server._send_error.assert_not_awaited()


@pytest.mark.asyncio
async def test_line_carries_server_side_ping_silence_of_the_same_window(handler_setup, caplog, monkeypatch) -> None:
    """Сервер ставит рядом с паузой таймера клиента свою тишину между ping за то же окно (#5579)."""
    server, ws, session = handler_setup
    clock = {"now": 100.0}
    monkeypatch.setattr(client_report.time, "monotonic", lambda: clock["now"])
    start = session.last_ping_monotonic
    session.feed_ping(start + 0.2)
    session.feed_ping(start + 0.9)  # тишина 0,7 с
    session.feed_ping(start + 1.1)

    with caplog.at_level(logging.INFO, logger=client_report.__name__):
        await json_cmd_client_report(server, ws, session, _payload(ping_gap_max_ms=215.0))
        session.feed_ping(start + 1.3)
        clock["now"] += REPORT_MIN_INTERVAL_S
        await json_cmd_client_report(server, ws, session, _payload(ping_gap_max_ms=205.0))

    lines = [record.getMessage() for record in caplog.records]
    assert "ping_timer_gap=215ms server_ping_gap=700ms" in lines[0]
    # Следующее окно считается заново; итог сеанса при этом помнит худшее.
    assert "ping_timer_gap=205ms server_ping_gap=200ms" in lines[1]
    assert session.max_ping_gap_s == pytest.approx(0.7)


# --- сеанс и каталог --------------------------------------------------------


def test_session_counts_ping_silence_per_report_window() -> None:
    session = ClientSession(session_id="s")
    session.mark_authenticated("0.1.0", [])
    start = session.last_ping_monotonic

    session.feed_ping(start + 0.3)
    assert session.take_report_ping_gap() == pytest.approx(0.3)
    assert session.take_report_ping_gap() == 0.0
    session.feed_ping(start + 0.4)
    assert session.take_report_ping_gap() == pytest.approx(0.1)
    assert session.max_ping_gap_s == pytest.approx(0.3)


def test_command_is_in_the_catalog_and_in_the_dispatch_table() -> None:
    spec = next(command for command in COMMANDS if command.name == "client_report")

    assert spec.server_dispatched is True
    assert JSON_CMD_HANDLERS["client_report"] is json_cmd_client_report
    # Обязательные поля каталога — те же, без которых разбор отвергает отчёт.
    required = set(spec.required_fields) - {"cmd", "ts_ms"}
    assert required == set(client_report._REQUIRED) | {"xr"}
    assert set(spec.optional_fields) == set(client_report._OPTIONAL) | {"visibility"}


@pytest.mark.asyncio
async def test_dispatcher_routes_client_report_to_the_handler(caplog) -> None:
    server = WSSServer(bridge=NoOpBridge(), pin="123456")
    server._send = AsyncMock()
    server._send_error = AsyncMock()
    session = ClientSession(session_id="session-dispatch")
    session.mark_authenticated("0.1.0", ["webxr"])

    with caplog.at_level(logging.INFO, logger=client_report.__name__):
        await server._on_json_cmd(SimpleNamespace(), session, _payload())

    assert any("client_report session_id=session-dispatch" in record.getMessage() for record in caplog.records)
    server._send_error.assert_not_awaited()


# --- ошибки страницы и входы заново (issue #5672) ---------------------------


def test_errors_and_reconnects_are_optional_integers() -> None:
    report = parse_client_report(_payload(errors=3.0, reconnects=2))

    assert report is not None
    assert report.errors == 3 and isinstance(report.errors, int)
    assert report.reconnects == 2


def test_report_of_an_older_client_has_neither_field() -> None:
    report = parse_client_report(_payload())

    assert report is not None
    assert report.errors is None
    assert report.reconnects is None
    assert "errors=" not in report_line("s-5", report, server_ping_gap_s=0.2)


@pytest.mark.parametrize("name, value", [("errors", -1), ("errors", "3"), ("reconnects", True), ("reconnects", float("nan"))])
def test_bad_error_counters_are_dropped_and_the_report_is_kept(name: str, value) -> None:
    report = parse_client_report(_payload(**{name: value}))

    assert report is not None
    assert getattr(report, name) is None


def test_report_line_ends_with_page_errors_and_reconnects() -> None:
    report = parse_client_report(_payload(errors=0, reconnects=4))
    assert report is not None

    assert report_line("s-6", report, server_ping_gap_s=0.2).endswith(" heap_mb=143 errors=0 reconnects=4")


# --- число программ шейдеров (issue #5805) ------------------------------------


def test_programs_is_an_optional_integer() -> None:
    report = parse_client_report(_payload(programs=24.0))

    assert report is not None
    assert report.programs == 24 and isinstance(report.programs, int)


def test_report_of_an_older_client_has_no_programs() -> None:
    report = parse_client_report(_payload())

    assert report is not None
    assert report.programs is None
    assert "programs=" not in report_line("s-7", report, server_ping_gap_s=0.2)


@pytest.mark.parametrize("value", [-1, "24", True, float("inf"), 100_001])
def test_bad_programs_is_dropped_and_the_report_is_kept(value) -> None:
    report = parse_client_report(_payload(programs=value))

    assert report is not None
    assert report.programs is None


def test_report_line_ends_with_programs() -> None:
    """Число идёт в конце строки: по соседним сводкам сеанса видно, в каком окне оно выросло."""
    report = parse_client_report(_payload(errors=0, reconnects=4, programs=24))
    assert report is not None

    line = report_line("s-8", report, server_ping_gap_s=0.2)
    assert line.endswith(" errors=0 reconnects=4 programs=24")
    assert line.count("programs=") == 1
