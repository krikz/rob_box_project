"""Отчёт клиента об отрисовке и связи: ``JSON_CMD{cmd: "client_report"}`` (issues #5539, #5579).

Сервер не видит того, что видно только из шлема: сколько длится кадр, были ли заливки текстур посреди отрисовки
(причина ряби в левом глазу, #5539) и на сколько опаздывал таймер ping в главном потоке клиента (#5579: сторож
сеанса рвёт соединение после 0,6 с тишины — молчал клиент или ping задержала сеть?). Клиент присылает сводку за
окно раз в десять секунд, сервер пишет её одной строкой в журнал узла — её читают с машины, где работает консоль,
не снимая шлема и не подключая его кабелем.

Роботу отчёт не уходит, сторожей не кормит, ответа на него нет. Поля — в каталоге протокола
(``rob_box_core.bridge_protocol``, команда ``client_report``).
"""

from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass
from typing import Any, Mapping, Optional

from .session import ClientSession

log = logging.getLogger(__name__)

# Чаще этого отчёты от одного сеанса не принимаются: клиент шлёт раз в десять секунд, а сбойный не должен
# заливать журнал. Лишние отбрасываются молча.
REPORT_MIN_INTERVAL_S: float = 5.0

# Обязательные числа и их верхние границы: значение вне границ — отчёт не по каталогу, в журнал он не идёт.
_REQUIRED: Mapping[str, float] = {
    "window_ms": 600_000.0,
    "frames": 1_000_000.0,
    "frame_p50_ms": 600_000.0,
    "frame_p95_ms": 600_000.0,
    "frame_max_ms": 600_000.0,
    "long_frames": 1_000_000.0,
    "stray_frames": 1_000_000.0,
    "render_p50_ms": 600_000.0,
    "render_p95_ms": 600_000.0,
    "render_max_ms": 600_000.0,
    "uploads": 10_000_000.0,
    "late_uploads": 10_000_000.0,
    "upload_bytes": 1e13,
    "worst_upload_bytes": 1e10,
    "ping_gap_max_ms": 600_000.0,
}
# Необязательные: чего клиент не знает (нет сеанса XR, браузер не отдаёт размер кучи) — того в отчёте нет.
_OPTIONAL: Mapping[str, float] = {
    "rtt_p50_ms": 600_000.0,
    "rtt_max_ms": 600_000.0,
    "xr_rate_hz": 1_000.0,
    "foveation": 1.0,
    "fb_width": 100_000.0,
    "fb_height": 100_000.0,
    "heap_mb": 1_000_000.0,
    # Ошибки страницы за окно и входы заново с её загрузки (issue #5672). Старый клиент их не шлёт.
    "errors": 1_000_000.0,
    "reconnects": 1_000_000.0,
    # Программ шейдеров у рендерера к концу окна (issue #5805). Старый клиент не шлёт.
    "programs": 100_000.0,
}
_INTEGERS = frozenset(
    {
        "window_ms",
        "frames",
        "long_frames",
        "stray_frames",
        "uploads",
        "late_uploads",
        "upload_bytes",
        "worst_upload_bytes",
        "fb_width",
        "fb_height",
        "errors",
        "reconnects",
        "programs",
    }
)
# ``XRSession.visibilityState``: шлем показывает сцену, показывает её под системным меню или не показывает.
_VISIBILITY = ("visible", "visible-blurred", "hidden")


@dataclass(frozen=True)
class ClientReport:
    """Сводка клиента за окно. Времена — миллисекунды, объёмы — байты."""

    xr: bool
    window_ms: int
    frames: int
    frame_p50_ms: float
    frame_p95_ms: float
    frame_max_ms: float
    long_frames: int
    stray_frames: int
    render_p50_ms: float
    render_p95_ms: float
    render_max_ms: float
    uploads: int
    late_uploads: int
    upload_bytes: int
    worst_upload_bytes: int
    ping_gap_max_ms: float
    rtt_p50_ms: Optional[float] = None
    rtt_max_ms: Optional[float] = None
    xr_rate_hz: Optional[float] = None
    foveation: Optional[float] = None
    fb_width: Optional[int] = None
    fb_height: Optional[int] = None
    heap_mb: Optional[float] = None
    visibility: Optional[str] = None
    errors: Optional[int] = None
    reconnects: Optional[int] = None
    programs: Optional[int] = None


def _bounded(value: Any, upper: float) -> Optional[float]:
    """Число от 0 до ``upper`` или ``None``: ``bool``, строка, NaN и бесконечность числом не считаются."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    if not math.isfinite(number) or number < 0.0 or number > upper:
        return None
    return number


def _typed(name: str, number: float) -> float | int:
    return int(number) if name in _INTEGERS else number


def parse_client_report(payload: Mapping[str, Any]) -> Optional[ClientReport]:
    """Разобрать ``client_report``. ``None`` — обязательного поля нет или оно вне границ."""
    if not isinstance(payload.get("xr"), bool):
        return None
    values: dict[str, Any] = {"xr": payload["xr"]}
    for name, upper in _REQUIRED.items():
        number = _bounded(payload.get(name), upper)
        if number is None:
            return None
        values[name] = _typed(name, number)
    for name, upper in _OPTIONAL.items():
        number = _bounded(payload.get(name), upper)
        if number is not None:
            values[name] = _typed(name, number)
    if payload.get("visibility") in _VISIBILITY:
        values["visibility"] = payload["visibility"]
    return ClientReport(**values)


def _optional_parts(report: ClientReport) -> list[str]:
    parts: list[str] = []
    if report.rtt_p50_ms is not None and report.rtt_max_ms is not None:
        parts.append(f"rtt_ms={report.rtt_p50_ms:.0f}/{report.rtt_max_ms:.0f}")
    if report.xr_rate_hz is not None:
        parts.append(f"xr_rate={report.xr_rate_hz:.0f}")
    if report.foveation is not None:
        parts.append(f"foveation={report.foveation:.2f}")
    if report.fb_width is not None and report.fb_height is not None:
        parts.append(f"fb={report.fb_width}x{report.fb_height}")
    if report.visibility is not None:
        parts.append(f"visibility={report.visibility}")
    if report.heap_mb is not None:
        parts.append(f"heap_mb={report.heap_mb:.0f}")
    if report.errors is not None:
        parts.append(f"errors={report.errors}")
    if report.reconnects is not None:
        parts.append(f"reconnects={report.reconnects}")
    if report.programs is not None:
        parts.append(f"programs={report.programs}")
    return parts


def report_line(session_id: str, report: ClientReport, server_ping_gap_s: float) -> str:
    """Отчёт одной строкой журнала.

    ``frame_ms`` и ``render_ms`` — медиана/95-й процентиль/худшее за окно: промежуток между кадрами и время
    ``renderer.render()``. ``long`` — кадров, пришедших позже полутора периодов. ``stray`` — вызовов отрисовки в
    сеансе XR вне кадра XR (должно быть 0: второй цикл рисует в буфер шлема не вовремя). ``late`` — заливок текстур
    посреди отрисовки (должно быть 0, #5539). ``ping_timer_gap`` — самая долгая пауза таймера ping по часам
    клиента, ``server_ping_gap`` — самая долгая тишина между ping по часам сервера за то же время (#5579).
    ``errors`` — ошибок страницы за окно (должно быть 0; сами ошибки — в строках ``client_journal``),
    ``reconnects`` — входов заново с загрузки страницы (#5672). ``programs`` — сколько программ шейдеров собрано у
    рендерера к концу окна: после первых секунд сеанса число должно стоять; выросло — программа собиралась посреди
    сеанса, в кадре (#5805), и ``frame_ms`` того же окна покажет, во что это обошлось.
    """
    window_s = report.window_ms / 1000.0
    fps = report.frames / window_s if window_s > 0.0 else 0.0
    parts = [
        f"client_report session_id={session_id}",
        f"xr={int(report.xr)}",
        f"window={window_s:.1f}s",
        f"frames={report.frames}",
        f"fps={fps:.1f}",
        f"frame_ms={report.frame_p50_ms:.1f}/{report.frame_p95_ms:.1f}/{report.frame_max_ms:.1f}",
        f"long={report.long_frames}",
        f"stray={report.stray_frames}",
        f"render_ms={report.render_p50_ms:.1f}/{report.render_p95_ms:.1f}/{report.render_max_ms:.1f}",
        f"uploads={report.uploads}",
        f"late={report.late_uploads}",
        f"upload_mb={report.upload_bytes / 1e6:.1f}",
        f"worst_mb={report.worst_upload_bytes / 1e6:.1f}",
        f"ping_timer_gap={report.ping_gap_max_ms:.0f}ms",
        f"server_ping_gap={server_ping_gap_s * 1000.0:.0f}ms",
    ]
    return " ".join(parts + _optional_parts(report))


async def json_cmd_client_report(server: Any, ws: Any, session: ClientSession, payload: Mapping[str, Any]) -> None:
    """Обработчик ``JSON_CMD{cmd: "client_report"}``: строка в журнал, не чаще ``REPORT_MIN_INTERVAL_S`` на сеанс."""
    now = time.monotonic()
    last = session.last_report_monotonic
    if last is not None and now - last < REPORT_MIN_INTERVAL_S:
        return
    session.last_report_monotonic = now
    report = parse_client_report(payload)
    if report is None:
        log.warning("quest: client_report rejected session_id=%s — поля не по каталогу протокола", session.session_id)
        return
    log.info("quest: %s", report_line(session.session_id, report, session.take_report_ping_gap()))
