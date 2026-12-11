"""test_tracing.py — Unit tests for ``rob_box_voice.observability.tracing`` (issue #1234).

Проверяем три контракта модуля (аналог test_observability.py для этапа 2):

1. **Optional dep** — без opentelemetry-пакетов все функции — no-op,
   ``init_tracing`` возвращает ``False``, ``start_span``/``start_span_handle``
   отдают объекты с совместимым интерфейсом (``set_attribute``/``close``).
2. **Идемпотентность** — повторный ``init_tracing`` не падает и не
   переинициализирует (с opentelemetry — возвращает ``True``).
3. **Span-хелперы** — с доступным OTel создают реальный span (проверяем
   через ``is_recording``/атрибуты); без OTel — no-op span.
4. **Итог в журнале узла** (#5413) — ``init_tracing_logged`` пишет логгером узла
   и «включены», и «нет» с причиной; узлы зовут именно её.

Pure Python — no ROS, no rclpy. ``opentelemetry`` не обязателен: если пакет
установлен, дополнительные тесты проходят; если нет — проверяется только
no-op поведение (юнит-тесты в CI без OTel не ломаются).

Run with::

    python3 -m pytest src/rob_box_voice/test/unit/core/test_tracing.py
"""

from __future__ import annotations

import re
import types
from pathlib import Path

import pytest

from rob_box_voice.observability import (
    get_otlp_endpoint,
    init_tracing,
    init_tracing_logged,
    is_tracing_enabled,
    start_span,
    start_span_handle,
    tracing,
    tracing_refusal,
)

PACKAGE_DIR = Path(tracing.__file__).resolve().parent.parent


class TestNoopBehaviour:
    """Контракт «optional dep»: без opentelemetry всё — no-op."""

    def test_init_tracing_disabled_returns_false(self):
        if is_tracing_enabled():
            pytest.skip("opentelemetry installed — no-op path not exercised")
        assert init_tracing("test_service") is False

    def test_start_span_noop(self):
        if is_tracing_enabled():
            pytest.skip("opentelemetry installed — no-op path not exercised")
        with start_span("test.span", {"provider": "deepseek"}) as span:
            span.set_attribute("duration_s", 1.0)
        # Не падает; после with объект no-op.
        assert span is not None

    def test_start_span_handle_noop(self):
        if is_tracing_enabled():
            pytest.skip("opentelemetry installed — no-op path not exercised")
        span = start_span_handle("test.span_handle", {"provider": "minimax"})
        span.set_attribute("voice", "male-qn-qingse")
        span.close()
        # Повторный close не падает.
        span.close()


@pytest.mark.skipif(
    not is_tracing_enabled(),
    reason="opentelemetry not installed — tracing tests skipped",
)
class TestTracingWithOtel:
    """Контракт «идемпотентность + span-хелперы» — только с OTel."""

    def test_init_tracing_idempotent(self):
        assert init_tracing("test_service") is True
        assert init_tracing("test_service_again") is True

    def test_start_span_records_attributes(self):
        from opentelemetry import trace as otel_trace

        with start_span("test.custom_span", {"provider": "deepseek"}) as span:
            assert span.is_recording()
            span.set_attribute("fallback", True)
            span.set_attribute("duration_s", 0.5)
            # Текущий span должен быть именно нашим (start_as_current_span).
            current = otel_trace.get_current_span()
            assert current is span

    def test_start_span_handle_close(self):
        span = start_span_handle("test.handle_span", {"provider": "minimax"})
        span.set_attribute("voice", "male-qn-qingse")
        span.close()
        # После close повторные set_attribute — no-op (не падает).
        span.set_attribute("voice", "female-chengshu")


class _Journal:
    """Логгер узла ROS для теста: помнит строки по уровням."""

    def __init__(self) -> None:
        self.rows: list = []

    def info(self, message: str) -> None:
        self.rows.append(("info", message))

    def warning(self, message: str) -> None:
        self.rows.append(("warning", message))


class TestTracingStatusInNodeJournal:
    """#5413: включены ли трассы, видно по журналу узла — модуль через ``logging`` до него не дописывается."""

    def test_one_line_whatever_the_environment(self):
        """В любом окружении (с пакетами и без) — ровно одна строка, уровень по исходу, причина отказа в строке."""
        journal = _Journal()
        started = init_tracing_logged("probe_node", journal)
        assert len(journal.rows) == 1
        level, line = journal.rows[0]
        assert "service=probe_node" in line
        if started:
            assert level == "info" and "трассы включены" in line and get_otlp_endpoint() in line
            assert tracing_refusal() == ""
        else:
            assert level == "warning" and "трасс нет" in line
            assert tracing_refusal() and tracing_refusal() in line

    def test_missing_packages_are_named_with_the_import_error(self, monkeypatch):
        """Случай робота 27.11–11.12: пакетов в образе нет. Строка WARNING называет причину импорта."""
        reason = "ModuleNotFoundError(\"No module named 'opentelemetry'\")"
        monkeypatch.setattr(tracing, "_OTEL_AVAILABLE", False)
        monkeypatch.setattr(tracing, "_IMPORT_ERROR", reason)
        journal = _Journal()
        assert init_tracing_logged("stt_node", journal) is False
        assert journal.rows == [
            ("warning", f"OpenTelemetry: трасс нет, service=stt_node: пакеты opentelemetry не импортируются: {reason}")
        ]

    def test_provider_failure_is_named_with_its_exception(self, monkeypatch):
        def broken(*_args, **_kwargs):
            raise RuntimeError("нет экспортёра")

        monkeypatch.setattr(tracing, "_OTEL_AVAILABLE", True)
        monkeypatch.setattr(tracing, "_TRACING_INITIALIZED", False)
        monkeypatch.setattr(tracing, "_INIT_ERROR", "")
        monkeypatch.setattr(tracing, "Resource", types.SimpleNamespace(create=broken))
        journal = _Journal()
        assert init_tracing_logged("tts_node", journal) is False
        assert journal.rows == [
            (
                "warning",
                "OpenTelemetry: трасс нет, service=tts_node: провайдер не поднялся: RuntimeError('нет экспортёра')",
            )
        ]
        assert tracing._TRACING_INITIALIZED is False

    def test_success_names_the_service_and_the_endpoint(self, monkeypatch):
        monkeypatch.setattr(tracing, "_OTEL_AVAILABLE", True)
        monkeypatch.setattr(tracing, "_TRACING_INITIALIZED", True)  # провайдер уже поднят в этом процессе
        monkeypatch.setattr(tracing, "_INIT_ERROR", "")
        monkeypatch.setenv("OTEL_EXPORTER_OTLP_ENDPOINT", "http://collector.example:4317")
        journal = _Journal()
        assert init_tracing_logged("tts_node", journal) is True
        assert journal.rows == [
            ("info", "OpenTelemetry: трассы включены, service=tts_node, otlp=http://collector.example:4317")
        ]
        assert tracing_refusal() == ""

    @pytest.mark.parametrize("module_file, service", [("stt_node.py", "stt_node"), ("tts_node.py", "tts_node")])
    def test_nodes_report_through_their_own_logger(self, module_file, service):
        """Узел зовёт ``init_tracing_logged`` со своим логгером; голого ``init_tracing`` в узлах нет."""
        source = (PACKAGE_DIR / module_file).read_text(encoding="utf-8")
        assert f'init_tracing_logged("{service}", self.get_logger())' in source
        assert not re.search(r"^\s*init_tracing\(", source, re.MULTILINE)


def test_get_otlp_endpoint_default() -> None:
    """Default endpoint — otel-collector на мониторинг-машине (issue #1234)."""
    import os

    prev = os.environ.get("OTEL_EXPORTER_OTLP_ENDPOINT")
    try:
        os.environ.pop("OTEL_EXPORTER_OTLP_ENDPOINT", None)
        assert get_otlp_endpoint() == "http://192.168.2.122:4317"
    finally:
        if prev is not None:
            os.environ["OTEL_EXPORTER_OTLP_ENDPOINT"] = prev
