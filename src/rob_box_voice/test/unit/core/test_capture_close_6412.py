"""#6412: зависший поток захвата закрывается с ограничением по времени; не закрылся — узел выходит.

19.12.2026 ReSpeaker завис на уровне USB, и ``stream.stop_stream()`` не вернулся: сторож #2701 написал «Переоткрываю
поток» и встал вместе с узлом на 16 минут — ни повтора, ни ошибки, робот не слышал. Узлы голоса запущены с
``respawn=True``: вышедший узел launch поднимает заново.
"""

from __future__ import annotations

import importlib.util
import threading
from pathlib import Path
from unittest.mock import MagicMock

import pytest

# Модуль чистый (ни ROS, ни PortAudio): грузим файлом, не трогая ``rob_box_voice/__init__`` и подмены conftest.
_PATH = Path(__file__).resolve().parents[3] / "rob_box_voice" / "core" / "capture_close.py"
_SPEC = importlib.util.spec_from_file_location("capture_close_6412", _PATH)
capture_close = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(capture_close)


class _Stream:
    """Поток PortAudio: ``hang`` — ``stop_stream`` не возвращается, пока не отпустят; ``error`` — закрытие падает."""

    def __init__(self, hang: bool = False, error: Exception | None = None) -> None:
        self.calls: list = []
        self.released = threading.Event()
        self._hang, self._error = hang, error

    def stop_stream(self) -> None:
        self.calls.append("stop_stream")
        if self._hang:
            self.released.wait(10)
        if self._error is not None:
            raise self._error

    def close(self) -> None:
        self.calls.append("close")


@pytest.fixture
def exits():
    return []


def _close(stream, log, exits, timeout_s=1.0):
    capture_close.close_or_exit(stream, log, timeout_s=timeout_s, exit_process=exits.append)


def test_live_stream_is_stopped_and_closed_and_the_node_stays(exits):
    stream, log = _Stream(), MagicMock()
    _close(stream, log, exits)
    assert stream.calls == ["stop_stream", "close"]
    assert exits == []
    log.error.assert_not_called()
    log.warning.assert_not_called()


def test_stream_that_never_returns_from_stop_makes_the_node_exit(exits):
    stream, log = _Stream(hang=True), MagicMock()
    try:
        _close(stream, log, exits, timeout_s=0.05)
        assert exits == [capture_close.EXIT_CODE]
        said = log.error.call_args.args[0]
        assert "не закрылся" in said and "launch поднимет узел заново" in said
        assert stream.calls == ["stop_stream"], "close() зависшего потока не дождались"
    finally:
        stream.released.set()


def test_close_error_is_a_warning_and_reopening_goes_on(exits):
    stream, log = _Stream(error=OSError("Stream not open")), MagicMock()
    _close(stream, log, exits)
    assert exits == []
    assert "Не удалось корректно закрыть зависший поток" in log.warning.call_args.args[0]
    assert "Stream not open" in log.warning.call_args.args[0]
    log.error.assert_not_called()


def test_no_stream_means_nothing_to_close(exits):
    log = MagicMock()
    _close(None, log, exits)
    assert exits == [] and not log.method_calls


def test_close_within_reports_whether_it_finished_and_why_it_failed():
    assert capture_close.close_within(_Stream(), 1.0) == (True, None)
    error = OSError("boom")
    assert capture_close.close_within(_Stream(error=error), 1.0) == (True, error)
    hung = _Stream(hang=True)
    try:
        assert capture_close.close_within(hung, 0.05) == (False, None)
    finally:
        hung.released.set()


def test_the_exit_code_tells_launch_logs_what_happened():
    assert capture_close.EXIT_CODE == 75 and capture_close.CLOSE_TIMEOUT_S >= 1.0
