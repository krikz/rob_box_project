"""#6747 — поток MiniMax, вставший посреди реплики, не держит динамик в тишине без конца.

Робот, 21.12.2026 14:49:39Z: реплика ``e0f77679`` дала 0,86 с звука, потом поток через прокси роутера «капал» с паузами
короче срока чтения httpx и не рвался - ``тишина 78044 мс посреди реплики``, а готовый ответ личности ждал за ней в
очереди. Теперь при пустом буфере и без новых кадров дольше ``STALL_WAIT_S`` реплика закрывается ``minimax_stream_broken``.
"""

from __future__ import annotations

import time
from unittest.mock import MagicMock

import numpy as np
from rob_box_llm.errors import TTSTimeoutError

from rob_box_voice.core import tts_stream
from rob_box_voice.core.tts_stream import PcmStream, StallWatch

SR = 16000


def _speech(seconds: float) -> np.ndarray:
    audio = np.full(int(seconds * SR), 0.2, dtype=np.float32)
    audio[0] = 0.5
    return audio


class _Clock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


def _drained(seconds: float = 1.0) -> PcmStream:
    """Поток с первым звуком, весь уже сыгранный: буфер пуст, конца потока нет."""
    stream = PcmStream(SR)
    stream.put(_speech(seconds))
    stream.read(int(seconds * SR))
    return stream


# -- сторож ---------------------------------------------------------------------------------------------------------


def test_empty_buffer_without_new_frames_is_a_stall_after_the_limit():
    clock, stream = _Clock(), _drained()
    watch = StallWatch(stream, 5.0, clock)
    clock.now += 4.9
    assert not watch.stalled()
    clock.now += 0.2
    assert watch.stalled() and abs(watch.stalled_s - 5.1) < 1e-9


def test_new_frames_restart_the_count():
    clock, stream = _Clock(), _drained()
    watch = StallWatch(stream, 5.0, clock)
    clock.now += 4.0
    stream.put(_speech(0.1))
    stream.read(SR)
    assert not watch.stalled()
    clock.now += 4.0
    assert not watch.stalled(), "отсчёт идёт от последнего куска, а не от начала реплики"


def test_sound_still_in_the_buffer_is_not_a_stall():
    clock, stream = _Clock(), PcmStream(SR)
    stream.put(_speech(30.0))
    watch = StallWatch(stream, 5.0, clock)
    clock.now += 20.0
    assert not watch.stalled(), "динамик ещё играет пришедшее - ждать новых кусков законно"


def test_finished_stream_is_not_a_stall():
    clock, stream = _Clock(), _drained()
    stream.finish()
    watch = StallWatch(stream, 5.0, clock)
    clock.now += 60.0
    assert not watch.stalled()


def test_zero_limit_waits_as_before():
    clock, stream = _Clock(), _drained()
    watch = StallWatch(stream, 0.0, clock)
    clock.now += 600.0
    assert not watch.stalled()


# -- play_local -----------------------------------------------------------------------------------------------------


class _Owner:
    def __init__(self, cancelled: bool = False) -> None:
        self.cancelled = cancelled

    def started(self, *_args) -> bool:
        return True

    def streamed(self, *_args) -> None:
        return None

    def is_cancelled(self, _speech_id) -> bool:
        return self.cancelled


def _node(stall_s: float) -> MagicMock:
    node = MagicMock()
    node.minimax_stall_s = stall_s
    node.stop_requested = False
    return node


def _player(stream: PcmStream, sample_rate: int, *, gain: float, poll, should_stop):
    """Как ``play_stream``: забирает всё пришедшее, дальше крутит ``poll``/``should_stop`` до конца или обрыва."""
    stream.read(10 * SR)
    for _ in range(300):
        poll()
        if should_stop():
            return "stopped", 1600
        if stream.done:
            return "done", 0
        time.sleep(0.01)
    return "done", 0


def test_stalled_stream_ends_the_reply_as_broken_and_frees_the_queue():
    stream, node = PcmStream(SR), _node(0.05)
    stream.put(_speech(0.86))  # первый звук - и больше ничего, конца потока тоже нет
    started = time.monotonic()
    outcome, duration_s = tts_stream.play_local(node, stream, "e0f77679-aaaa", 1.0, _Owner(), _player)
    assert time.monotonic() - started < 2.0, "динамик не ждёт 78 с - обрыв через срок паузы"
    assert outcome == tts_stream.BROKEN and duration_s == 0.86
    assert stream.cancelled, "продюсер потока остановлен"
    warning = node.get_logger().warning.call_args.args[0]
    assert "[#6747]" in warning and "e0f77679" in warning and "обрываю" in warning


def test_stalled_stream_rests_minimax_so_the_next_reply_goes_to_the_spare_provider():
    """Фраза об обрыве и ответ, ждавший в очереди, не должны идти в тот же застой: отказ класса «таймаут»."""
    stream, node = PcmStream(SR), _node(0.05)
    stream.put(_speech(0.86))
    tts_stream.play_local(node, stream, "e0f77679-aaaa", 1.0, _Owner(), _player)
    node._mark_provider_dead.assert_called_once()
    name, error = node._mark_provider_dead.call_args.args
    assert name == "minimax"
    assert isinstance(error, tts_stream.StreamStalled) and isinstance(error, TTSTimeoutError)
    assert "посреди реплики" in str(error)


def test_node_without_failure_marks_still_ends_the_stalled_reply():
    stream, node = PcmStream(SR), _node(0.05)
    node._mark_provider_dead = None
    stream.put(_speech(0.86))
    outcome, _ = tts_stream.play_local(node, stream, "sid-bare", 1.0, _Owner(), _player)
    assert outcome == tts_stream.BROKEN


def test_stream_that_finishes_plays_out_as_before():
    stream, node = PcmStream(SR), _node(0.05)
    stream.put(_speech(1.0))
    stream.finish()
    outcome, _ = tts_stream.play_local(node, stream, "sid-ok", 1.0, _Owner(), _player)
    assert outcome == "done"
    assert not any("[#6747]" in str(call.args[0]) for call in node.get_logger().warning.call_args_list)
    node._mark_provider_dead.assert_not_called()


def test_cancelled_reply_is_a_stop_not_a_broken_stream():
    stream, node = PcmStream(SR), _node(0.05)
    stream.put(_speech(1.0))
    outcome, _ = tts_stream.play_local(node, stream, "sid-stop", 1.0, _Owner(cancelled=True), _player)
    assert outcome == "stopped"
