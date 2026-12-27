"""Реплика кусками (#5492, #5749): первый кусок звучит, пока движок или сервис готовят остальное.

12.12.2026 на роботе реплика Химеры начинала звучать через 2-8 с: движок считал её целиком. Здесь - сторона буфера:
``core.tts_pieces`` кладёт куски адаптера в ``PcmStream`` и не даёт плееру остаться без кадров посреди реплики.
"""

from __future__ import annotations

import threading
import time
import types

import numpy as np
import pytest

from rob_box_voice.core import tts_pieces
from rob_box_voice.core.tts_stream import PcmStream

ENGINE_RATE = 48000
SR = 16000
STEP = int(tts_pieces.FILL_STEP_S * SR)


def _phrase(seconds: float, level: float = 0.5) -> np.ndarray:
    """Фраза движка: ровный громкий звук в его частоте."""
    return np.full(int(seconds * ENGINE_RATE), level, dtype=np.float32)


class _Node:
    """От ноды буферу нужны частота вывода, пересчёт куска в неё, публикация в топик речи и лог."""

    audio_output_sample_rate = SR

    def __init__(self):
        self.published = []
        self.log = []

    def get_logger(self):
        return types.SimpleNamespace(info=self.log.append)

    def _prepare_audio_for_topic(self, audio, sample_rate):
        assert sample_rate == ENGINE_RATE
        return audio[:: ENGINE_RATE // SR]

    def _publish_audio(self, audio):
        self.published.append(len(audio))


def _until(done, timeout_s: float = 3.0) -> None:
    deadline = time.monotonic() + timeout_s
    while not done():
        assert time.monotonic() < deadline, "не дождался"
        time.sleep(0.005)


def _open(node, pieces, timeout_s: float = 3.0):
    return tts_pieces.open_for_playback(node, pieces, ENGINE_RATE, timeout_s=timeout_s)["audio_np"]


def _producers() -> list:
    return [thread for thread in threading.enumerate() if thread.name == "tts-pieces" and thread.is_alive()]


# -- буфер ---------------------------------------------------------------------------------------------------------


def test_pending_is_what_the_player_has_not_taken_yet():
    stream = PcmStream(SR)
    assert stream.pending_s == 0.0
    stream.put(np.full(SR // 2, 0.5, dtype=np.float32))
    stream.put(np.full(SR // 2, 0.5, dtype=np.float32))
    assert stream.pending_s == pytest.approx(1.0)
    stream.read(SR // 4)
    assert stream.pending_s == pytest.approx(0.75)
    stream.read(SR)
    assert stream.pending_s == 0.0


# -- первый кусок и стыки -------------------------------------------------------------------------------------------


def test_the_first_piece_opens_the_stream_while_the_second_is_still_read():
    second_may_end = threading.Event()

    def pieces():
        yield _phrase(0.4)
        second_may_end.wait(5.0)
        yield _phrase(0.2)

    node = _Node()
    started = time.monotonic()
    result = tts_pieces.open_for_playback(node, pieces(), ENGINE_RATE, timeout_s=3.0)
    stream = result["audio_np"]
    assert time.monotonic() - started < 1.0 and not stream.done
    assert isinstance(stream, PcmStream) and result["stream"] is stream
    assert result["already_published"] and result["sample_rate"] == SR
    assert len(stream) == int(0.4 * SR) and node.published == [int(0.4 * SR)]

    second_may_end.set()
    _until(lambda: stream.done)
    assert stream.error is None and node.published == [int(0.4 * SR), int(0.2 * SR)]


def test_the_speaker_starts_when_there_is_enough_to_play_not_on_the_first_crumb():
    """Химера отдаёт звук с десятых долей секунды: играть начинаем, когда набралось на старт, а короткую реплику - как
    только она кончилась."""
    more = threading.Event()

    def pieces():
        yield _phrase(0.1)
        yield _phrase(0.1)
        more.wait(5.0)
        yield _phrase(0.1)

    node, opened = _Node(), []
    opening = threading.Thread(target=lambda: opened.append(_open(node, pieces())), daemon=True)
    opening.start()
    _until(lambda: len(node.published) == 2)
    time.sleep(0.05)
    assert not opened, "звука ещё меньше порога старта"
    more.set()
    _until(lambda: opened)
    assert len(opened[0]) >= int(tts_pieces.START_AFTER_S * SR)
    short = _open(_Node(), iter([_phrase(0.1)]))
    assert short.done and len(short) == int(0.1 * SR)


def test_pieces_ready_ahead_of_the_speaker_are_joined_without_a_gap():
    """Кусок Химеры может кончаться посреди слова: между готовыми кусками нет ни отсчёта тишины."""
    node = _Node()
    stream = _open(node, iter([_phrase(0.4), _phrase(0.2), _phrase(0.1)]))
    _until(lambda: node.log)
    whole = stream.snapshot()
    assert len(whole) == int(0.7 * SR) and whole.all() and stream.done and stream.error is None
    assert node.published == [int(0.4 * SR), int(0.2 * SR), int(0.1 * SR)]
    assert node.log == ["🧩 [tts_pieces] кусков 3, 0.70 с звука"]


def test_a_late_piece_is_awaited_with_silence_in_the_buffer_so_the_player_never_starves():
    """Синтез отстал от динамика: тишину кладёт буфер (время буфера = время динамика), и об этом сказано в логе."""
    second_may_end = threading.Event()

    def pieces():
        yield _phrase(0.3)
        second_may_end.wait(5.0)
        yield _phrase(0.2)

    node = _Node()
    stream = _open(node, pieces())
    first = len(stream)
    played = [stream.read(first).size]

    def player_keeps_playing() -> bool:
        played.append(stream.read(SR).size)
        return len(stream) - first >= 8 * STEP

    _until(player_keeps_playing)
    assert not stream.done and stream.pending_s <= tts_pieces.FILL_BELOW_S + tts_pieces.FILL_STEP_S + 1e-6
    second_may_end.set()
    _until(lambda: node.log)

    whole = stream.snapshot()
    gap = whole[first:-int(0.2 * SR)]
    assert not gap.any() and whole[-int(0.2 * SR):].all()
    assert len(gap) >= 8 * STEP and len(gap) % STEP == 0
    assert node.log == [f"🧩 [tts_pieces] кусков 2, {len(whole) / SR:.2f} с звука; синтез отставал от динамика: "
                        f"1 раз, тишины {len(gap) / SR:.2f} с"]


# -- отказ, отмена, срок --------------------------------------------------------------------------------------------


class _EngineError(RuntimeError):
    def __init__(self, reason):
        super().__init__(reason)
        self.reason = reason


def test_engine_failure_before_the_first_sound_is_raised_as_the_engine_reported_it():
    """Нода по ``reason`` решает, помечать ли провайдера мёртвым: исключение то же самое, не пересказ."""
    error = _EngineError("nothing_to_say")

    def pieces():
        raise error
        yield  # pragma: no cover - делает функцию генератором

    with pytest.raises(_EngineError) as failure:
        _open(_Node(), pieces())
    assert failure.value is error


def test_engine_failure_after_the_first_piece_breaks_the_line_and_says_why():
    def pieces():
        yield _phrase(0.3)
        raise _EngineError("engine_failed")

    stream = _open(_Node(), pieces())
    _until(lambda: stream.done)
    assert stream.error == "_EngineError: engine_failed" and len(stream) == int(0.3 * SR)


def test_no_first_piece_in_time_is_a_timeout_not_a_silent_wait():
    release = threading.Event()

    def pieces():
        release.wait(5.0)
        yield _phrase(0.3)

    with pytest.raises(TimeoutError):
        _open(_Node(), pieces(), timeout_s=0.05)
    release.set()
    _until(lambda: not _producers())


def test_a_cancelled_line_stops_the_engine_and_asks_it_for_nothing_more():
    """Барж-ин: следующих кусков не просят, в буфер ничего не кладут, а генератор закрывают - движок останавливается."""
    asked, closed = [], []
    second_may_end = threading.Event()

    def pieces():
        try:
            for index in range(3):
                asked.append(index)
                if index == 1:
                    second_may_end.wait(5.0)
                yield _phrase(0.3)
        finally:
            closed.append(True)

    node = _Node()
    stream = _open(node, pieces())
    _until(lambda: asked == [0, 1])
    stream.cancel()
    _until(lambda: not _producers())
    assert not closed  # кусок ещё читают: закрыть генератор можно только после него
    second_may_end.set()
    _until(lambda: closed)
    assert asked == [0, 1] and node.published == [int(0.3 * SR)] and len(stream) == int(0.3 * SR)


def test_an_engine_that_gives_no_piece_at_all_is_an_error_not_an_empty_line():
    with pytest.raises(RuntimeError, match="ни одного куска"):
        tts_pieces.open_for_playback(types.SimpleNamespace(audio_output_sample_rate=SR), iter(()), ENGINE_RATE,
                                     timeout_s=3.0)
