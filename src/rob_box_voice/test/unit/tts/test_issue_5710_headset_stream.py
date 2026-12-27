"""#5710 — реплика ТАРС в шлем по мере синтеза: первый кусок уходит, пока поток ещё идёт.

Робот, 13.12.2026: от запроса до первого звука в шлеме 10-16 с, из них 6-12 с - синтез реплики целиком. Поток
MiniMax отдаёт первый звук через секунду; здесь проверяется, что куски режутся и уходят оператору по мере прихода.
"""

from __future__ import annotations

import threading
import time
import types
from unittest.mock import MagicMock

import numpy as np
import pytest

from rob_box_voice.core import headset_audio, tts_stream
from rob_box_voice.core.tts_stream import PcmStream

SR = 16000


def _speech(seconds: float, seed: int = 7) -> np.ndarray:
    """Громкий шум с тихими провалами каждые 0,4 с - как речь с паузами; с первого отсчёта громко."""
    rng = np.random.default_rng(seed)
    audio = (rng.standard_normal(int(seconds * SR)) * 0.2).astype(np.float32)
    for start in range(int(0.3 * SR), len(audio), int(0.4 * SR)):
        audio[start:start + int(0.05 * SR)] *= 0.01
    audio[0] = 0.5
    return audio


class _Node:
    """Нода, которая запоминает куски, ушедшие в шлем."""

    def __init__(self) -> None:
        self.sent = []
        self.logger = MagicMock()

    def get_logger(self):
        return self.logger

    def _publish_headset_audio(self, audio, sample_rate=None, *, request_id=None):
        self.sent.append((np.array(audio, copy=True), sample_rate, request_id, time.monotonic()))

    def audio(self) -> np.ndarray:
        return np.concatenate([piece for piece, *_ in self.sent]) if self.sent else np.zeros(0, dtype=np.float32)


@pytest.fixture(autouse=True)
def _no_pauses(monkeypatch):
    """Темп проверяется отдельно, с часами проверки; остальные проверки не спят."""
    monkeypatch.setattr(headset_audio, "_sleep", lambda seconds: None)


# -- рез по мере прихода ----------------------------------------------------------------------------------------


@pytest.mark.parametrize("chunk_s", [0.05, 0.35, 0.8, 1.3, 2.5, 9.0])
def test_cutter_gives_the_same_pieces_as_the_whole_reply(chunk_s):
    audio = _speech(7.3)
    whole = headset_audio.split_at_pauses(audio, SR)
    cutter, pieces = headset_audio.PieceCutter(SR), []
    step = int(chunk_s * SR)
    for start in range(0, len(audio), step):
        pieces += cutter.feed(audio[start:start + step])
    pieces += cutter.flush()
    assert [len(piece) for piece in pieces] == [len(piece) for piece in whole]
    assert np.array_equal(np.concatenate(pieces), audio)
    assert all(len(piece) * headset_audio.BYTES_PER_SAMPLE <= headset_audio.PIECE_MAX_BYTES for piece in pieces)


def test_cutter_holds_a_short_reply_until_the_end():
    cutter = headset_audio.PieceCutter(SR)
    assert cutter.feed(_speech(1.0)) == []
    (piece,) = cutter.flush()
    assert len(piece) == SR and cutter.flush() == []


# -- выдача потока ---------------------------------------------------------------------------------------------------


def test_first_piece_leaves_while_the_stream_is_still_going():
    """Главное: оператор слышит начало, пока синтез не кончился."""
    audio = _speech(6.0)
    stream, node = PcmStream(SR), _Node()
    stream.put(audio[:2 * SR])  # 2 с пришло, поток не кончился
    result = {}
    worker = threading.Thread(target=lambda: result.update(audio=headset_audio.publish_stream(node, stream, "sid-1")))
    worker.start()
    deadline = time.monotonic() + 5.0
    while not node.sent and time.monotonic() < deadline:
        time.sleep(0.01)
    assert len(node.sent) == 1 and not stream.done, "первый кусок ушёл до конца потока"
    stream.put(audio[2 * SR:])
    stream.finish()
    worker.join(timeout=5.0)
    assert not worker.is_alive()
    assert np.array_equal(node.audio(), audio) and np.array_equal(result["audio"], audio)
    assert [len(piece) for piece, *_ in node.sent] == [len(piece) for piece in headset_audio.split_at_pauses(audio, SR)]
    assert all(rate == SR and request_id == "sid-1" for _, rate, request_id, _ in node.sent)


def test_pieces_are_not_faster_than_the_pace():
    audio = _speech(6.0)
    stream, node = PcmStream(SR), _Node()
    stream.put(audio)
    stream.finish()
    now, slept = [100.0], []

    def sleep(seconds):
        slept.append(seconds)
        now[0] += seconds

    headset_audio.publish_stream(node, stream, "sid-1", clock=lambda: now[0], sleep=sleep)
    lengths = [len(piece) / SR for piece, *_ in node.sent]
    assert len(lengths) >= 3
    assert slept == pytest.approx([length / headset_audio.PACE for length in lengths[:-1]])


def test_cancelled_reply_stops_the_pieces_and_the_stream(monkeypatch):
    audio = _speech(6.0)
    stream, node = PcmStream(SR), _Node()
    stream.put(audio)
    stream.finish()
    monkeypatch.setattr(headset_audio, "_cancelled", lambda _node, _speech_id: len(node.sent) >= 1)
    heard = headset_audio.publish_stream(node, stream, "sid-1")
    assert len(node.sent) == 1, "после отмены куски не уходят"
    assert stream.cancelled
    assert np.array_equal(heard, audio), "возвращается весь пришедший звук: длительность реплики считается по нему"
    assert "отменена" in node.logger.info.call_args.args[0]


def test_stream_cancelled_from_outside_ends_the_delivery():
    stream, node = PcmStream(SR), _Node()
    stream.put(_speech(1.0))
    threading.Timer(0.05, stream.cancel).start()
    started = time.monotonic()
    headset_audio.publish_stream(node, stream, "sid-1", stall_s=5.0)
    assert time.monotonic() - started < 2.0 and node.sent == []


def test_broken_stream_delivers_what_came_and_warns():
    audio = _speech(3.0)
    stream, node = PcmStream(SR), _Node()
    stream.put(audio)
    stream.finish(tts_stream.BROKEN)
    heard = headset_audio.publish_stream(node, stream, "sid-1")
    assert np.array_equal(node.audio(), audio) and np.array_equal(heard, audio)
    warning = node.logger.warning.call_args.args[0]
    assert tts_stream.BROKEN in warning and "3.0 с звука" in warning


def test_stalled_stream_delivers_what_came_and_gives_up():
    audio = _speech(1.0)
    stream, node = PcmStream(SR), _Node()
    stream.put(audio)  # больше ничего не придёт, конца потока тоже нет
    started = time.monotonic()
    headset_audio.publish_stream(node, stream, "sid-1", stall_s=0.05)
    assert time.monotonic() - started < 2.0
    assert np.array_equal(node.audio(), audio), "пришедший звук оператор услышит"
    assert stream.cancelled, "поток брошен: синтез впустую не идёт"
    assert "звук перестал приходить" in node.logger.warning.call_args.args[0]


def test_log_line_keeps_the_piece_count_and_adds_time_to_first_piece():
    stream, node = PcmStream(SR), _Node()
    stream.put(_speech(4.0))
    stream.finish()
    now = [50.0]
    headset_audio.publish_stream(node, stream, "d99409c6-aaaa", started=48.8, clock=lambda: now[0],
                                 sleep=lambda seconds: now.__setitem__(0, now[0] + seconds))
    line = node.logger.info.call_args.args[0]
    assert line.startswith("🎧 [headset_audio] реплика d99409c6: 3 кусков потоком, 4.0 с звука, первый кусок через 1.2 с")
    assert not node.logger.warning.called


def test_two_replies_do_not_interleave():
    first, second, node = PcmStream(SR), PcmStream(SR), _Node()
    first.put(_speech(2.0, seed=1))
    second.put(_speech(2.0, seed=2))
    second.finish()
    one = threading.Thread(target=headset_audio.publish_stream, args=(node, first, "first"))
    one.start()
    while not node.sent:
        time.sleep(0.01)
    two = threading.Thread(target=headset_audio.publish_stream, args=(node, second, "second"))
    two.start()
    time.sleep(0.1)
    assert {request_id for _, _, request_id, _ in node.sent} == {"first"}, "вторая реплика ждёт конца первой"
    first.put(_speech(1.0, seed=3))
    first.finish()
    one.join(timeout=5.0)
    two.join(timeout=5.0)
    order = [request_id for _, _, request_id, _ in node.sent]
    assert order == sorted(order, key=lambda name: name != "first")


# -- PcmStream.wait_more и решение «потоком ли» ----------------------------------------------------------


def test_wait_more_wakes_on_a_new_piece_the_end_and_a_cancel():
    stream = PcmStream(SR)
    stream.put(_speech(0.2))
    assert stream.wait_more(0, 0.0) is True, "непрочитанный кусок уже есть"
    assert stream.wait_more(1, 0.05) is False, "ничего нового за срок"
    threading.Timer(0.05, lambda: stream.put(_speech(0.2))).start()
    assert stream.wait_more(1, 5.0) is True
    threading.Timer(0.05, stream.finish).start()
    assert stream.wait_more(2, 5.0) is True
    cancelled = PcmStream(SR)
    threading.Timer(0.05, cancelled.cancel).start()
    assert cancelled.wait_more(0, 5.0) is True


@pytest.mark.parametrize(
    "streaming, stream_ok, sink, expected",
    [
        (True, True, "speaker", True),     # в динамик, реплику можно играть по мере синтеза
        (True, False, "speaker", False),   # бурундук / пред-синтез: целиком
        (True, False, "headset", True),    # в шлем - потоком (#5710)
        (True, False, "preview", False),   # образец голоса - целиком
        (False, True, "speaker", False),   # поток выключен параметром
        (False, False, "headset", False),
    ],
)
def test_wanted(streaming, stream_ok, sink, expected):
    node = types.SimpleNamespace(minimax_streaming=streaming)
    assert tts_stream.wanted(node, {"stream_ok": stream_ok}, sink) is expected


def test_open_for_sink_sends_the_headset_reply_to_the_headset_stream(monkeypatch):
    calls = []
    monkeypatch.setattr(tts_stream, "open_for_headset", lambda *args: calls.append(("headset", args)) or {"h": 1})
    monkeypatch.setattr(tts_stream, "open_for_playback", lambda *args: calls.append(("speaker", args)) or {"s": 1})
    node, settings = object(), object()
    assert tts_stream.open_for_sink(node, "headset", "текст", settings, 5.0, "sid-1") == {"h": 1}
    assert tts_stream.open_for_sink(node, "speaker", "текст", settings, 5.0, "sid-2") == {"s": 1}
    assert calls == [("headset", (node, "текст", settings, 5.0, "sid-1")),
                     ("speaker", (node, "текст", settings, 5.0, False))]
