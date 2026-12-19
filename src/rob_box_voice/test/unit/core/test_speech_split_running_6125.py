"""Нарезка длинной речи по ходу (#6125, шаг 1): кусок уходит в STT, пока человек ещё говорит, и помечен.

Раньше ``audio_node`` копил речь до паузы ``speech_continuation`` и резал её после (#3762): история 17.12 (~2,5 мин без
паузы) ушла двенадцатью кусками разом, распознавание шло ~48 с после её конца. Здесь — функции ``core/speech_split``
на узле-заглушке с часами звука: PCM16 моно 16 кГц, громкая речь с тихими провалами.
"""

from __future__ import annotations

import array
import json
from types import SimpleNamespace
from typing import List

from rob_box_voice.core import speech_split as ss
from rob_box_voice.core.utterance_id import compute_utterance_id

SR = 16000
MAX_S = 15.0


def _pcm(seconds: float, *, quiet_at: float = -1.0, level: int = 3000) -> bytes:
    """Речь ``seconds`` секунд; тихие 0,2 с с ``quiet_at`` (если задано) — внутренняя пауза для резки."""
    n = int(SR * seconds)
    q0, q1 = int(SR * quiet_at), int(SR * (quiet_at + 0.2))
    samples = array.array("h", ((50 if q0 <= i < q1 else level) * (1 if i % 2 else -1) for i in range(n)))
    return samples.tobytes()


class _Pub:
    def __init__(self) -> None:
        self.sent: List = []

    def publish(self, msg) -> None:
        self.sent.append(msg)


class _Msg:
    def __init__(self) -> None:
        self.data = None


class _Log:
    def __init__(self) -> None:
        self.lines: List[str] = []

    def info(self, line: str) -> None:
        self.lines.append(line)


def _node(prefetch: bytes = b"") -> SimpleNamespace:
    node = SimpleNamespace(
        speech_audio_buffer=b"", speech_prefetch_buffer=prefetch, sample_rate=SR, speech_max_duration=MAX_S,
        speech_min_duration=0.3, speech_audio_pub=_Pub(), log=_Log(),
    )
    node.get_logger = lambda: node.log
    ss.attach(node, _Pub(), _Msg, _Msg)
    return node


def _marks(node) -> List[dict]:
    return [json.loads(msg.data) for msg in node._chunk_marks_pub.sent]


def _speech(node) -> List[bytes]:
    return [bytes(msg.data) for msg in node.speech_audio_pub.sent]


def test_running_cut_waits_for_max_and_cuts_at_the_inner_pause():
    assert ss.running_cut(_pcm(14.0), SR, MAX_S) == 0
    assert ss.running_cut(_pcm(MAX_S), SR, MAX_S) == 0, "ровно max — остаток был бы пуст"
    cut = ss.running_cut(_pcm(16.0, quiet_at=13.0), SR, MAX_S)
    assert int(SR * 13.0) * 2 <= cut < int(SR * 13.2) * 2


def test_long_speech_leaves_in_chunks_while_it_goes_and_ends_with_a_final_chunk():
    node = _node()
    ss.append_speech(node, _pcm(16.0, quiet_at=13.0))
    first = ss.emit_running_chunk(node)
    assert first is not None and 12.9 < len(first) / (SR * 2) < 13.3
    assert ss.emit_running_chunk(node) is None, "остаток меньше max — ждёт"
    ss.append_speech(node, _pcm(13.5, quiet_at=11.0))
    second = ss.emit_running_chunk(node)
    assert second is not None
    tail = ss.take_speech_buffer(node)
    assert ss.publish_phrase_end(node, tail) == 1
    assert _speech(node) == [first, second, tail]
    marks = _marks(node)
    phrase = compute_utterance_id(first)
    assert [(m["id"], m["phrase"], m["index"], m["final"]) for m in marks] == [
        (compute_utterance_id(first), phrase, 0, False),
        (compute_utterance_id(second), phrase, 1, False),
        (compute_utterance_id(tail), phrase, 2, True),
    ]
    assert node._running_speech.phrase == "" and node._running_speech.index == 0, "следующая речь — с нуля"


def test_short_tail_after_running_chunks_sends_an_end_mark_without_sound():
    node = _node()
    ss.append_speech(node, _pcm(15.1, quiet_at=14.95))
    chunk = ss.emit_running_chunk(node)
    assert chunk is not None
    tail = ss.take_speech_buffer(node)
    assert len(tail) < int(SR * 0.3) * 2
    marks = _marks(node)
    assert marks[-1] == {"id": "", "phrase": compute_utterance_id(chunk), "index": 1, "final": True}
    assert node._running_speech.phrase == ""


def test_ordinary_phrase_goes_as_before_without_marks():
    node = _node()
    ss.append_speech(node, _pcm(4.0))
    buf = ss.take_speech_buffer(node)
    assert ss.publish_phrase_end(node, buf) == 1
    assert _speech(node) == [buf] and _marks(node) == []


def test_speech_longer_than_max_without_running_chunks_is_split_and_marked():
    """Запасной путь (#3762): речь без кусков по ходу (VAD молчал) — нарезка после конца, куски помечены."""
    node = _node()
    node.speech_audio_buffer = _pcm(31.0, quiet_at=14.0)
    buf = ss.take_speech_buffer(node)
    count = ss.publish_phrase_end(node, buf)
    assert count >= 2
    marks = _marks(node)
    assert len(marks) == count and [m["final"] for m in marks] == [False] * (count - 1) + [True]
    assert {m["phrase"] for m in marks} == {marks[0]["id"]}


def test_first_append_takes_the_pre_roll_and_cut_never_empties_the_buffer():
    node = _node(prefetch=b"\x01\x00" * 100)
    ss.append_speech(node, b"\x02\x00" * 10)
    assert node.speech_audio_buffer == b"\x01\x00" * 100 + b"\x02\x00" * 10
    node.speech_audio_buffer = _pcm(MAX_S + 0.01)
    assert ss.emit_running_chunk(node) is not None
    assert node.speech_audio_buffer, "остаток не пуст — pre-roll в середину речи не попадёт"
