"""Первая реплика выступления звучит с первым звуком синтеза, а не когда готова целиком.

Робот, 21-27.12.2026, 24 сказки и стиха без музыки: от ответа модели до первого слова - 2,9 с медиана, до 5,4 с. Обычная
реплика идёт потоком и звучит через 0,1 с (Химера) или 1,1 с (MiniMax), а первый сегмент сказки ждал пред-синтеза целиком.

Контракт:
  1. Первая реплика хода выступления - потоком: ``synthesized`` с неизвестной длительностью приходит с первым звуком, и
     ``commit=true`` играет её, пока синтез ещё идёт. Реплики следом - целиком.
  2. Куплет в такт, короткая фраза и реплика вне хода - целиком: такту нужна длительность.
  3. Отменили - поток остановлен; поток держит место в пуле до конца; запасного провайдера раньше срока не зовём.
"""

from __future__ import annotations

import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(_PACKAGE_ROOT))

from test.unit.tts.test_commit_not_behind_presynth import M, _Node, _wait  # noqa: E402
from test.unit.tts.test_issue_5749_first_audio import LOUD_SECOND, _stream_node  # noqa: E402

from rob_box_llm.tts import TTSChunk, TTSFormat  # noqa: E402
from rob_box_voice.core import tts_stream  # noqa: E402
from rob_box_voice.core.speech_timing import OPENING_MIN_CHARS  # noqa: E402
from rob_box_voice.core.tts_stream import PcmStream  # noqa: E402

TALE = "Жил в лесу енот по имени Тимоша. Ночью он любил ходить по тропинкам и искать блестящие штучки."
NEXT = "Тимоша покрутил колёсико, и коробочка вдруг зашипела, запела и заговорила человеческим голосом."


class _Stand(_Node):
    """Настоящие очередь, пред-синтез и журнал речи ``tts_node``; провайдер по ``stream_ok`` отдаёт поток, который кончается,
    когда скажет тест (:attr:`streams`), динамик запоминает, что ему дали."""

    def __init__(self):
        super().__init__()
        self.synth_s = 0.0
        self.taken, self.streams, self.played, self.whole = [], [], [], []

    def _sap_run_provider_chain(self, voice, language, text, sink, ctx):
        self.taken.append(text)
        self.synth_gate.wait(5.0)
        if not ctx["stream_ok"]:
            self.whole.append(text)
            ctx.update(audio_np=np.ones(1600, dtype=np.float32), sample_rate=16000, used_provider="minimax")
            return
        stream = PcmStream(16000)
        stream.put(np.ones(9600, dtype=np.float32))
        self.streams.append(stream)
        ctx.update(audio_np=stream, sample_rate=16000, used_provider="minimax", used_voice=voice,
                   result={"stream": stream, "already_published": True})

    def _sap_local_playback(self, audio_np, sample_rate, text, voice, play_seq, speech_id, *rest):
        self.played.append((speech_id, audio_np, getattr(audio_np, "done", True)))
        self._speech.started(speech_id, np.ones((160, 2), dtype=np.float32), 16000, 0.0)
        self._release_play_seq(play_seq, speech_id=speech_id)
        self._publish_tts_finished(speech_id, success=True)


@pytest.fixture
def node():
    stand = _Stand()
    yield stand
    for stream in stand.streams:
        stream.finish()
    stand.close()


def _say(node, speech_id, text=TALE, *, commit=False, turn="t1", beat_s=0.0):
    req = M.SpeechRequest()
    req.speech_id, req.turn_id, req.text, req.agent, req.epoch = speech_id, turn, text, "personality", 1
    req.commit, req.beat_s, req.interruptible = commit, beat_s, True
    node._speech.on_request(req)


def _ready(node, speech_id):
    return _wait(lambda: speech_id in node.events.of("synthesized"))


def test_the_first_line_sounds_while_it_is_still_being_read(node):
    _say(node, "s1")
    assert _ready(node, "s1") and not node.streams[0].done, "готова с первым звуком, синтез ещё идёт"
    _say(node, "s1", commit=True)
    assert _wait(lambda: "s1" in node.events.of("finished"))
    ((speech_id, audio, was_whole),) = node.played
    assert (speech_id, audio, was_whole) == ("s1", node.streams[0], False), "динамику - сам поток, без второго синтеза"


def test_the_lines_after_it_are_whole(node):
    for speech_id, words in (("s1", TALE), ("s2", NEXT)):
        _say(node, speech_id, words)
        assert _ready(node, speech_id)
    assert node.whole == [NEXT] and len(node.streams) == 1
    _say(node, "s3", TALE, turn="t2")
    assert _ready(node, "s3") and len(node.streams) == 2, "новое выступление - снова потоком"


@pytest.mark.parametrize("line", [
    {"beat_s": 1.74}, {"text": "Поехали!"}, {"turn": ""}, {"text": "о" * (OPENING_MIN_CHARS - 1)},
], ids=["on-the-beat", "lead-in", "no-turn", "short"])
def test_a_line_whose_length_matters_is_whole(node, line):
    _say(node, "s1", **line)
    assert _ready(node, "s1") and node.streams == [] and len(node.whole) == 1


def _stop(node):
    cancel = M.SpeechCancel()
    cancel.epoch, cancel.agent, cancel.reason = 1, "personality", "stop"
    node._speech.on_cancel(cancel)


def test_a_stop_ends_the_stream_that_waits_for_its_turn(node):
    _say(node, "s1")
    assert _ready(node, "s1")
    _stop(node)
    assert node.streams[0].cancelled and node.events.of("cancelled") == ["s1"]


def test_a_stop_before_the_first_sound_ends_the_stream_too(node):
    node.synth_gate.clear()
    _say(node, "s1")
    _stop(node)
    node.synth_gate.set()
    assert _wait(lambda: node.events.of("cancelled") == ["s1"])
    assert all(stream.cancelled for stream in node.streams)


def test_the_stream_keeps_its_place_in_the_pool(node):
    """Синтезов разом не больше двух, как и раньше: третий ждёт, пока поток первой реплики кончится."""
    _say(node, "s1")
    assert _ready(node, "s1")
    node.synth_gate.clear()
    _say(node, "s2", NEXT)
    _say(node, "s3", "Третья реплика этой же сказки.")
    assert not _wait(lambda: len(node.taken) > 2, timeout=0.2) and node.taken == [TALE, NEXT]
    node.streams[0].finish()
    assert _wait(lambda: len(node.taken) == 3), "поток кончился - место освободилось"
    node.synth_gate.set()


class _SlowStart:
    """Первый звук - через 0,4 с: дольше предела обычной реплики, но в пределах облачного срока."""

    async def stream(self, text, *, settings=None):
        import asyncio

        await asyncio.sleep(0.4)
        yield TTSChunk(samples=LOUD_SECOND, sample_rate=16000, format=TTSFormat.PCM)


def test_the_first_line_waits_for_its_own_voice():
    """Обычная реплика через ``minimax_first_audio_s`` уходит запасному голосу; начало сказки ждёт свой весь срок."""
    limits = {"first_audio_s": 0.1}
    with pytest.raises(tts_stream.NoFirstAudio):
        tts_stream.open_for_playback(_stream_node(_SlowStart(), **limits), TALE, object(), time.monotonic() + 5.0)
    patient = tts_stream.open_for_sink(
        _stream_node(_SlowStart(), **limits), "speaker", TALE, object(), time.monotonic() + 5.0, patient=True)
    assert len(patient["audio_np"]) == 16000


def test_wait_end_wakes_on_the_end_and_on_the_cancel():
    stream = PcmStream(16000)
    assert stream.wait_end(0.01) is False
    threading.Timer(0.05, stream.cancel).start()
    assert stream.wait_end(5.0) is True
