"""Реплика MiniMax целиком собирается из потока: куплет под бит и правка сказки готовы втрое раньше.

Замер на плате робота 28.12.2026, абзац в 155 знаков (12 с речи): обычный запрос на 32 кГц - 4,7 с, поток на 16 кГц -
1,35 с. Контракт: звук - склейка кусков без потерь; поток выключен или нужен контейнер - запрос, как раньше; обрыв,
тишина и зависание - ошибки провайдера, их повторяет та же лестница попыток.
"""

from __future__ import annotations

import asyncio

import numpy as np
import pytest

from rob_box_llm.errors import TTSConnectionError, TTSError, TTSTimeoutError
from rob_box_llm.tts import TTSAudio, TTSChunk, TTSFormat
from rob_box_voice import tts_node
from test.unit.tts.test_minimax_integration import _make_fake_node, _make_pcm_bytes, _make_wav_bytes

PIECES = ([100, -200, 300], [32767, -32768], [5])
WAV = _make_wav_bytes([10, -10] * 10, sr=16000, channels=1)


def _pcm(samples):
    return TTSChunk(samples=_make_pcm_bytes(samples), sample_rate=16000, format=TTSFormat.PCM)


class _Provider:
    """Настоящий вид ``MiniMaxTTSProvider``: поток кусками, запрос - одним ответом."""

    def __init__(self, *runs):
        self.runs, self.streams, self.requests, self.closed = list(runs), [], [], 0

    async def stream(self, text, *, settings=None):
        self.streams.append(settings)
        try:
            for piece in self.runs.pop(0):
                if piece == "hang":
                    await asyncio.sleep(30.0)
                yield piece if isinstance(piece, TTSChunk) else _pcm(piece)
        finally:
            self.closed += 1

    async def synthesize(self, text, *, settings=None):
        self.requests.append(settings)
        return TTSAudio(samples=WAV, sample_rate=16000, format=TTSFormat.WAV, raw={})


def _node(provider, **attrs):
    node = _make_fake_node()
    node.minimax_streaming, node.minimax_provider = True, provider
    node._synthesize_minimax_async = tts_node.TTSNode._synthesize_minimax_async.__get__(node, type(node))
    for name, value in attrs.items():
        setattr(node, name, value)
    return node


def _synthesize(node):
    return asyncio.run(tts_node.TTSNode._synthesize_minimax_with_retry(node, "Куплет."))


BROKEN = TTSChunk(samples=b"", sample_rate=16000, format=TTSFormat.PCM, finish_reason="error")


def test_the_whole_phrase_is_the_pieces_in_order():
    provider = _Provider(PIECES)
    whole = _synthesize(_node(provider))
    assert whole["sample_rate"] == 16000
    np.testing.assert_allclose(whole["audio_np"] * 32768.0, np.concatenate(PIECES), atol=0.5)
    (settings,) = provider.streams
    assert (settings.sample_rate, settings.format, settings.voice) == (16000, TTSFormat.PCM, "male-qn-qingse")
    assert provider.requests == [] and provider.closed == 1


@pytest.mark.parametrize("attrs", [{"minimax_streaming": False}, {"minimax_format": TTSFormat.WAV}],
                         ids=["streaming-off", "container"])
def test_without_a_stream_it_is_one_request_as_before(attrs):
    provider = _Provider()
    whole = _synthesize(_node(provider, **attrs))
    assert len(whole["audio_np"]) == 20 and provider.streams == [] and provider.requests[0].sample_rate == 32000


@pytest.mark.parametrize("first", [[PIECES[0], BROKEN], []], ids=["broken", "silent"])
def test_a_failed_stream_is_asked_again(first):
    provider = _Provider(first, PIECES)
    assert len(_synthesize(_node(provider))["audio_np"]) == 6, "половина фразы первой попытки не попала в ответ"
    assert len(provider.streams) == 2


@pytest.mark.parametrize("runs, error", [([[PIECES[0], BROKEN]] * 3, TTSConnectionError), ([[]] * 3, TTSError)],
                         ids=["broken", "silent"])
def test_a_stream_that_keeps_failing_is_the_error_of_the_provider(runs, error):
    with pytest.raises(error):
        _synthesize(_node(_Provider(*runs)))


def test_a_hung_stream_is_closed_at_the_limit():
    provider = _Provider([PIECES[0], "hang"])
    with pytest.raises(TTSTimeoutError):
        _synthesize(_node(provider, minimax_timeout=0.05, minimax_max_retries=0))
    assert provider.closed == 1
