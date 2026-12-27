"""#5749 - MiniMax молчит две секунды: спрашиваем ещё раз, и реплика остаётся за голосом робота.

Робот, 18-27.12.2026: 45 реплик из 1038 не дали звука за 4 с. После каждой MiniMax отдыхал 30-300 с, и ещё 85 реплик
сказал Yandex: каждая девятая фраза звучала чужим голосом. Молчало отдельное соединение: из 16 пар одновременных
запросов с робота 27.12 дважды один тянул 2,6-3,7 с, а второй в это время отвечал за 1,2-1,7 с.
"""

from __future__ import annotations

import asyncio
import threading
import time

import pytest

from test.unit.tts.test_issue_5749_first_audio import CLOUD_BUDGET_S, _stream_node

from rob_box_llm.errors import TTSRateLimitError
from rob_box_llm.tts import TTSChunk, TTSFormat
from rob_box_voice.core import tts_stream

QUOTA = TTSRateLimitError("2056 Token Plan usage limit reached", provider="minimax")
#: Второй запрос в тестах уходит через столько - живые две секунды ждать незачем.
SECOND_ASK_S = 0.2


class _Asked:
    """Один запрос по сценарию: секунда звука громкостью ``level`` через ``delay_s`` или отказ ``refusal``."""

    def __init__(self, delay_s: float, level: int = 0, refusal: Exception | None = None) -> None:
        self.delay_s, self.level, self.refusal = delay_s, level, refusal
        self.closed = threading.Event()

    async def chunks(self):
        try:
            await asyncio.sleep(self.delay_s)
            if self.refusal is not None:
                raise self.refusal
            for _ in range(2):
                samples = self.level.to_bytes(2, "little", signed=True) * 8000
                yield TTSChunk(samples=samples, sample_rate=16000, format=TTSFormat.PCM)
            yield TTSChunk(samples=b"", sample_rate=16000, format=TTSFormat.PCM, finish_reason="stop")
        finally:
            self.closed.set()


class _MiniMax:
    """Провайдер, у которого на каждый запрос свой сценарий; лишний запрос - ошибка теста."""

    def __init__(self, *asked: _Asked) -> None:
        self.asked, self.calls = asked, 0

    def stream(self, text, *, settings=None):
        self.calls += 1
        return self.asked[self.calls - 1].chunks()


def _say(minimax: _MiniMax, first_audio_s: float = 2.0, second_ask_s: float = SECOND_ASK_S):
    """Реплика через настоящий ``open_for_playback``: узел и поток, доигранный до конца."""
    node = _stream_node(minimax, first_audio_s=first_audio_s)
    node.minimax_second_ask_s = second_ask_s
    stream = tts_stream.open_for_playback(node, "привет", object(), time.monotonic() + CLOUD_BUDGET_S)["audio_np"]
    stream.future.result(timeout=5)
    return node, stream


def _level(audio) -> int:
    return round(float(audio.max()) * 32768)


def test_second_request_speaks_while_the_first_is_silent():
    silent, quick = _Asked(30.0), _Asked(0.05, level=4000)
    began = time.monotonic()

    node, stream = _say(_MiniMax(silent, quick))

    assert time.monotonic() - began < 1.5, "молчание первого запроса реплику не держит"
    assert len(stream) == 16000 and stream.error is None and _level(stream.snapshot()) == 4000
    assert silent.closed.wait(2.0), "проигравший запрос закрыт: синтез впустую не идёт"
    assert "ответил второй запрос" in node.get_logger().info.call_args.args[0]


def test_late_first_request_still_wins_over_a_slower_second():
    """Звучит тот, кто ответил раньше, и только он: ни в динамик, ни в топик куски второго не попадают."""
    first, second = _Asked(0.35, level=4000), _Asked(0.6, level=9000)

    node, stream = _say(_MiniMax(first, second))

    assert len(stream) == 16000 and _level(stream.snapshot()) == 4000
    assert second.closed.wait(2.0)
    published = [_level(call.args[0]) for call in node._publish_audio.call_args_list]
    assert published == [4000, 4000]


def test_quick_answer_is_asked_for_once():
    minimax = _MiniMax(_Asked(0.05, level=4000))

    node, stream = _say(minimax)

    assert minimax.calls == 1 and len(stream) == 16000
    node.get_logger().info.assert_not_called()


def test_refusal_is_not_asked_again():
    """Кончились деньги - второй запрос получил бы то же самое."""
    minimax = _MiniMax(_Asked(0.0, refusal=QUOTA))

    with pytest.raises(TTSRateLimitError, match="2056"):
        _say(minimax)

    assert minimax.calls == 1


def test_refused_second_request_does_not_drop_the_first():
    """Второму отказали за частоту - первый ещё может ответить."""
    _, stream = _say(_MiniMax(_Asked(0.6, level=4000), _Asked(0.0, refusal=QUOTA)))

    assert len(stream) == 16000 and _level(stream.snapshot()) == 4000


def test_both_refused_name_the_first_refusal():
    first = TTSRateLimitError("отказ первого", provider="minimax")

    with pytest.raises(TTSRateLimitError, match="отказ первого"):
        _say(_MiniMax(_Asked(0.3, refusal=first), _Asked(0.3, refusal=QUOTA)))


def test_two_silent_requests_give_up_at_the_first_audio_limit():
    """Срок первого звука общий: второй запрос его не продлевает, и реплику берёт запасной голос."""
    silent = [_Asked(30.0), _Asked(30.0)]
    began = time.monotonic()

    with pytest.raises(tts_stream.NoFirstAudio):
        _say(_MiniMax(*silent), first_audio_s=0.6)

    assert time.monotonic() - began < 2.0
    assert all(asked.closed.wait(2.0) for asked in silent), "оба запроса закрыты"


def test_zero_turns_the_second_request_off():
    minimax = _MiniMax(_Asked(0.5, level=4000))

    _say(minimax, second_ask_s=0.0)

    assert minimax.calls == 1


def test_second_request_leaves_the_backup_voice_its_time():
    """Две секунды на первый запрос и две на второй - вместе прежний срок первого звука."""
    assert 0 < tts_stream.SECOND_ASK_S <= tts_stream.FIRST_AUDIO_WAIT_S / 2
