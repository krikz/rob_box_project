"""#5749: реплика Yandex по предложениям - первая фраза звучит, пока сервис читает следующие.

Стенд 15.12.2026 11:29Z: MiniMax не дал звука, реплику читал Yandex - ответ на 143 знака шёл 11,9 с, первая фраза
прозвучала через 16 с после запроса. Ответ SpeechKit v3 приходит одним куском, сколько бы ни длился звук, и в канал
робота упирается его размер; первое предложение - треть байт и треть ожидания. Как у Химеры (#5492), куски кладёт в
буфер ``core.tts_pieces`` (его поведение закреплено в ``test_issue_5492_chimera_pieces``). Здесь - сторона Yandex:

* ``sentences``: куски по предложениям с их знаками; короткое («Да.», «т. е.») идёт со следующим;
* ``YandexTTSProvider.pieces``: по запросу на кусок, лениво, по порядку; длинное предложение режется по лимиту v3;
* ``_yandex_audio``: в динамик и больше одного куска - потоком, иначе одним запросом, как раньше;
* цепочка целиком: MiniMax отказал - реплика Yandex звучит потоком (``play_stream``), строка лога «🧩 [#5749]».
"""

from __future__ import annotations

import sys
import time
import types
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]
if str(_PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(_PACKAGE_ROOT))

from test.unit.tts.conftest import _install_all_mocks  # noqa: E402

_install_all_mocks()

from rob_box_voice.core.tts_stream import PcmStream  # noqa: E402
from rob_box_voice.tts_node import TTSNode, _yandex_audio  # noqa: E402
from rob_box_voice.tts_providers import yandex  # noqa: E402
from rob_box_voice.tts_providers.yandex import MIN_PIECE_CHARS, YandexTTSProvider, sentences  # noqa: E402

from test.unit.tts.test_provider_chain import _bind_dead_cache, _playback_node  # noqa: E402

REPORT = "Докладываю: в холле был человек, я его поприветствовал. Потом объехал коридор и проверил кухню."
FIRST, SECOND = "Докладываю: в холле был человек, я его поприветствовал.", "Потом объехал коридор и проверил кухню."


class _Response:
    def __init__(self, data: bytes):
        self.audio_chunk = types.SimpleNamespace(data=data)


class _Stub:
    """gRPC-стаб Yandex: на каждый запрос - 0,1 с сырого PCM 22050 Гц (без заголовка WAV), тексты запоминает."""

    def __init__(self):
        self.texts: list[str] = []

    def UtteranceSynthesis(self, request, metadata=None):
        self.texts.append(request.text)
        return iter([_Response(np.full(2205, 3000, dtype=np.int16).tobytes())])


def _provider(monkeypatch, **kwargs) -> tuple[YandexTTSProvider, _Stub]:
    monkeypatch.setattr(yandex, "build_yandex_request", lambda text, voice, speed, **_: types.SimpleNamespace(text=text))
    stub = _Stub()
    return YandexTTSProvider("key", stub, logger=MagicMock(), **kwargs), stub


def _until(done, timeout_s: float = 3.0) -> None:
    deadline = time.monotonic() + timeout_s
    while not done():
        assert time.monotonic() < deadline, "не дождался"
        time.sleep(0.005)


# -- куски реплики --------------------------------------------------------------------------------------------------


def test_sentences_keep_their_punctuation_and_order():
    assert sentences("Докладываю: в холле был человек. Я вернулся на базу и жду команды!") == [
        "Докладываю: в холле был человек.",
        "Я вернулся на базу и жду команды!",
    ]
    assert sentences(REPORT) == [FIRST, SECOND]


def test_a_short_sentence_rides_with_the_next_one():
    assert sentences("Да. Я стою.") == ["Да. Я стою."]
    assert sentences("Хорошо. Еду в библиотеку, это недалеко. Буду через минуту.") == [
        "Хорошо. Еду в библиотеку, это недалеко.",
        "Буду через минуту.",
    ]
    assert all(len(piece) >= MIN_PIECE_CHARS for piece in sentences(REPORT))


def test_abbreviations_and_decimals_do_not_make_pieces():
    assert sentences("Это т. е. всё равно что дома, только лучше.") == ["Это т. е. всё равно что дома, только лучше."]
    assert sentences("Заряд 3.5 вольта на ячейку, всё в норме. Еду дальше по коридору сам.") == [
        "Заряд 3.5 вольта на ячейку, всё в норме.",
        "Еду дальше по коридору сам.",
    ]


def test_nothing_to_say_is_no_pieces():
    assert sentences("") == [] and sentences("   ") == [] and sentences(None) == []


# -- синтез кусками -------------------------------------------------------------------------------------------------


def test_pieces_asks_the_service_per_sentence_lazily_and_in_order(monkeypatch):
    provider, stub = _provider(monkeypatch)

    pieces = provider.pieces(REPORT, voice="anton", speed=1.0)
    assert stub.texts == [], "генератор: запросы - по мере чтения кусков"
    first = next(pieces)
    assert stub.texts == [FIRST], "первая фраза готова, пока вторую ещё не просили"
    rest = list(pieces)

    assert stub.texts == [FIRST, SECOND]
    assert len(rest) == 1 and first.dtype == np.float32 and len(first) == 2205


def test_a_sentence_longer_than_the_v3_limit_is_cut(monkeypatch):
    provider, stub = _provider(monkeypatch, chunk_max_chars=30)

    list(provider.pieces(REPORT, voice="anton", speed=1.0))

    assert len(stub.texts) > 2 and all(len(text) <= 30 for text in stub.texts)
    assert "".join(stub.texts).replace(" ", "") == REPORT.replace(" ", ""), "ничего не потеряно, порядок тот же"


def test_text_without_words_fails_on_the_first_piece(monkeypatch):
    provider, stub = _provider(monkeypatch)
    pieces = provider.pieces("   ", voice="anton", speed=1.0)

    try:
        next(pieces)
    except Exception as exc:  # noqa: BLE001 - адаптер бросает обычный Exception, как synthesize_np
        assert "нечего читать" in str(exc)
    else:
        raise AssertionError("пустая реплика должна быть ошибкой Yandex")
    assert stub.texts == []


# -- развилка в ноде ------------------------------------------------------------------------------------------------


def test_multi_sentence_reply_to_the_speaker_streams_by_sentences(monkeypatch):
    provider, stub = _provider(monkeypatch)
    node = _playback_node()
    ctx = {"stream_ok": True}

    how = _yandex_audio(node, provider, REPORT, "anton", ctx)

    assert how.startswith("по предложениям")
    stream = ctx["audio_np"]
    assert isinstance(stream, PcmStream) and ctx["result"]["already_published"] and ctx["result"]["stream"] is stream
    assert ctx["sample_rate"] == node.audio_output_sample_rate
    _until(lambda: stream.done)
    assert stub.texts == [FIRST, SECOND]
    assert node._publish_audio.call_count == 2, "каждый кусок - в топик речи, как только готов"


def test_short_reply_stays_one_request(monkeypatch):
    provider, stub = _provider(monkeypatch)
    ctx = {"stream_ok": True}

    how = _yandex_audio(_playback_node(), provider, "Я и так стою.", "anton", ctx)

    assert how == "одним запросом"
    assert stub.texts == ["Я и так стою."]
    assert isinstance(ctx["audio_np"], np.ndarray) and ctx["sample_rate"] == yandex.YANDEX_SAMPLE_RATE


def test_presynth_headset_and_chipmunk_stay_one_request(monkeypatch):
    """Без ``stream_ok`` (пред-синтез, шлем, бурундук) реплика нужна целиком - один запрос, как раньше."""
    provider, stub = _provider(monkeypatch)
    ctx: dict = {}

    how = _yandex_audio(_playback_node(), provider, REPORT, "anton", ctx)

    assert how == "одним запросом"
    assert stub.texts == [REPORT]
    assert "result" not in ctx


# -- цепочка целиком ------------------------------------------------------------------------------------------------


def test_minimax_failure_hands_a_long_reply_to_yandex_by_sentences(monkeypatch):
    provider, stub = _provider(monkeypatch)
    node = _playback_node()
    _bind_dead_cache(node)
    node._yandex_tts = provider
    node._synthesize_minimax = MagicMock(side_effect=RuntimeError("MiniMax stream: нет звука"))
    node._publish_tts_finished = MagicMock()
    node._release_play_seq = MagicMock()
    node.playback_manager.play_stream.return_value = ("done", 0)

    TTSNode._synthesize_and_play(node, REPORT, None, None)

    node.playback_manager.play_stream.assert_called_once()
    node.playback_manager.play_audio.assert_not_called()
    node._silero_tts.synthesize_np.assert_not_called()
    _until(lambda: len(stub.texts) == 2)
    assert stub.texts == [FIRST, SECOND]
    infos = " ".join(str(call) for call in node.get_logger().info.call_args_list)
    assert "🧩 [#5749] Yandex: по предложениям" in infos
