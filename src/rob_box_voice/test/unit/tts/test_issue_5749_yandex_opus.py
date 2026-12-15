"""#5749: звук Yandex по проводу - OGG Opus, когда его есть чем разобрать.

Стенд 15.12.2026: MiniMax не дал звука, реплику читал Yandex - 143 знака за 11,9 с, первая фраза прозвучала через
16 с после запроса. Время ответа Yandex весь стенд держалось на 1,0-1,2 длительности звука при любой длине текста:
запрос упирался в канал робота (~44 КБ/с), а не в синтез (тот же текст в хорошую минуту - 0,6-0,8 с). WAV 129 знаков -
422 КБ, OGG Opus - 91 КБ (замер с робота). Проверяем:

* ``connect`` берёт OGG Opus, если его есть чем разобрать, иначе WAV; явный формат главнее; выбор - строкой в лог;
* запрос просит OGG Opus только в режиме Opus; WAV - как раньше;
* разбор Opus отдаёт float32 mono в прежних 22050 Гц (нода дальше не меняется);
* строка лога синтеза говорит размер ответа и формат.
"""
from __future__ import annotations

import io
import math
import sys
import types
from pathlib import Path

import numpy as np
import pytest

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]
if str(_PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(_PACKAGE_ROOT))

from test.unit.tts.conftest import _install_all_mocks  # noqa: E402

_install_all_mocks()

from rob_box_voice import tts_engines  # noqa: E402
from rob_box_voice.tts_providers import yandex  # noqa: E402
from rob_box_voice.tts_providers.yandex import (  # noqa: E402
    OGG_OPUS,
    WAV,
    YANDEX_SAMPLE_RATE,
    YandexTTSProvider,
    decode_ogg_opus,
)


class _Log:
    def __init__(self):
        self.lines: list[str] = []

    def info(self, message, *args, **kwargs):
        self.lines.append(str(message))

    warn = warning = error = debug = info


class _Response:
    def __init__(self, data: bytes):
        self.audio_chunk = types.SimpleNamespace(data=data)


class _Stub:
    """gRPC-стаб: отдаёт заданные байты одним куском (так отвечает Yandex v3, замер с робота)."""

    def __init__(self, data: bytes):
        self.data = data

    def UtteranceSynthesis(self, request, metadata=None):
        return iter([_Response(self.data)])


def _capture_requests(monkeypatch) -> list[dict]:
    """Подменить сборку запроса: запомнить, просил ли адаптер OGG Opus."""
    seen: list[dict] = []

    def fake_build(text, voice, speed, **kwargs):
        seen.append({"text": text, "voice": voice, "speed": speed, **kwargs})
        return types.SimpleNamespace(text=text)

    monkeypatch.setattr(yandex, "build_yandex_request", fake_build)
    return seen


# ── выбор формата ────────────────────────────────────────────────────────────


def test_connect_takes_opus_when_decodable(monkeypatch):
    monkeypatch.setattr(yandex, "make_yandex_stub", lambda: ("channel", "stub"))
    monkeypatch.setattr(yandex, "opus_decodable", lambda: True)
    log = _Log()

    provider = YandexTTSProvider.connect("key", logger=log)

    assert provider.audio_format == OGG_OPUS
    assert any("звук по проводу - ogg_opus" in line for line in log.lines)


def test_connect_falls_back_to_wav_without_decoder(monkeypatch):
    monkeypatch.setattr(yandex, "make_yandex_stub", lambda: ("channel", "stub"))
    monkeypatch.setattr(yandex, "opus_decodable", lambda: False)
    log = _Log()

    provider = YandexTTSProvider.connect("key", logger=log)

    assert provider.audio_format == WAV
    assert any("звук по проводу - wav" in line for line in log.lines)


def test_explicit_format_wins_over_detection(monkeypatch):
    monkeypatch.setattr(yandex, "make_yandex_stub", lambda: ("channel", "stub"))
    monkeypatch.setattr(yandex, "opus_decodable", lambda: True)

    provider = YandexTTSProvider.connect("key", logger=_Log(), audio_format=WAV)

    assert provider.audio_format == WAV


def test_constructor_default_stays_wav():
    """Прямой конструктор (тесты, инструменты) - WAV, как было: формат выбирает только ``connect``."""
    assert YandexTTSProvider("key", object(), logger=_Log()).audio_format == WAV


def test_opus_decodable_false_without_soundfile(monkeypatch):
    monkeypatch.setitem(sys.modules, "soundfile", None)

    assert yandex.opus_decodable() is False


# ── запрос и разбор ответа ───────────────────────────────────────────────────


def test_opus_mode_requests_ogg_opus_and_decodes(monkeypatch):
    seen = _capture_requests(monkeypatch)
    decoded = np.linspace(-0.5, 0.5, 2205, dtype=np.float32)
    payloads: list[bytes] = []

    def fake_decode(data):
        payloads.append(data)
        return decoded

    monkeypatch.setattr(yandex, "decode_ogg_opus", fake_decode)
    provider = YandexTTSProvider("key", _Stub(b"OggS" + b"\x00" * 2044), logger=_Log(), audio_format=OGG_OPUS)

    audio = provider.synthesize_np("Привет.", voice="anton", speed=1.0)

    assert seen and seen[0]["ogg_opus"] is True
    assert payloads == [b"OggS" + b"\x00" * 2044]
    np.testing.assert_array_equal(audio, decoded)
    assert provider.sample_rate == YANDEX_SAMPLE_RATE


def test_wav_mode_requests_wav_as_before(monkeypatch):
    seen = _capture_requests(monkeypatch)
    pcm = (np.arange(400, dtype=np.int16) * 10).tobytes()
    provider = YandexTTSProvider("key", _Stub(pcm), logger=_Log())

    audio = provider.synthesize_np("Привет.", voice="anton", speed=1.0)

    assert seen and seen[0]["ogg_opus"] is False
    assert len(audio) == 400


def test_decode_error_is_a_synthesis_error(monkeypatch):
    """Не разобрался ответ - обычная ошибка синтеза: нода идёт к следующему провайдеру цепочки."""
    _capture_requests(monkeypatch)

    def broken(data):
        raise RuntimeError("Error opening <_io.BytesIO>: Format not recognised.")

    monkeypatch.setattr(yandex, "decode_ogg_opus", broken)
    provider = YandexTTSProvider("key", _Stub(b"garbage"), logger=_Log(), audio_format=OGG_OPUS)

    with pytest.raises(Exception, match="Yandex"):
        provider.synthesize_np("Привет.", voice="anton", speed=1.0)


def test_synth_log_names_payload_size_and_format(monkeypatch):
    _capture_requests(monkeypatch)
    monkeypatch.setattr(yandex, "decode_ogg_opus", lambda data: np.zeros(2205, dtype=np.float32))
    log = _Log()
    provider = YandexTTSProvider("key", _Stub(b"\x01" * 93184), logger=log, audio_format=OGG_OPUS)

    provider.synthesize_np("Привет.", voice="anton", speed=1.0)

    synth = [line for line in log.lines if line.startswith("⏱️ Yandex synth:")]
    assert synth and "91 КБ ogg_opus" in synth[0]


# ── разбор OGG Opus ──────────────────────────────────────────────────────────


def _fake_soundfile(audio: np.ndarray, rate: int, calls: list):
    def read(source, dtype=None):
        calls.append(("read", dtype, source.read(4)))
        return audio, rate

    return types.SimpleNamespace(read=read)


def _fake_signal(calls: list):
    def resample_poly(audio, up, down):
        calls.append(("resample", up, down))
        return np.asarray(audio, dtype=np.float64)[::2]

    return types.SimpleNamespace(resample_poly=resample_poly)


def test_decode_resamples_48k_to_22050_with_polyphase_filter(monkeypatch):
    calls: list = []
    stereo = np.stack([np.full(4800, 0.2), np.full(4800, 0.4)], axis=1).astype(np.float32)
    monkeypatch.setitem(sys.modules, "soundfile", _fake_soundfile(stereo, 48000, calls))
    signal = _fake_signal(calls)
    monkeypatch.setitem(sys.modules, "scipy", types.SimpleNamespace(signal=signal))
    monkeypatch.setitem(sys.modules, "scipy.signal", signal)

    audio = decode_ogg_opus(b"OggS....")

    assert calls[0] == ("read", "float32", b"OggS")
    assert ("resample", 147, 320) in calls, "48000 -> 22050: множители 147/320"
    assert audio.dtype == np.float32
    assert audio.ndim == 1
    assert np.allclose(audio, 0.3), "стерео сведено в моно"


def test_decode_keeps_rate_when_already_22050(monkeypatch):
    calls: list = []
    mono = np.full(2205, 0.1, dtype=np.float32)
    monkeypatch.setitem(sys.modules, "soundfile", _fake_soundfile(mono, YANDEX_SAMPLE_RATE, calls))
    signal = _fake_signal(calls)
    monkeypatch.setitem(sys.modules, "scipy", types.SimpleNamespace(signal=signal))
    monkeypatch.setitem(sys.modules, "scipy.signal", signal)

    audio = decode_ogg_opus(b"OggS....")

    assert not [call for call in calls if call[0] == "resample"]
    assert len(audio) == 2205


def test_decode_real_ogg_opus_round_trip():
    """Настоящий кодек (на роботе: soundfile 0.14 / libsndfile 1.2.2): 1 с тона 440 Гц -> 22050 отсчётов."""
    soundfile = pytest.importorskip("soundfile")
    pytest.importorskip("scipy.signal")
    if "OPUS" not in soundfile.available_subtypes("OGG"):
        pytest.skip("libsndfile без Opus")
    rate = 48000
    tone = (0.3 * np.sin(2 * math.pi * 440 * np.arange(rate) / rate)).astype(np.float32)
    buffer = io.BytesIO()
    soundfile.write(buffer, tone, rate, format="OGG", subtype="OPUS")

    audio = decode_ogg_opus(buffer.getvalue())

    assert audio.dtype == np.float32
    assert abs(len(audio) - YANDEX_SAMPLE_RATE) <= 32
    assert 0.15 < float(np.sqrt(np.mean(np.square(audio[2000:-2000])))) < 0.26


# ── запрос SpeechKit v3 ──────────────────────────────────────────────────────


def _fake_tts_pb2():
    class ContainerAudio:
        WAV = "WAV"
        OGG_OPUS = "OGG_OPUS"

        def __init__(self, container_audio_type=None):
            self.container_audio_type = container_audio_type

    class RawAudio:
        LINEAR16_PCM = "LINEAR16_PCM"

        def __init__(self, audio_encoding=None, sample_rate_hertz=None):
            self.audio_encoding = audio_encoding
            self.sample_rate_hertz = sample_rate_hertz

    class UtteranceSynthesisRequest:
        LUFS = "LUFS"

        def __init__(self, **fields):
            self.__dict__.update(fields)

    return types.SimpleNamespace(
        ContainerAudio=ContainerAudio,
        RawAudio=RawAudio,
        AudioFormatOptions=lambda **fields: types.SimpleNamespace(**fields),
        Hints=lambda **fields: types.SimpleNamespace(**fields),
        UtteranceSynthesisRequest=UtteranceSynthesisRequest,
    )


@pytest.fixture
def fake_v3(monkeypatch):
    module = types.ModuleType("yandex.cloud.ai.tts.v3")
    module.tts_pb2 = _fake_tts_pb2()
    for name in ("yandex", "yandex.cloud", "yandex.cloud.ai", "yandex.cloud.ai.tts"):
        if name not in sys.modules:
            monkeypatch.setitem(sys.modules, name, types.ModuleType(name))
    monkeypatch.setitem(sys.modules, "yandex.cloud.ai.tts.v3", module)
    return module


def test_build_request_container_follows_flag(fake_v3):
    opus = tts_engines.build_yandex_request("т", "anton", 1.0, ogg_opus=True)
    wav = tts_engines.build_yandex_request("т", "anton", 1.0)

    assert opus.output_audio_spec.container_audio.container_audio_type == "OGG_OPUS"
    assert wav.output_audio_spec.container_audio.container_audio_type == "WAV"


def test_build_request_raw_pcm_ignores_opus_flag(fake_v3):
    """Вокал песни (``raw_sample_rate``) - сырой PCM, флаг Opus его не трогает."""
    request = tts_engines.build_yandex_request("т", "anton", 1.0, raw_sample_rate=48000, ogg_opus=True)

    assert request.output_audio_spec.raw_audio.sample_rate_hertz == 48000
    assert not hasattr(request.output_audio_spec, "container_audio")
