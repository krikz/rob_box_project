"""Адаптер Yandex SpeechKit v3 (gRPC) на ``BaseTTSProvider`` — ADR-0160 §2.5, #4240.

Раньше синтез Yandex жил методами ``tts_node`` (``_synthesize_yandex``, ``_synthesize_yandex_single``,
``_synthesize_yandex_single_with_latency``, ``_chunk_text``). Здесь — единственная реализация: нарезка под лимит
v3, retry-halve на «Too long text», gRPC-вызов, склейка аудио.

Флаги сервиса (``capabilities``): цифры читает сам; ударения не ставит надёжно (разметка «+» — PR-7 по замеру);
паузы такта метка ``sil<[мс]>`` умеет, но адаптер их не ставит: рэп на Yandex — без такта, строкой в логе (решение
Шифу 30.10, В3; ``pause_markup=False`` честно, :mod:`.beat`).

Звук по проводу (#5749) — OGG Opus, когда его есть чем разобрать (:func:`opus_decodable`), иначе WAV, как раньше.
На стенде 15.12.2026 Yandex отдавал реплику за 1,0-1,2 её длительности (143 знака - 11,9 с): упирался в канал робота
(~44 КБ/с), а не в синтез - тот же сервис в хорошую минуту отдаёт 129 знаков за 0,6-0,8 с. WAV этих 129 знаков -
422 КБ, OGG Opus - 91 КБ (замер с робота). Звук для ноды прежний: float32 mono в :data:`YANDEX_SAMPLE_RATE`.
"""

from __future__ import annotations

import asyncio
import io
import math
import re
import time
import wave
from typing import Any, AsyncIterator, Iterator, Optional

import grpc
import numpy as np

from rob_box_llm.errors import TTSConnectionError, TTSTimeoutError
from rob_box_llm.tts import TTSAudio, TTSChunk, TTSFormat, TTSSettings
from rob_box_llm.tts_provider_base import BaseTTSProvider, TTSCapabilities, TTSVoice

from ..tts_chunking import (
    CHUNK_LIMITS,
    DEFAULT_MAX_RETRIES,
    MIN_CHUNK_CHARS,
    SENTENCE_SENTINELS,
    split_text,
    synthesize_with_retry,
)
from ..tts_engines import build_yandex_request, make_yandex_stub, yandex_collect_audio
from .beat import without_beat

#: Частота, с которой нода играет ответ Yandex (контейнер WAV v3; так было в ``tts_node``).
YANDEX_SAMPLE_RATE: int = 22050
#: Звук по проводу: OGG Opus (в 4,6 раза меньше байт) или WAV (запасной: нечем разобрать Opus).
OGG_OPUS = "ogg_opus"
WAV = "wav"
#: Сколько ждать первый кусок (с): предложение в OGG Opus - десятки КБ, около секунды и на канале стенда (~44 КБ/с);
#: запас - на сеть площадки. Не дождались - ошибка Yandex, цепочка провайдеров идёт дальше (#5749).
PIECE_TIMEOUT_S: float = 15.0
#: Кусок короче этого (знаков) читается вместе со следующим предложением: «Да.» или «т. е.» отдельным запросом -
#: рваная интонация и лишний запрос без выигрыша (короткое Yandex отдаёт за доли секунды).
MIN_PIECE_CHARS: int = 25
#: Конец предложения: «.», «!», «?» или «…» и пробел после.
_SENTENCE_END = re.compile(r"(?<=[.!?…])\s+")
#: Отказы gRPC, которые проходят сами: сети нет, срок вышел. Свой тип - чтобы узел не принял их за поломку и не
#: объявлял вслух первый же (``core/provider_health.record_tts_death``, #5749).
_BRIEF_FAILURES = {"UNAVAILABLE": TTSConnectionError, "DEADLINE_EXCEEDED": TTSTimeoutError}


def rpc_failure(error: grpc.RpcError) -> Exception:
    """Отказ gRPC: временный (:data:`_BRIEF_FAILURES`) - своим типом, прочие - обычным исключением с кодом в тексте."""
    text = f"Yandex gRPC error: {error.code()} - {error.details()}"
    brief = _BRIEF_FAILURES.get(getattr(error.code(), "name", ""))
    return brief(text, provider="yandex") if brief else Exception(text)


def opus_decodable() -> bool:
    """Есть ли чем разобрать OGG Opus: ``soundfile`` с кодеком Opus (libsndfile >= 1.0.29) и ``scipy`` для частоты."""
    try:
        import scipy.signal  # noqa: F401 - нужен decode_ogg_opus
        import soundfile

        return "OPUS" in soundfile.available_subtypes("OGG")
    except Exception:  # noqa: BLE001 - нет пакета или его библиотеки: остаёмся на WAV
        return False


def decode_ogg_opus(data: bytes) -> np.ndarray:
    """OGG Opus -> float32 mono в :data:`YANDEX_SAMPLE_RATE`.

    Opus всегда звучит в 48 кГц; частоту меняем полифазным фильтром (``resample_poly``, 147/320), без наложения
    спектров - нода дальше видит прежние 22050 Гц (пред-синтез, бурундук, ресэмпл в динамик не меняются).
    Робот: 9,6 с звука - разбор 67 мс, смена частоты 14 мс.
    """
    import soundfile
    from scipy.signal import resample_poly

    audio, rate = soundfile.read(io.BytesIO(data), dtype="float32")
    if audio.ndim > 1:
        audio = audio.mean(axis=1)
    if int(rate) != YANDEX_SAMPLE_RATE:
        common = math.gcd(int(rate), YANDEX_SAMPLE_RATE)
        audio = resample_poly(audio, YANDEX_SAMPLE_RATE // common, int(rate) // common)
    return np.asarray(audio, dtype=np.float32)


def sentences(text: str, min_chars: int = MIN_PIECE_CHARS) -> list[str]:
    """Куски реплики по предложениям, по порядку, без пустых; предложение короче ``min_chars`` идёт вместе со
    следующим (:data:`MIN_PIECE_CHARS`).

    >>> sentences("Докладываю: в холле был человек. Я вернулся на базу и жду команды!")
    ['Докладываю: в холле был человек.', 'Я вернулся на базу и жду команды!']
    >>> sentences("Да. Я стою.")
    ['Да. Я стою.']
    """
    pieces: list[str] = []
    current = ""
    for part in _SENTENCE_END.split(text or ""):
        part = part.strip()
        if not part:
            continue
        current = f"{current} {part}" if current else part
        if len(current) >= min_chars:
            pieces.append(current)
            current = ""
    if current:
        pieces.append(current)
    return pieces


def chunk_text(
    text: str,
    max_chars: int = CHUNK_LIMITS["yandex_grpc_v3"],
    sentence_separators: str = SENTENCE_SENTINELS,
) -> list[str]:
    """Нарезка под лимит Yandex v3 — общий чанкер :func:`tts_chunking.split_text` с лимитом Yandex по умолчанию.

    >>> chunk_text("Короткий текст.")
    ['Короткий текст.']
    """
    return split_text(text, max_chars, sentence_separators=sentence_separators)


class YandexTTSProvider(BaseTTSProvider):
    """Yandex SpeechKit v3: ``prepare`` + синхронный :meth:`synthesize_np` (поток синтеза ноды) и async-контракт."""

    name = "yandex"
    sample_rate = YANDEX_SAMPLE_RATE

    def __init__(
        self,
        api_key: str,
        stub: Any,
        *,
        logger: Any,
        channel: Any = None,
        default_voice: str = "anton",
        chunk_max_chars: int = CHUNK_LIMITS["yandex_grpc_v3"],
        chunk_max_retries: int = DEFAULT_MAX_RETRIES,
        chunk_min_chars: int = MIN_CHUNK_CHARS,
        audio_format: str = WAV,
    ) -> None:
        self._api_key = api_key
        self._stub = stub
        self._channel = channel
        self._logger = logger
        self._default_voice = default_voice
        self._chunk_max_chars = max(1, int(chunk_max_chars))
        self._chunk_max_retries = max(1, int(chunk_max_retries))
        self._chunk_min_chars = max(1, int(chunk_min_chars))
        self._audio_format = OGG_OPUS if audio_format == OGG_OPUS else WAV
        self._last_payload_bytes = 0

    @classmethod
    def connect(cls, api_key: str, *, logger: Any, **kwargs: Any) -> "YandexTTSProvider":
        """Открыть канал gRPC и собрать адаптер; ошибка канала не глотается.

        Звук по проводу - OGG Opus, если его есть чем разобрать (:func:`opus_decodable`), иначе WAV (#5749);
        выбор - строкой в лог. Явный ``audio_format`` в ``kwargs`` главнее."""
        channel, stub = make_yandex_stub()
        kwargs.setdefault("audio_format", OGG_OPUS if opus_decodable() else WAV)
        provider = cls(api_key, stub, logger=logger, channel=channel, **kwargs)
        logger.info(f"🎧 [#5749] Yandex: звук по проводу - {provider.audio_format}")
        return provider

    @property
    def audio_format(self) -> str:
        """Звук по проводу: :data:`OGG_OPUS` или :data:`WAV`."""
        return self._audio_format

    # ---- флаги и подготовка текста ----

    def capabilities(self) -> TTSCapabilities:
        """Отдаёт PCM (по проводу - OGG Opus или WAV, :attr:`audio_format`), без SSML; цифры читает сам (ADR-0160 §2.5)."""
        return TTSCapabilities(audio_format_pcm=True, reads_digits=True)

    def prepare(self, text: str, beat_s: float = 0.0) -> str:
        """Текст как есть: цифры и ударения — сервису; такт рэпа ``beat_s`` не размечается (строка лога)."""
        return without_beat(self.name, text, beat_s, self._logger.info)

    def _build_request_payload(
        self, text: str, settings: TTSSettings, voice_meta: Optional[TTSVoice]
    ) -> dict[str, Any]:
        """Поля ``UtteranceSynthesisRequest`` (сам запрос строит ``tts_engines.build_yandex_request``)."""
        return {
            "text": text,
            "voice": settings.voice or self._default_voice,
            "speed": settings.speed if settings.speed is not None else 1.0,
        }

    # ---- синтез ----

    def synthesize_np(self, text: str, *, voice: Optional[str] = None, speed: float = 1.0) -> np.ndarray:
        """Синтез → float32 mono −1..1 (все чанки склеены без пауз, #931).

        Длинный текст (≥ 2 лимита) режется на чанки без retry: упал любой — ошибка наверх, нода идёт к следующему
        провайдеру цепочки (#929). Короткий — retry-halve на «Too long text» (#937).
        """
        if not self._stub:
            raise Exception("Yandex gRPC stub не инициализирован")
        voice = voice or self._default_voice
        if len(text) >= max(1, 2 * self._chunk_max_chars):
            audio_results = []
            chunks = chunk_text(text, max_chars=self._chunk_max_chars)
            for idx, chunk in enumerate(chunks, start=1):
                t0 = time.monotonic()
                segment, rate = self._synthesize_one(chunk, speed, voice)
                self._logger.info(
                    f"⏱️ Yandex chunk {idx}/{len(chunks)}: {len(chunk)} chars → "
                    f"{(time.monotonic() - t0) * 1000.0:.0f} ms ({len(segment)} samples)"
                )
                audio_results.append((segment, rate))
        else:
            try:
                audio_results = synthesize_with_retry(
                    text,
                    "yandex_grpc_v3",
                    lambda chunk: self._synthesize_one_logged(chunk, speed, voice),
                    max_chars=self._chunk_max_chars,
                    max_retries=self._chunk_max_retries,
                    min_chunk_chars=self._chunk_min_chars,
                    is_too_long=lambda exc: "invalid_argument" in str(exc).lower() and "too long" in str(exc).lower(),
                )
            except Exception as exc:
                if "too long" in str(exc).lower() or "yandex" in str(exc).lower():
                    raise
                raise Exception(f"Yandex gRPC error: {exc}") from exc
            if not audio_results:
                raise Exception("Yandex gRPC error: ни один chunk не вернул аудио")
        segments = [segment for segment, _ in audio_results]
        audio_np = np.concatenate(segments) if len(segments) > 1 else segments[0]
        self._logger.info(
            f"✅ Yandex gRPC v3 (ROBBOX original!): {len(audio_np)} samples, "
            f"source {audio_results[-1][1]} Hz, speed={speed}, {len(segments)} chunk(s)"
        )
        return audio_np

    def pieces(self, text: str, *, voice: Optional[str] = None, speed: float = 1.0) -> Iterator[np.ndarray]:
        """Синтез по предложениям (:func:`sentences`): каждое - свой запрос, звук отдаётся, как только готов
        (float32 mono, :data:`YANDEX_SAMPLE_RATE`), - первая фраза звучит, пока сервис читает следующие (#5749).

        Ответ v3 приходит одним куском, сколько бы ни длился звук, и в канал робота упирается его размер: на стенде
        15.12.2026 143 знака шли 11,9 с, первая фраза прозвучала через 16 с после запроса. Первое предложение - треть
        байт и треть ожидания. Предложение длиннее лимита v3 режется :func:`chunk_text`, как раньше; текст без слов -
        ошибка (на первом же куске: цепочка провайдеров идёт дальше)."""
        if not self._stub:
            raise Exception("Yandex gRPC stub не инициализирован")
        voice = voice or self._default_voice
        parts = [chunk for sentence in sentences(text) for chunk in chunk_text(sentence, max_chars=self._chunk_max_chars)]
        if not parts:
            raise Exception("Yandex: в реплике нечего читать")
        for part in parts:
            segment, _rate = self._synthesize_one_logged(part, speed, voice)
            yield segment

    @property
    def piece_timeout_s(self) -> float:
        """Сколько ждать первый кусок :meth:`pieces` (с) - :data:`PIECE_TIMEOUT_S`."""
        return PIECE_TIMEOUT_S

    def _synthesize_one(self, text: str, speed: float, voice: str) -> tuple[np.ndarray, int]:
        """Один gRPC ``UtteranceSynthesis`` → ``(audio_np, sample_rate)``: OGG Opus разбирается в
        :data:`YANDEX_SAMPLE_RATE` (:func:`decode_ogg_opus`), WAV - как раньше, частота из заголовка."""
        try:
            opus = self._audio_format == OGG_OPUS
            audio_data = yandex_collect_audio(
                self._stub, self._api_key, build_yandex_request(text, voice, speed, ogg_opus=opus)
            )
            if not audio_data:
                raise Exception("Пустой ответ от Yandex TTS")
            self._last_payload_bytes = len(audio_data)
            if opus:
                return decode_ogg_opus(audio_data), YANDEX_SAMPLE_RATE
            # Сырые байты (включая заголовок WAV) как PCM — оригинальный звук ROBBOX.
            audio_np = np.frombuffer(audio_data, dtype=np.int16).astype(np.float32) / 32768.0
            try:
                with io.BytesIO(audio_data) as wav_file, wave.open(wav_file, "rb") as wav:
                    rate = wav.getframerate()
            except Exception:  # noqa: BLE001 — заголовок не разобрался
                rate = YANDEX_SAMPLE_RATE
            return audio_np, rate
        except grpc.RpcError as e:
            raise rpc_failure(e) from e
        except Exception as e:
            raise Exception(f"Yandex synthesis error: {e}")

    def _synthesize_one_logged(self, text: str, speed: float, voice: str) -> tuple[np.ndarray, int]:
        """:meth:`_synthesize_one` + латентность в лог (#931: время синтеза каждого чанка) и размер ответа (#5749:
        по байтам и миллисекундам видно, упёрся ли запрос в канал робота)."""
        t0 = time.monotonic()
        segment, rate = self._synthesize_one(text, speed, voice)
        self._logger.info(
            f"⏱️ Yandex synth: {len(text)} chars → {(time.monotonic() - t0) * 1000.0:.0f} ms ({len(segment)} samples, "
            f"{self._last_payload_bytes / 1024.0:.0f} КБ {self._audio_format})"
        )
        return segment, rate

    # ---- async-контракт TTSProvider ----

    async def synthesize(self, text: str, *, settings: TTSSettings | None = None) -> TTSAudio:
        """:meth:`prepare` + :meth:`synthesize_np` в пуле потоков → PCM int16."""
        settings = settings or TTSSettings()
        audio_np = await asyncio.to_thread(
            self.synthesize_np,
            self.prepare(text),
            voice=settings.voice,
            speed=settings.speed if settings.speed is not None else 1.0,
        )
        pcm = (np.clip(audio_np, -1.0, 1.0) * 32767.0).astype("<i2").tobytes()
        return TTSAudio(samples=pcm, sample_rate=self.sample_rate, format=TTSFormat.PCM)

    async def stream(self, text: str, *, settings: TTSSettings | None = None) -> AsyncIterator[TTSChunk]:
        """Потока у v3-обёртки нет: один терминальный кусок со всем аудио."""
        audio = await self.synthesize(text, settings=settings)
        yield TTSChunk(samples=audio.samples, sample_rate=audio.sample_rate, finish_reason="stop")

    async def aclose(self) -> None:
        """Закрыть канал gRPC (идемпотентно)."""
        channel, self._channel = self._channel, None
        if channel is not None:
            channel.close()


__all__ = [
    "MIN_PIECE_CHARS",
    "OGG_OPUS",
    "PIECE_TIMEOUT_S",
    "WAV",
    "YANDEX_SAMPLE_RATE",
    "YandexTTSProvider",
    "chunk_text",
    "decode_ogg_opus",
    "opus_decodable",
    "sentences",
]
