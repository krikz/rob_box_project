#!/usr/bin/env python3
"""
radio.py — Per-chat ``/radio`` mode для AV-23 (issue #1915, P8).

Режим «рация из Telegram»: оператор шлёт голосовое сообщение в Telegram →
оно транскодируется в int16 PCM 16 kHz mono → нарезается чанками по
~20 мс (как делает quest-сервер в ``publish_voice_audio``, см.
``quest_node.py`` D7) → публикуется в ``/avatar/voice_in``, откуда
``sound_node`` стримит его в динамик робота.

Дизайн (docs/plans/2026-08-27-quest-voice-passthrough-design.md §1.1)
--------------------------------------------------------------------

* Команда ``/radio on|off|status`` — per-chat, default ``off``.
* При ``off`` поведение голосовых сообщений НЕ меняется: STT → текст.
* При ``on`` голосовое сообщение идёт в рацию, STT НЕ запускается.
* Тайминг публикации — реальное время воспроизведения (20 мс/чанк),
  чтобы ``sound_node`` (silence-timeout 300 мс) успевал сшить стрим.
* Ограничения (защита от злоупотребления):
  - ``radio_max_duration_s`` (default 30) — больше режем с вежливым
    отказом;
  - ``radio_max_bytes`` (default 5 MB) — больше режем с вежливым
    отказом до транскода.

Зависимости
-----------

* ``voice_transcode.ogg_to_pcm16k`` — ffmpeg-based конвертер.
* ``audio_common_msgs/AudioData`` — контейнер для чанков.

Модуль не импортирует rclpy на уровне модуля (только лениво внутри
методов через ``node``), чтобы юнит-тесты могли подсунуть stub-node.
"""

from __future__ import annotations

import asyncio
import logging
import threading
import time
from typing import Any, Dict, Optional

from .voice_transcode import (
    TARGET_CHANNELS,
    TARGET_SAMPLE_RATE_HZ,
    TARGET_SAMPLE_WIDTH_BYTES,
    VoiceTranscodeError,
    ogg_to_pcm16k,
)

logger = logging.getLogger(__name__)

# Размер чанка в миллисекундах (как у quest-сервера,
# ``docs/plans/2026-08-27-quest-voice-passthrough-design.md`` D7).
DEFAULT_CHUNK_MS = 20
# Сколько кусков уходит вперёд темпа речи: запас от рывков планировщика. Меньше очереди sound_node (10).
LEAD_CHUNKS = 5

# Состояние режима рации хранится в context.user_data под этим ключом
# (per-chat). Значение — bool: True == ON.
_RADIO_STATE_KEY = "radio_mode"

# Какие сообщения от оператора рация может подавать (для observability).
RADIO_ACCEPTED_LOG = "radio accepted, %d bytes"
RADIO_REJECTED_TOO_BIG_LOG = "radio rejected: file too large (%d > %d bytes)"
RADIO_REJECTED_TOO_LONG_LOG = "radio rejected: duration %d > %d s"


def _chunk_pcm_bytes(chunk_ms: int) -> int:
    """Размер PCM-чанка в байтах для заданной длительности."""
    return TARGET_SAMPLE_RATE_HZ * TARGET_CHANNELS * TARGET_SAMPLE_WIDTH_BYTES * chunk_ms // 1000


def get_radio_mode(context_user_data: Dict[str, Any]) -> bool:
    """Прочитать per-chat режим рации (default ``False``)."""
    return bool(context_user_data.get(_RADIO_STATE_KEY, False))


def set_radio_mode(context_user_data: Dict[str, Any], on: bool) -> None:
    """Поставить per-chat режим рации."""
    context_user_data[_RADIO_STATE_KEY] = bool(on)


class RadioPublisher:
    """Узел-агрегатор: объединяет транскод, чанкование и публикацию.

    Принимает ``node`` (TelegramNode), держит параметры ROS 2
    (chunk_ms / max_duration / max_bytes).

    Threading model:
      * ``publish_radio`` — async, вызывается из telegram-loop.
      * Чанки публикуются через ``node.publish_voice_audio_chunk``,
        которая дёргает rclpy-publisher (thread-safe).
      * Темп речи отмеряет ``asyncio.sleep`` — цикл бота при этом свободен.

    Concurrency:
      * ``_lock`` защищает от параллельных раций из одного чата (защита
        от двойного нажатия «отправить»). Кросс-чат параллельность
        допустима — каждый чат имеет свой lock (см. ``locks``).
    """

    DEFAULT_MAX_DURATION_S = 30.0
    DEFAULT_MAX_BYTES = 5 * 1024 * 1024  # 5 MB

    def __init__(
        self,
        node: Any,
        *,
        chunk_ms: int = DEFAULT_CHUNK_MS,
        max_duration_s: float = DEFAULT_MAX_DURATION_S,
        max_bytes: int = DEFAULT_MAX_BYTES,
        chunk_count_upper_bound: int = 4096,
    ) -> None:
        self._node = node
        self._chunk_ms = int(chunk_ms)
        self._chunk_bytes = _chunk_pcm_bytes(self._chunk_ms)
        self._max_duration_s = float(max_duration_s)
        self._max_bytes = int(max_bytes)
        # Защита от зависших раций (chunked loop): даже при идеальном
        # максимуме 30 c и 20 мс/чанк получаем 1500 итераций. 4096 —
        # восьмикратный запас; больше — бросаем ``RadioTooLong``.
        self._chunk_count_upper_bound = int(chunk_count_upper_bound)
        # per-chat locks (чтобы один и тот же chat не отправлял две
        # рации одновременно).
        self._locks: Dict[int, asyncio.Lock] = {}
        self._locks_guard = threading.Lock()

    @property
    def chunk_bytes(self) -> int:
        return self._chunk_bytes

    @property
    def chunk_ms(self) -> int:
        return self._chunk_ms

    @property
    def max_duration_s(self) -> float:
        return self._max_duration_s

    @property
    def max_bytes(self) -> int:
        return self._max_bytes

    async def publish_radio(
        self,
        chat_id: int,
        ogg_bytes: bytes,
    ) -> "RadioResult":
        """Опубликовать OGG-голосовое как рацию в ``/avatar/voice_in``.

        Args:
            chat_id: ID чата (для логов и per-chat lock).
            ogg_bytes: сырой OGG/Opus от Telegram.

        Returns:
            ``RadioResult`` с полями ``ok``, ``reason``, ``chunks``,
            ``bytes``, ``duration_ms``. ``reason`` — None на успехе,
            иначе одна из констант ``RadioResult.REASON_*``.

        Никогда не бросает — все исключения заворачиваются в
        ``RadioResult.ok=False``.
        """
        lock = self._lock_for(chat_id)
        async with lock:
            return await self._publish_locked(chat_id, ogg_bytes)

    async def _publish_locked(self, chat_id: int, ogg_bytes: bytes) -> "RadioResult":
        # 1. Защита от слишком большого файла — ДО дорогого транскода.
        if len(ogg_bytes) > self._max_bytes:
            logger.info(RADIO_REJECTED_TOO_BIG_LOG, len(ogg_bytes), self._max_bytes)
            return RadioResult(
                ok=False,
                reason=RadioResult.REASON_TOO_BIG,
                chunks=0,
                bytes_=len(ogg_bytes),
                duration_ms=0,
            )

        # 2. Транскод OGG → PCM. CPU-bound, но ffmpeg — внешний процесс,
        # event-loop не блокируется.
        try:
            pcm = await asyncio.to_thread(ogg_to_pcm16k, ogg_bytes)
        except VoiceTranscodeError as exc:
            logger.warning("radio transcode failed: %s", exc)
            return RadioResult(
                ok=False,
                reason=RadioResult.REASON_TRANSCODE,
                chunks=0,
                bytes_=len(ogg_bytes),
                duration_ms=0,
                error=str(exc),
            )

        # 3. Длительность и лимит по времени.
        duration_ms = len(pcm) // (TARGET_SAMPLE_RATE_HZ * TARGET_CHANNELS * TARGET_SAMPLE_WIDTH_BYTES // 1000)
        duration_s = duration_ms / 1000.0
        if duration_s > self._max_duration_s:
            logger.info(
                RADIO_REJECTED_TOO_LONG_LOG,
                int(duration_s),
                int(self._max_duration_s),
            )
            return RadioResult(
                ok=False,
                reason=RadioResult.REASON_TOO_LONG,
                chunks=0,
                bytes_=len(ogg_bytes),
                duration_ms=duration_ms,
            )

        # 4. Кусок за куском, в темпе речи. Очередь sound_node — десять кусков: всё разом — и лишнее пропадает.
        # Робот, 27.12.2026: из 457 кусков (9 с речи), посланных разом, дошло 10.
        step_s = self._chunk_ms / 1000.0
        started = time.monotonic()
        chunks_published = 0
        for offset in range(0, len(pcm), self._chunk_bytes):
            if chunks_published >= self._chunk_count_upper_bound:
                break
            self._node.publish_voice_audio_chunk(pcm[offset : offset + self._chunk_bytes])
            chunks_published += 1
            due = started + (chunks_published - LEAD_CHUNKS) * step_s
            await asyncio.sleep(max(0.0, due - time.monotonic()))
        logger.info(
            "radio: chat=%d published %d chunks (%d PCM bytes, %d ms)",
            chat_id,
            chunks_published,
            len(pcm),
            duration_ms,
        )

        # 5. Дать прозвучать запасу и закрыть стрим. ``sound_node`` закрыл бы его и сам, через 300 мс тишины
        # (VOICE_SILENCE_TIMEOUT), но явный STOP надёжнее.
        await asyncio.sleep(min(LEAD_CHUNKS, chunks_published) * step_s)
        self._node.publish_voice_audio_stop()

        return RadioResult(
            ok=True,
            reason=None,
            chunks=chunks_published,
            bytes_=len(ogg_bytes),
            duration_ms=duration_ms,
        )

    def _lock_for(self, chat_id: int) -> asyncio.Lock:
        with self._locks_guard:
            lock = self._locks.get(chat_id)
            if lock is None:
                lock = asyncio.Lock()
                self._locks[chat_id] = lock
            return lock


class RadioResult:
    """Ответ ``RadioPublisher.publish_radio`` — что увидит handler."""

    REASON_OK = "ok"
    REASON_TOO_BIG = "too_big"
    REASON_TOO_LONG = "too_long"
    REASON_TRANSCODE = "transcode_failed"

    __slots__ = ("ok", "reason", "chunks", "bytes_", "duration_ms", "error")

    def __init__(
        self,
        *,
        ok: bool,
        reason: Optional[str],
        chunks: int,
        bytes_: int,
        duration_ms: int,
        error: Optional[str] = None,
    ) -> None:
        self.ok = ok
        self.reason = reason
        self.chunks = chunks
        self.bytes_ = bytes_
        self.duration_ms = duration_ms
        self.error = error

    def __repr__(self) -> str:  # pragma: no cover - debug only
        return (
            f"RadioResult(ok={self.ok}, reason={self.reason!r}, "
            f"chunks={self.chunks}, bytes_={self.bytes_}, "
            f"duration_ms={self.duration_ms})"
        )
