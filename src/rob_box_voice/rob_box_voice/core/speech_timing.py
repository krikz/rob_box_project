"""speech_timing - «когда» звучит реплика (ADR-0150 §5.6.1 «Голос», PR-3 ч.3 #3688).

Три поля ``SpeechRequest`` сверх «сказать сейчас»:

* ``commit=false`` - только синтез: аудио держится здесь до второго запроса с
  тем же ``speech_id`` и ``commit=true``, наружу - ``queued`` и
  ``synthesized{duration_ms}``. Запрос с ``commit=true`` берёт готовое аудио
  вместо провайдера (``provider=prefetch`` в его ``synthesized``; в
  ``/voice/tts/provider_state`` метка не уходит - там провайдер, который
  синтезировал, он хранится вместе с аудио, #4024). Первая реплика выступления
  готова с первым звуком, а не целиком (:meth:`Presynth._opens`).
* ``at`` (ROS-секунды) - момент, когда должен прозвучать такт записи (:mod:`.on_bars`: первый удар голоса, а не тишина
  перед ним): перед ``play_audio`` ждём ``at - такт записи - now - output_latency_ms``; отмена прерывает ожидание.
* ``boundary=sentence`` - отмена играющей реплики на ближайшей границе
  предложения (см. ``SpeechLedger.schedule_boundary_stop``).

Квантования на такт здесь нет (PR-7c), ждём не дольше ``MAX_AT_WAIT_S``.

Звучание никогда не стоит за пред-синтезом (#3834): ``commit=false`` синтезирует
свой пул :class:`Presynth`, а не пул ``tts_node._synthesis_executor``, где
``commit=true`` ждёт очереди, ``at`` и играет. Общий пул из двух потоков ставил
готовую реплику за правки «и про енота» - дыра 3.5 с посреди рэпа (#3700).
"""

from __future__ import annotations

import concurrent.futures
import threading
from typing import Any, Callable, Dict, Optional, Tuple

import numpy as np

from ..tts_text_clean import speech_text
from . import tts_stream

#: Дольше ждать ``at`` не будем: старт «через минуту» - ошибка вызывающего.
MAX_AT_WAIT_S = 30.0
#: Потоков пред-синтеза: столько сегментов правки синтезируются одновременно.
PRESYNTH_MAX_WORKERS = 2
#: Метка звучания готового пред-синтеза в ``SpeechEvent.synthesized`` и метриках. Это не провайдер: в
#: ``provider_state`` и каталог голосов она не попадает (``tts_voice_registry.known_provider``).
PREFETCH_PROVIDER = "prefetch"
PRESYNTH_THREAD_NAME_PREFIX = "tts-presynth"
#: Первая реплика выступления короче - целиком: синтез её и так меньше секунды, а «Поехали!» перед битом встаёт на такт и
#: длительность её должна быть известна.
OPENING_MIN_CHARS = 40
#: Сколько поток первой реплики держит своё место в пуле, с: дольше реплика не синтезируется, вставший поток снимет плеер.
OPENING_HOLD_S = 60.0


def at_delay_s(now_s: float, at: float, output_latency_ms: int) -> float:
    """Сколько ждать перед ``play_audio``, чтобы начало записи вышло в момент ``at``."""
    return min(MAX_AT_WAIT_S, max(0.0, at - now_s - output_latency_ms / 1000.0))


Done = Callable[[str, float, Dict[str, Any]], None]
_CLOSED = object()  # пул погашен


def held_audio(held: Any) -> Optional[Tuple[Any, int, Dict[str, Any]]]:
    """Готовый пред-синтез: ``(звук, частота, итог синтеза)``; звука нет - ``None``. Поток (``tts_stream.PcmStream``) отдаётся
    как есть: он доливается, пока звучит, и куски его уже в топике речи (``already_published``). От итога целой записи
    остаётся место её такта (``downbeat_s``, адаптер голоса)."""
    audio, rate = (held.get("audio_np"), held.get("sample_rate")) if isinstance(held, dict) else (None, None)
    if audio is None or rate is None:
        return None
    if isinstance(audio, tts_stream.PcmStream):
        return (audio, int(rate), held["result"]) if len(audio) else None
    told = {key: value for key, value in (held.get("result") or {}).items() if key == "downbeat_s"}
    return (np.asarray(audio, dtype=np.float32), int(rate), told) if getattr(audio, "size", 0) else None


class Presynth:
    """Пред-синтез ``commit=false`` в своём пуле: аудио ждёт своего ``commit=true``.

    ``executor`` - для тестов; по умолчанию пул ``PRESYNTH_MAX_WORKERS``
    создаётся при первом запросе и гасится :meth:`shutdown`.
    """

    def __init__(self, executor: Any = None) -> None:
        self._held: Dict[str, Dict[str, Any]] = {}
        self._lock = threading.Lock()
        self._executor = executor
        self._turn = ""  # чьё выступление пред-синтезировали последним

    def claim(self, speech_id: Optional[str]) -> Optional[Dict[str, Any]]:
        with self._lock:
            return self._held.pop(speech_id or "", None)

    def drop(self, speech_id: Optional[str]) -> bool:
        """Реплика уже не прозвучит: готовый звук выбросить, поток - остановить. Был ли он."""
        held = self.claim(speech_id)
        if held is not None:
            tts_stream.drop(held["audio_np"])
        return held is not None

    def _opens(self, node: Any, chunk: Dict[str, Any]) -> bool:
        """Первая ли это реплика выступления: перед ней ничего не звучит, и человек ждёт её саму. Робот, 21-27.12.2026: от
        ответа модели до первого слова сказки - 2,9 с медиана, до 5,4 с, а поток звучит через 0,1 с (Химера) или 1,1 с
        (MiniMax). Реплики следом готовятся, пока звучит она, - целиком. Куплет в такт (``beat_s``) - целиком всегда: его
        длительность нужна такту."""
        turn = str((chunk.get("_speech") or {}).get("turn_id") or "")
        first, self._turn = bool(turn) and turn != self._turn, turn or self._turn
        return (first and not chunk.get("beat_s") and len(chunk.get("text", "")) >= OPENING_MIN_CHARS
                and tts_stream.allowed(node, "speaker"))

    def run(self, node: Any, chunk: Dict[str, Any], done: Done, cancelled: Callable[[str], bool]) -> None:
        """Синтезировать чанк провайдерами ``tts_node`` без воспроизведения.

        ``done(speech_id, duration_s, ctx)`` - синтез кончился (или пропущен:
        реплику отменили в очереди, ``cancelled(speech_id)``); ошибка закрывает
        реплику ``rejected`` через воронку ``_publish_tts_finished``.
        """
        speech_id = chunk["speech_id"]
        try:
            self._pool().submit(self._worker, node, chunk, done, cancelled, self._opens(node, chunk))
        except RuntimeError:  # пул погашен: нода уходит
            node._publish_tts_finished(speech_id, success=False, error="shutdown")

    def shutdown(self) -> None:
        """Погасить пул: ждущие в очереди сегменты не синтезируются (нода уходит)."""
        with self._lock:
            executor, self._executor = self._executor, _CLOSED
        if executor not in (None, _CLOSED):
            executor.shutdown(wait=False, cancel_futures=True)

    def _pool(self) -> Any:
        with self._lock:
            if self._executor is _CLOSED:
                raise RuntimeError("presynth pool is shut down")
            if self._executor is None:
                self._executor = concurrent.futures.ThreadPoolExecutor(
                    max_workers=PRESYNTH_MAX_WORKERS, thread_name_prefix=PRESYNTH_THREAD_NAME_PREFIX)
            return self._executor

    def _worker(self, node: Any, chunk: Dict[str, Any], done: Done, cancelled: Callable[[str], bool],
                opening: bool = False) -> None:
        speech_id = chunk["speech_id"]
        # ``stream_ok`` - звук по мере синтеза (#3930), только первой реплике; остальные - целиком. ``patient`` - запасного
        # провайдера раньше срока не зовём: начало сказки чужим голосом хуже паузы перед ней.
        ctx: Dict[str, Any] = {"audio_np": None, "sample_rate": 16000, "used_provider": None,
                               "used_voice": None, "result": {}, "stream_ok": opening, "patient": opening,
                               "beat_s": chunk.get("beat_s", 0.0)}  # такт рэпа: паузы - адаптеру (#4241)
        if cancelled(speech_id):  # отменили, пока ждал пула: не платим за синтез
            done(speech_id, 0.0, ctx)
            return
        voice, language = chunk.get("voice"), chunk.get("language")
        ctx["requested_voice"] = voice  # какой голос просили: подмена голоса при синтезе - событие, не тишина (#4024)
        text = speech_text(chunk.get("text", ""))  # голый текст реплики, ADR-0160 §2.3
        try:
            node._sap_run_provider_chain(voice, language, text, "speaker", ctx)
            if ctx["audio_np"] is None:
                node._sap_silero_fallback(text, voice, language, None, ctx)
        except Exception as exc:  # noqa: BLE001 - честный rejected вместо тишины
            node._publish_tts_finished(speech_id, success=False, error=f"presynth: {exc}")
            return
        audio, rate = ctx["audio_np"], ctx["sample_rate"]
        with self._lock:
            self._held[speech_id] = {
                "audio_np": audio, "sample_rate": rate, "result": ctx["result"],
                "decision": "presynth", "confidence": 1.0, "basis": "commit=false",
                "provider": ctx["used_provider"], "voice": ctx["used_voice"],  # кто синтезировал и каким голосом
            }
        done(speech_id, len(audio) / rate if rate else 0.0, ctx)
        if isinstance(audio, tts_stream.PcmStream):
            audio.wait_end(OPENING_HOLD_S)  # место в пуле - до конца потока: одновременных синтезов не больше прежнего
