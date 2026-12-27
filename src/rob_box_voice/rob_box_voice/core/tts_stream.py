"""tts_stream - потоковый синтез MiniMax в динамик: первый звук до конца синтеза (#3930, A2 ADR-0150 §14).

Было: HTTP T2A v2 целиком (2.2-3.6 с на 72 символа) -> ресэмпл -> ``play_audio``. Стало: SSE-поток
(``stream=true``) прямо в 16 кГц ReSpeaker, воспроизведение - как только набралось ``PREBUFFER_S`` речи.

Цифры спайка 23.10 (``docs/dialog/tts_stream_spike_2026-10-23.md``, 16 запросов): первый кусок 0.73-1.39 с
при любой длине текста; кусок 1 - 0.35 с аудио, дальше по ~0.8-1.3 с, поток идёт в 3-6 раз быстрее
реального времени; склейка кусков бит-в-бит равна целому (``exclude_aggregated_audio=false``); паузы
``<#x#>`` рэпа звучат как в HTTP. Первый кусок - почти целиком тишина MiniMax (0.30-0.38 с в начале любой
фразы, и в HTTP тоже): ``LEAD_KEEP_S`` от неё оставляем, остальное не играем.

Кто что делает:

* :class:`PcmStream` - буфер реплики: продюсер (вечный TTS-loop) кладёт куски mono float32 в частоте вывода,
  плеер (``AudioPlaybackManager.play_stream``) забирает кадры; без ROS и звука - тестируется сам.
* :func:`open_for_playback` - запуск потока из ``TTSNode._sap_synthesize_minimax``: ждёт предбуфер или
  отказ ДО первого звука (тогда исключение - цепочка уходит на Yandex/Silero, как у HTTP). Отказ, о котором
  сказал сам провайдер, поднимается его же исключением: по типу узел решает, сколько провайдеру отдыхать и что
  сказать человеку (#5800). Первый звук ждёт свой короткий срок, а не весь облачный (:func:`first_audio_wait`, #5749).
* :func:`_first_to_speak` - запрос молчит :data:`SECOND_ASK_S`: спросить ещё раз, звучит тот, кто ответил раньше.
* :func:`play_local` - воспроизведение из ``TTSNode._sap_local_playback``: ``started`` перед первым
  кадром, огибающая рта по каждому куску, длительность реплики - когда поток кончился.

Обрыв потока ПОСЛЕ начала звука честно закрывает реплику ошибкой ``minimax_stream_broken`` (не ``finished``):
хвост фразы не прозвучал, и молча делать вид, что прозвучал, нельзя (capability-honest, tts-extension-points).
Так же закрывается поток, вставший посреди реплики (:class:`StallWatch`, #6747): буфер пуст, звука нет
:data:`STALL_WAIT_S` - динамик не молчит без конца, и очередь речи идёт дальше; MiniMax после этого отдыхает,
как после молчания до первого звука (:class:`StreamStalled`).
Одну фразу оператору из этого факта говорит ``tts_cut`` (ADR-0148), не текст LLM.

В шлем (#5710) идёт тот же поток: :func:`open_for_headset` ждёт первый звук, затем ``headset_audio.publish_stream``
отдаёт куски оператору, пока синтез ещё идёт. В топик динамика этот звук не попадает.
"""

from __future__ import annotations

import asyncio
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np

from rob_box_llm.errors import TTSTimeoutError

#: Сколько речи (после срезки начальной тишины) накопить до старта: второй кусок приходит через 0.1-0.6 с
#: после первого, а первый - 0.35 с (почти вся - тишина). С 0.5 с запас до опустошения буфера по спайку
#: >= 0.36 с (9 потоков), без него (старт на первом куске) - провалы до 0.29 с посреди слова.
PREBUFFER_S = 0.5
#: Начальную тишину MiniMax срезаем до стольких секунд (атака первого звука не обрезается).
LEAD_KEEP_S = 0.05
#: Больше этого в начале не срезаем, даже если тихо (шёпот / пауза ``<#x#>`` в начале - намеренные).
LEAD_MAX_TRIM_S = 0.5
#: Окно и порог «тишины» для срезки начала: RMS < 0.01 полной шкалы по окнам 20 мс.
LEAD_WINDOW_S = 0.02
LEAD_SILENCE_RMS = 0.01
#: Ошибка реплики, когда поток оборвался после начала звука.
BROKEN = "minimax_stream_broken"
#: Сколько ждать первый звук потока, пока узел не задал своё ``minimax_first_audio_s`` (#5749). Робот, 07-14.12.2026,
#: 684 реплики потоком: первый звук - медиана 1,13 с, 95 % до 3,1 с; у 4,2 % он пришёл через 4-10 с, у 3,1 % не пришёл
#: за весь облачный срок (8,4-10 с). Медленные идут полосами: после такой реплики следующая в пределах двух минут
#: медленная в половине случаев. Ждать весь срок незачем: остаток достаётся запасному облачному провайдеру.
FIRST_AUDIO_WAIT_S = 4.0
#: Запрос молчит столько - спрашиваем MiniMax ещё раз, другим соединением (#5749). Робот, 18-27.12.2026: 45 реплик
#: из 1038 не дали звука за :data:`FIRST_AUDIO_WAIT_S`, и ещё 85 за ними прозвучали голосом запасного, пока
#: провайдер отдыхал, - каждая девятая. Молчит отдельное соединение, а не сервис: в 16 парах одновременных запросов
#: с робота 27.12 дважды один тянул 2,6-3,7 с, а второй отвечал за 1,2-1,7 с. Дольше двух секунд ждёт первый звук
#: каждая пятая реплика - столько запросов и добавится. Ноль и меньше - не переспрашивать.
SECOND_ASK_S = 2.0
#: Сколько динамик ждёт следующий кусок потока посреди реплики, когда буфер уже пуст (#6747). Робот, 21.12.2026
#: 14:49Z: поток MiniMax «капал» через прокси роутера с паузами короче срока чтения httpx - не рвался, и реплика
#: молчала 78 с, а очередь речи стояла за ней. Нормальный поток идёт в 3-6 раз быстрее речи (спайк 23.10), так что
#: 5 с тишины при пустом буфере - уже обрыв: реплика закрывается :data:`BROKEN`, хвост честно не прозвучал. Узел может
#: задать свой ``minimax_stall_s`` (0 и меньше - ждать без предела, как до #6747). Шлем ждёт дольше
#: (``headset_audio.STALL_S``): там куски уходят оператору, а не паузой посреди слова.
STALL_WAIT_S = 5.0


class NoFirstAudio(TTSTimeoutError):
    """Поток не дал звука к сроку, и сам провайдер об отказе не сообщил: класс отказа - ``timeout``, а не ``down``."""


class StreamStalled(TTSTimeoutError):
    """Поток встал посреди реплики (:class:`StallWatch`, #6747): тот же класс отказа ``timeout``, что у молчания до
    первого звука, - провайдер отдыхает по лестнице узла, а не считается упавшим."""


def first_audio_wait(node: Any, left_s: float) -> float:
    """Сколько ждать первый звук: остаток срока ``left_s``, но не дольше ``minimax_first_audio_s`` узла
    (ноль и меньше - ждать весь остаток, как до #5749)."""
    limit = float(getattr(node, "minimax_first_audio_s", FIRST_AUDIO_WAIT_S))
    return min(left_s, limit) if limit > 0 else left_s


class StallWatch:
    """Встал ли поток посреди реплики (#6747): буфер динамика пуст, а новых кадров нет дольше ``limit_s``."""

    def __init__(self, stream: "PcmStream", limit_s: float, clock: Callable[[], float] = time.monotonic) -> None:
        self._stream, self._limit_s, self._clock = stream, float(limit_s), clock
        self._frames = len(stream)
        self._since = clock()
        self.stalled_s = 0.0

    def stalled(self) -> bool:
        """``True`` - пора обрывать: при пустом буфере звук не шёл ``limit_s`` (пауза остаётся в ``stalled_s``).
        Пока в буфере есть что играть, пришёл новый кусок или поток кончился - отсчёт начинается заново."""
        frames, now = len(self._stream), self._clock()
        if frames != self._frames or self._stream.done or self._stream.pending_s > 0:
            self._frames, self._since = frames, now
            return False
        if self._limit_s <= 0 or now - self._since < self._limit_s:
            return False
        self.stalled_s = now - self._since
        return True


class PcmStream:
    """Буфер одной потоковой реплики: mono float32 в ``sample_rate``, потокобезопасный."""

    def __init__(self, sample_rate: int, *, prebuffer_s: float = PREBUFFER_S) -> None:
        self.sample_rate = int(sample_rate)
        self._prebuffer = int(prebuffer_s * self.sample_rate)
        self._cond = threading.Condition()
        self._pieces: List[np.ndarray] = []
        self._offsets: List[int] = []  # кадр начала каждого куска в реплике
        self._frames = 0
        self._read_piece, self._read_pos = 0, 0
        self._lead_trimmed = 0
        self._voiced = False
        self.done = False
        self.cancelled = False
        self.error: Optional[str] = None
        self.future: Any = None  # concurrent.futures.Future продюсера (для отмены)

    # -- продюсер ------------------------------------------------------------------
    def put(self, pcm: np.ndarray) -> bool:
        """Положить кусок; ``False`` - реплику отменили, продюсеру пора остановиться."""
        pcm = self._trim_lead(np.asarray(pcm, dtype=np.float32).reshape(-1))
        with self._cond:
            if self.cancelled:
                return False
            if pcm.size:
                self._offsets.append(self._frames)
                self._pieces.append(pcm)
                self._frames += pcm.size
            self._cond.notify_all()
            return True

    def finish(self, error: Optional[str] = None) -> None:
        """Поток кончился (``error`` - оборвался)."""
        with self._cond:
            self.done, self.error = True, error
            self._cond.notify_all()

    def cancel(self) -> None:
        """Реплику отменили: продюсер бросает поток, ожидающие просыпаются."""
        with self._cond:
            self.cancelled = True
            self._cond.notify_all()
        if self.future is not None:
            self.future.cancel()

    def _trim_lead(self, pcm: np.ndarray) -> np.ndarray:
        """Срезать начальную тишину MiniMax (до ``LEAD_KEEP_S``, не больше ``LEAD_MAX_TRIM_S``)."""
        if self._voiced:
            return pcm
        win = max(1, int(LEAD_WINDOW_S * self.sample_rate))
        count = -(-pcm.size // win)  # хвост короче окна - тоже окно (дополняется нулями)
        padded = np.zeros(count * win, dtype=np.float32)
        padded[: pcm.size] = pcm
        rms = np.sqrt(np.mean(np.square(padded.reshape(count, win)), axis=1))
        loud = np.flatnonzero(rms >= LEAD_SILENCE_RMS)
        budget = max(0, int(LEAD_MAX_TRIM_S * self.sample_rate) - self._lead_trimmed)
        keep = int(LEAD_KEEP_S * self.sample_rate)
        cut = min(budget, max(0, int(loud[0]) * win - keep) if loud.size else pcm.size)
        self._voiced = bool(loud.size) or cut < pcm.size
        self._lead_trimmed += cut
        return pcm[cut:]

    # -- потребитель -----------------------------------------------------------------
    def wait_ready(self, timeout_s: float) -> None:
        """Ждать предбуфер, конец потока или отмену (не дольше ``timeout_s``)."""
        deadline = time.monotonic() + max(0.0, timeout_s)
        with self._cond:
            while not (self._frames >= self._prebuffer or self.done or self.cancelled):
                left = deadline - time.monotonic()
                if left <= 0:
                    return
                self._cond.wait(left)

    def wait_more(self, seen: int, timeout_s: float) -> bool:
        """Ждать куски после первых ``seen``, конец потока или отмену; ``False`` - за ``timeout_s`` ничего не пришло."""
        deadline = time.monotonic() + max(0.0, timeout_s)
        with self._cond:
            while not (len(self._pieces) > seen or self.done or self.cancelled):
                left = deadline - time.monotonic()
                if left <= 0:
                    return False
                self._cond.wait(left)
            return True

    def read(self, frames: int) -> np.ndarray:
        """До ``frames`` следующих кадров (меньше - больше пока нет), не блокирует."""
        out: List[np.ndarray] = []
        need = int(frames)
        with self._cond:
            while need > 0 and self._read_piece < len(self._pieces):
                piece = self._pieces[self._read_piece]
                part = piece[self._read_pos:self._read_pos + need]
                out.append(part)
                need -= part.size
                self._read_pos += part.size
                if self._read_pos >= piece.size:
                    self._read_piece, self._read_pos = self._read_piece + 1, 0
        return np.concatenate(out) if out else np.zeros(0, dtype=np.float32)

    def pieces_since(self, index: int) -> Tuple[List[Tuple[float, np.ndarray]], int]:
        """Куски начиная с ``index``: ``[(смещение_с, pcm)]`` и следующий индекс."""
        with self._cond:
            fresh = [(self._offsets[i] / self.sample_rate, self._pieces[i]) for i in range(index, len(self._pieces))]
            return fresh, len(self._pieces)

    def snapshot(self) -> np.ndarray:
        """Всё, что пришло к этому моменту, одним массивом."""
        with self._cond:
            return np.concatenate(self._pieces) if self._pieces else np.zeros(0, dtype=np.float32)

    @property
    def duration_s(self) -> float:
        return self._frames / self.sample_rate if self.sample_rate else 0.0

    @property
    def pending_s(self) -> float:
        """Сколько положенного плеер ещё не забрал (с): по нему продюсер видит, что буфер кончается."""
        with self._cond:
            taken = self._frames
            if self._read_piece < len(self._pieces):
                taken = self._offsets[self._read_piece] + self._read_pos
            return (self._frames - taken) / self.sample_rate if self.sample_rate else 0.0

    def __len__(self) -> int:
        return self._frames


def open_for_playback(node: Any, text: str, settings: Any, deadline: Optional[float]) -> dict:
    """Запустить поток MiniMax на вечном TTS-loop и дождаться предбуфера.

    Возвращает результат синтеза для ``ctx`` (``audio_np`` - сам :class:`PcmStream`). Ни одного кадра к
    сроку первого звука (:func:`first_audio_wait`: не дольше остатка ``deadline`` облачного бюджета, без него -
    ``minimax_timeout``) или отказ до первого звука - исключение: цепочка провайдеров идёт дальше, как при отказе HTTP.
    """
    stream = _start(node, text, settings, deadline, node._publish_audio)
    return {"audio_np": stream, "sample_rate": stream.sample_rate, "already_published": True, "stream": stream}


def open_for_headset(node: Any, text: str, settings: Any, deadline: Optional[float], speech_id: Optional[str]) -> dict:
    """Поток MiniMax в шлем (#5710): первый звук к сроку (иначе исключение, как у динамика), затем куски
    оператору по мере синтеза. Возвращает реплику целиком и уже отданной: дальше она идёт как синтезированная."""
    from . import headset_audio  # noqa: PLC0415 - владелец речи внутри тянет сообщения диалога

    started = time.monotonic()
    stream = _start(node, text, settings, deadline, None)
    audio = headset_audio.publish_stream(node, stream, speech_id, started=started)
    return {"audio_np": audio, "sample_rate": stream.sample_rate, "already_published": True}


def open_for_sink(node: Any, sink: str, text: str, settings: Any, deadline: Optional[float],
                  speech_id: Optional[str] = None) -> dict:
    """Поток MiniMax туда, куда идёт реплика: в шлем - куски оператору, иначе - в динамик."""
    if sink == "headset":
        return open_for_headset(node, text, settings, deadline, speech_id)
    return open_for_playback(node, text, settings, deadline)


def _start(node: Any, text: str, settings: Any, deadline: Optional[float],
           publish: Optional[Callable[[np.ndarray], None]]) -> PcmStream:
    """Запустить поток на вечном TTS-loop и дождаться предбуфера; ни одного кадра к сроку - исключение.

    Срок первого звука короче облачного (:func:`first_audio_wait`, #5749): зависший поток не съедает время запасного
    провайдера. Молчание к сроку - :class:`NoFirstAudio`. Отказ, о котором сказал сам провайдер, - его же исключение,
    а не текст о нём (#5800): робот, 09-11.12.2026, пять отказов «2056 Token Plan usage limit» в потоке ушли в узел
    обычным ``Exception`` - провайдер отдыхал 30 с вместо 300 и через полминуты получал тот же отказ, а человеку
    звучало «ошибка» вместо «кончились деньги». Поток, кончившийся без звука и без отказа, - обычное исключение."""
    from rob_box_voice.tts_node import _ensure_tts_loop  # noqa: PLC0415 - tts_node импортирует этот модуль

    stream = PcmStream(node.audio_output_sample_rate)
    provider = node._ensure_minimax_provider()
    failure: List[BaseException] = []
    stream.future = asyncio.run_coroutine_threadsafe(
        _produce(node, provider, text, settings, stream, publish, failure), _ensure_tts_loop())
    left_s = (deadline - time.monotonic()) if deadline is not None else float(node.minimax_timeout)
    timeout_s = first_audio_wait(node, left_s)
    stream.wait_ready(timeout_s)
    if len(stream):
        return stream
    stream.cancel()
    if failure:
        raise failure[0]
    if stream.error or stream.done:
        raise Exception(f"MiniMax stream: нет звука ({stream.error or 'поток кончился без звука'})")
    raise NoFirstAudio(f"MiniMax stream: нет звука (не уложился в {timeout_s:.1f} с)", provider="minimax")


async def _until_sound(chunks: Any) -> Optional[Any]:
    """Дочитать поток до куска со звуком или с отказом; кончился молча - ``None``."""
    async for chunk in chunks:
        if chunk.samples or chunk.finish_reason == "error":
            return chunk
    return None


async def _first_to_speak(node: Any, ask: Callable[[], Any]) -> Tuple[Any, Optional[Any]]:
    """Поток, который заговорил раньше, и его первый кусок со звуком (#5749).

    Первый запрос молчит :data:`SECOND_ASK_S` (свой срок узла - ``minimax_second_ask_s``) - спрашиваем ещё раз: занятое
    соединение остаётся первому, второй идёт по новому. Отказ одного из двух второго не отменяет; отказали оба -
    исключение того, кто отказал раньше. Проигравший закрывается: в динамик и в топик его куски не попадают."""
    wait_s = float(getattr(node, "minimax_second_ask_s", SECOND_ASK_S))
    began = time.monotonic()
    asked: Dict[asyncio.Task, Any] = {}

    def launch() -> asyncio.Task:
        chunks = ask()
        task = asyncio.ensure_future(_until_sound(chunks))
        asked[task] = chunks
        return task

    first, second = launch(), None
    try:
        done, _ = await asyncio.wait({first}, timeout=wait_s if wait_s > 0 else None)
        if not done:
            second = launch()
        refusals: List[BaseException] = []
        mute: Tuple[Any, Optional[Any]] = (None, None)
        waiting = set(asked)
        while waiting:
            done, waiting = await asyncio.wait(waiting, return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                if task.exception() is not None:
                    refusals.append(task.exception())
                    continue
                chunks, chunk = asked.pop(task), task.result()
                if chunk is not None and chunk.samples:
                    if second is not None:
                        node.get_logger().info(f"🔁 [#5749] MiniMax молчал {wait_s:.1f} с, спросил ещё раз: ответил "
                                               f"{'первый' if task is first else 'второй'} запрос на "
                                               f"{time.monotonic() - began:.1f} с")
                    return chunks, chunk
                mute = (chunks, chunk)
        if refusals:
            raise refusals[0]
        return mute
    finally:
        for task in asked:
            task.cancel()
        await asyncio.gather(*asked, return_exceptions=True)
        for chunks in asked.values():
            await chunks.aclose()


async def _produce(node: Any, provider: Any, text: str, settings: Any, stream: PcmStream,
                   publish: Optional[Callable[[np.ndarray], None]], failure: List[BaseException]) -> None:
    """Куски провайдера -> буфер реплики и, для динамика, топик ``/voice/audio/speech`` (``publish``).
    Исключение провайдера кладётся в ``failure`` как есть: до первого звука его поднимает :func:`_start`."""
    chunks = None
    try:
        chunks, chunk = await _first_to_speak(node, lambda: provider.stream(text, settings=settings))
        while chunk is not None:
            if chunk.finish_reason == "error":
                stream.finish(BROKEN)
                return
            if chunk.samples:
                audio, rate = node._decode_minimax_audio(chunk.samples, chunk.format, chunk.sample_rate)
                audio = node._prepare_audio_for_topic(audio, rate)  # уже 16 кГц - без ресэмпла
                if publish is not None:
                    publish(audio)
                if not stream.put(audio):
                    return
            chunk = await anext(chunks, None)
        stream.finish()
    except Exception as exc:  # noqa: BLE001 - до первого кадра это отказ провайдера, после - обрыв
        failure.append(exc)
        stream.finish(f"{type(exc).__name__}: {exc}")
    finally:
        if chunks is not None:
            await chunks.aclose()


def play_local(node: Any, stream: PcmStream, speech_id: Optional[str], gain: float,
               owner: Any, playback: Callable[..., Tuple[str, int]]) -> Tuple[str, float]:
    """Сыграть реплику из потока: ``started`` перед первым кадром, огибающая каждого куска, длительность -
    когда поток кончился. Возвращает (исход ``done``/``stopped``/``failed``/``BROKEN``, длительность с)."""
    first = stream.snapshot() * gain
    _, sent = stream.pieces_since(0)
    if not owner.started(speech_id, first, stream.sample_rate, 0.0):
        stream.cancel()
        return "cancelled", 0.0
    told = False

    def poll() -> None:
        nonlocal sent, told
        fresh, sent = stream.pieces_since(sent)
        for offset_s, pcm in fresh:
            owner.streamed(speech_id, pcm * gain, stream.sample_rate, offset_s)
        if stream.done and not told:
            owner.streamed(speech_id, None, stream.sample_rate, 0.0, stream.duration_s)
            told = True

    stall = StallWatch(stream, float(getattr(node, "minimax_stall_s", STALL_WAIT_S)))

    def should_stop() -> bool:
        # STOP/барж-ин мог прийти между проверкой ``stop_requested`` и стартом потока: ``abort`` тогда
        # уже сброшен ``play_stream`` - флаг ноды ловит и это окно
        if owner.is_cancelled(speech_id) or getattr(node, "stop_requested", False):
            return True
        return stall.stalled()  # поток встал посреди реплики (#6747): обрыв, а не молчание без конца

    outcome, underrun = playback(stream, stream.sample_rate, gain=gain, poll=poll, should_stop=should_stop)
    if underrun:
        gap_ms = underrun / stream.sample_rate * 1000
        node.get_logger().warning(f"⚠️ [#3930] поток MiniMax не успел за динамиком: тишина {gap_ms:.0f} мс "
                                  f"посреди реплики speech_id={(speech_id or '')[:8]}")
    if stall.stalled_s:
        node.get_logger().warning(f"⚠️ [#6747] поток MiniMax встал на {stall.stalled_s:.1f} с посреди реплики "
                                  f"speech_id={(speech_id or '')[:8]} после {stream.duration_s:.1f} с звука — обрываю")
        stream.cancel()
        _rest_after_stall(node, stall.stalled_s)
        return BROKEN, round(stream.duration_s, 2)
    if outcome != "done":
        stream.cancel()
    elif stream.error:
        node.get_logger().warning(
            f"⚠️ [#3930] поток MiniMax оборвался после {stream.duration_s:.1f} с звука: {stream.error}")
        outcome = BROKEN
    return outcome, round(stream.duration_s, 2)


def _rest_after_stall(node: Any, stalled_s: float) -> None:
    """Вставший поток - отказ провайдера: MiniMax отдыхает по лестнице узла (``_mark_provider_dead``: 30 → 120 →
    300 с), и фраза об обрыве с ближайшими репликами идут запасным провайдером, а не в тот же застой (#6747).
    Медленные реплики идут полосами (#5749): следующая за такой в пределах двух минут медленная в половине случаев.
    Узел без отметки отказов (проверки) - ничего."""
    mark_dead = getattr(node, "_mark_provider_dead", None)
    if mark_dead is not None:
        mark_dead("minimax", StreamStalled(f"MiniMax stream: встал на {stalled_s:.1f} с посреди реплики",
                                           provider="minimax"))


def allowed(node: Any, sink: str) -> bool:
    """Можно ли реплику играть потоком: только в динамик и без бурундука (он ресэмплит реплику целиком)."""
    return sink == "speaker" and not getattr(node, "chipmunk_mode", False)


def wanted(node: Any, ctx: dict, sink: str) -> bool:
    """Синтезировать ли MiniMax потоком: в динамик - когда реплику можно играть по мере синтеза (``stream_ok``),
    в шлем - всегда (#5710): куски уходят оператору, пока синтез ещё идёт."""
    return bool(getattr(node, "minimax_streaming", False)) and bool(ctx.get("stream_ok") or sink == "headset")


def drop(audio: Any) -> None:
    """Реплика не дойдёт до динамика (FIFO отверг, ошибка): поток бросить, чтобы не синтезировать впустую."""
    if isinstance(audio, PcmStream):
        audio.cancel()


def abort(node: Any) -> None:
    """Барж-ин / STOP: оборвать потоковое воспроизведение ноды (у тестовых заглушек его может не быть)."""
    abort_stream = getattr(getattr(node, "playback_manager", None), "abort_stream", None)
    if abort_stream is not None:
        abort_stream()
