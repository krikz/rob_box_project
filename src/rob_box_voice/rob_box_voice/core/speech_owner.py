"""speech_owner - tts_node как владелец речи (ADR-0150 §6.1, §5.5.4, PR-3 #3688).

Журнал реплик (:class:`SpeechLedger`, без ROS) и события ``SpeechEvent`` на
каждом переходе::

    queued -> synthesized{duration_ms} -> started{text_len}
           -> progress{spoken_chars} (раз в предложение) -> finished | cancelled{spoken_chars}
    rejected{reason}   пустой текст / занятость / ошибка провайдера / неподдержанное поле
    voice_changed{requested, applied, provider}

Перед воспроизведением - ``SpeechEnvelope``: RMS по окнам 40 мс из PCM, который
уходит в ``play_audio``, ``t0 = now + output_latency_ms``, и гласная каждого окна для губ лица (:mod:`.lips`).

Отмена ``SpeechCancel`` - по ``speech_id`` или по эпохе агента (реплики не
новее ``epoch``); реплики другой эпохи и другого агента не трогаются. Играющая
глушится сразу, ожидающая снимается у FIFO-ворот ``tts_node`` без звука.

Конвейер ``tts_node`` ест словарь-чанк; поле ``_speech`` несёт метаданные реплики (:func:`chunk_from_request`).
Старых JSON-входов речи (``/voice/tts/request``, ``/voice/dialogue/response``, STOP в ``/voice/tts/control``) у ноды
нет (PR-15 часть 15-core, #3711): речь приходит только как ``SpeechRequest``.
``at`` / ``boundary=sentence`` / ``commit=false`` - :mod:`.speech_timing`.
``sink=headset`` - наушники шлема оператора (ТАРС, #4252): тот же журнал и те же события, звук - в ``/avatar/tts/audio``.
"""

from __future__ import annotations

import json
import re
import threading
import time
import uuid
from dataclasses import asdict, dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np

from rob_box_core.speech_client import ANY_AGENT, PRIORITY_OPERATOR_U8, VOICE_OWNER_AGENT
from rob_box_dialog import knowledge as kn

from ..tts_normalizer import spell_out
from .demand_timer import DemandTimer
from .lips import LOOK_BACK_S, Lips, lip_model
from .on_bars import downbeat_s
from .speech_timing import PREFETCH_PROVIDER, Presynth, at_delay_s
from .voice_owner import agent_voice

FRAME_MS = 40
#: ``SpeechCancel.boundary``: резать по границе из запроса (``boundary=sentence`` — на конце предложения) или сразу.
CANCEL_AS_REQUESTED, CANCEL_NOW = 0, 1
#: Шаг таймера владельца: прогресс по предложениям и отмена на границе. Таймер тикает, только пока реплика играет
#: (:meth:`SpeechLedger.playing`, ``core.demand_timer``, #6604): в покое он будил исполнитель ``tts_node`` 10 раз в
#: секунду впустую.
TICK_S = 0.1
#: Запись без перехода дольше этого - потерянная (воркер упал до финала).
STALE_RECORD_S = 300.0
SPEAKER_SINKS = ("", "speaker", "speakers")
#: Наушники шлема оператора (ТАРС, ADR-0078): звук уходит в ``/avatar/tts/audio``, динамики молчат. События — те же,
#: кроме ``started``/``progress``/огибающей: звучит не здесь, а в шлеме (стадию ``speaking`` видит ``quest_node``
#: по доставленным чанкам). Пред-синтеза (``commit=false``) и ``at`` у шлема нет — такой запрос ``rejected``.
HEADSET_SINK = "headset"
_KINDS = ("queued", "synthesized", "started", "progress", "finished", "cancelled", "voice_changed", "rejected")
_SENTENCE_END_RE = re.compile(r"[.!?…]+(?=\s|$)")
_CANCEL_ERRORS = ("stopped", "cancelled")


def plain_text(text: str) -> str:
    """Голый текст реплики без лишних пробелов - по нему считаются символы. Меток пауз на проводе нет: такт едет полем
    ``beat_s``, паузы ставит адаптер голоса (#4241); ``<`` и ``>`` в тексте - обычные символы (ADR-0160 §2.3)."""
    return " ".join((text or "").split())


def sentence_ends(text: str) -> Tuple[int, ...]:
    """Смещения концов предложений; последнее - длина текста."""
    ends = [m.end() for m in _SENTENCE_END_RE.finditer(text)]
    if not ends or ends[-1] != len(text):
        ends.append(len(text))
    return tuple(ends)


def envelope_levels(audio: Any, sample_rate: int, frame_ms: int = FRAME_MS) -> List[float]:
    """RMS 0..1 по окнам ``frame_ms`` (стерео - по первому каналу)."""
    samples = np.asarray(audio, dtype=np.float32)
    if samples.ndim > 1:
        samples = samples[:, 0]
    win = max(1, int(sample_rate * frame_ms / 1000))
    count = -(-samples.size // win)
    padded = np.zeros(count * win, dtype=np.float32)
    padded[: samples.size] = samples
    rms = np.sqrt(np.mean(np.square(padded.reshape(count, win)), axis=1)) if count else []
    return [round(float(v), 4) for v in np.clip(rms, 0.0, 1.0)]


@dataclass
class SpeechMeta:
    """Метаданные реплики из ``SpeechRequest`` (или выведенные из старого JSON)."""

    agent: str = "personality"
    epoch: int = 0
    turn_id: str = ""
    interruptible: bool = True
    at: float = 0.0
    boundary: int = 0
    commit: bool = True

    @classmethod
    def from_chunk(cls, chunk: Dict[str, Any]) -> "SpeechMeta":
        raw = chunk.get("_speech")
        if isinstance(raw, dict):
            return cls(**{k: raw[k] for k in asdict(cls()) if k in raw})
        return cls()


def unsupported_field(msg: Any) -> str:
    """Поле ``SpeechRequest``, которое владелец не исполняет (``""`` - всё в порядке)."""
    sink = msg.sink or ""
    if sink == HEADSET_SINK:
        return "" if msg.commit and not msg.at else "headset_timing_unsupported"
    return "" if sink in SPEAKER_SINKS else "sink_unsupported"


def chunk_from_request(msg: Any) -> Dict[str, Any]:
    """Словарь-чанк конвейера ``tts_node`` из ``SpeechRequest``: голый текст реплики (ADR-0160 §2.3)."""
    meta = SpeechMeta(agent=msg.agent or "personality", epoch=int(msg.epoch),
                      turn_id=msg.turn_id, interruptible=bool(msg.interruptible),
                      at=float(msg.at), boundary=int(msg.boundary), commit=bool(msg.commit))
    speech_id = msg.speech_id or str(uuid.uuid4())
    chunk: Dict[str, Any] = {
        "text": msg.text or "",
        "speech_id": speech_id,
        "sink": HEADSET_SINK if msg.sink == HEADSET_SINK else "speaker",
        "priority": "operator" if msg.priority >= PRIORITY_OPERATOR_U8 else "normal",
        "emotion": msg.emotion or "neutral",
        "_speech": asdict(meta),
    }
    for key in ("voice", "language"):
        if getattr(msg, key):
            chunk[key] = getattr(msg, key)
    beat_s = float(getattr(msg, "beat_s", 0.0) or 0.0)  # такт рэпа (#4241); у запросов без поля - 0
    if beat_s > 0:
        chunk["beat_s"] = beat_s
    if chunk["sink"] == HEADSET_SINK:
        # Ключ реплики у шлема (``/avatar/tts/audio_meta``, ``/tars1/text``) — тот же speech_id, что в SpeechEvent:
        # quest_node связывает чанки, панель и конец реплики одним ключом.
        chunk["request_id"] = speech_id
    return chunk


@dataclass
class SpeechRecord:
    speech_id: str
    meta: SpeechMeta
    text_len: int
    ends: Tuple[int, ...]
    state: str = "queued"
    touched: float = 0.0
    duration_s: float = 0.0
    started_at: Optional[float] = None
    progress_idx: int = 0
    cancelled: bool = False
    stop_at: Optional[float] = None
    stop_chars: Optional[int] = None
    t0_ns: Optional[int] = None  # момент первого звука (огибающая кусков потока, #3930)
    heard_s: float = 0.0  # сколько звука поток уже положил в буфер (#3930); 0 — не поток
    played_s: float = 0.0  # сколько из этого буфера плеер уже отдал в динамик
    text: str = ""
    provider: str = ""  # кто озвучил: у голоса Химеры своя модель губ
    downbeat_s: Optional[float] = None  # на какой секунде записи её такт; None — адаптер не сказал, судим по звуку
    lips: Optional[Lips] = None  # губы реплики: следующий кусок потока продолжает прошлый
    sounded: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=np.float32))  # последнее из отданного
    wake: threading.Event = field(default_factory=threading.Event)


def mouth(rec: SpeechRecord, audio: Any, sample_rate: int,
          log: Callable[[str], None]) -> Tuple[List[float], List[int], int]:
    """``(громкость, гласная, прошлых окон впереди)`` следующего куска реплики: губы пересматривают и конец прошлого
    (:attr:`Lips.again`). Сбой губ речь не держит: рот откроется по громкости."""
    samples = np.asarray(audio, dtype=np.float32)
    samples = samples[:, 0] if samples.ndim > 1 else samples
    try:
        if rec.lips is None:
            rec.lips = Lips(spell_out(rec.text), lip_model(rec.provider))
        vowels, again = rec.lips.codes(samples, sample_rate, FRAME_MS), rec.lips.again
    except Exception as exc:  # noqa: BLE001
        log(f"⚠️ губы под речь не посчитаны: {type(exc).__name__}: {exc}")
        vowels, again = [], 0
    size = again * int(sample_rate * FRAME_MS / 1000)
    before = np.concatenate([np.zeros(size, dtype=np.float32), rec.sounded])
    before = before[len(before) - size:]
    rec.sounded = np.concatenate([rec.sounded, samples])[-int(LOOK_BACK_S * sample_rate):]
    return envelope_levels(np.concatenate([before, samples]), sample_rate), vowels, again


class SpeechLedger:
    """Журнал живых реплик: эпохи, отмена, произнесённые символы. Отметка отмены переживает закрытие пред-синтеза,
    чтобы опоздавший ``commit=true`` того же ``speech_id`` не вернул заменённый сегмент на звучание (#4342)."""

    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        self._clock = clock
        self._lock = threading.Lock()
        self._records: Dict[str, SpeechRecord] = {}
        self._cancelled_ids: Dict[str, float] = {}

    def admit(self, speech_id: str, meta: SpeechMeta, text: str) -> SpeechRecord:
        """Завести запись. Устаревшие эпохи здесь не отбрасываются: эпоху агента
        сбрасывает рестарт его ноды, владелец живёт дольше - «старая» эпоха
        заглушила бы робота. Хвосты отменённого хода режет сам агент."""
        now = self._clock()
        with self._lock:
            for sid in [s for s, r in self._records.items() if now - r.touched > STALE_RECORD_S]:
                del self._records[sid]
            for sid in [s for s, when in self._cancelled_ids.items() if now - when > STALE_RECORD_S]:
                del self._cancelled_ids[sid]
            rec = SpeechRecord(speech_id, meta, len(text), sentence_ends(text), touched=now, text=text,
                               cancelled=speech_id in self._cancelled_ids)
            if rec.cancelled:
                rec.wake.set()
            self._records[speech_id] = rec
            return rec

    def get(self, speech_id: Optional[str]) -> Optional[SpeechRecord]:
        with self._lock:
            return self._records.get(speech_id or "")

    def mark(self, speech_id: str, state: str, duration_s: float) -> Optional[SpeechRecord]:
        with self._lock:
            rec = self._records.get(speech_id)
            if rec is not None:
                rec.state, rec.touched, rec.duration_s = state, self._clock(), max(0.0, duration_s)
                rec.started_at = rec.touched if state == "playing" else rec.started_at
            return rec

    def select_cancel(self, speech_id: str, epoch: int, agent: str) -> List[SpeechRecord]:
        """Пометить отменёнными подходящие реплики и вернуть их.

        По ``speech_id`` - ровно её; иначе - реплики агента (``*`` - любого) с
        эпохой не новее ``epoch``, кроме непрерываемых.
        """
        now = self._clock()
        with self._lock:
            if speech_id:
                hit = [self._records[speech_id]] if speech_id in self._records else []
                self._cancelled_ids[speech_id] = now
            else:
                hit = [r for r in self._records.values()
                       if agent in (ANY_AGENT, r.meta.agent) and r.meta.epoch <= epoch and r.meta.interruptible]
            for rec in hit:
                rec.cancelled = True
                rec.wake.set()  # прервать ожидание ``at``
                self._cancelled_ids[rec.speech_id] = now
            return hit

    def is_cancelled(self, speech_id: Optional[str]) -> bool:
        with self._lock:
            rec = self._records.get(speech_id or "")
            cancelled_at = self._cancelled_ids.get(speech_id or "")
            return bool(rec and rec.cancelled) or (
                cancelled_at is not None and self._clock() - cancelled_at <= STALE_RECORD_S
            )

    def spoken_chars(self, rec: SpeechRecord) -> int:
        """Сколько символов прозвучало - доля текста по доле времени воспроизведения."""
        if rec.started_at is None or rec.duration_s <= 0:
            return 0
        spoken = int(round(rec.text_len * min(1.0, self.elapsed_s(rec) / rec.duration_s)))
        return spoken if rec.stop_chars is None else min(spoken, rec.stop_chars)

    def heard_chars(self, rec: SpeechRecord) -> int:
        """Сколько символов потока уже прозвучало (#3930) — из факта буфера, без оценки скорости речи.

        Длительность до конца синтеза неизвестна (``duration_s=0``): доля времени дала бы ноль, и окно
        молчало бы, будто реплики не было. Факт — две длины одного буфера: сколько плеер уже отдал
        (``played_s``) и сколько продюсер положил (``heard_s``). Весь текст — только когда отдано всё
        положенное: хвоста, которого в буфере нет, в доле нет."""
        if rec.text_len <= 0 or rec.heard_s <= 0 or rec.played_s <= 0:
            return 0
        share = min(1.0, rec.played_s / rec.heard_s)
        return int(round(rec.text_len * share))

    def set_duration(self, rec: SpeechRecord, duration_s: float) -> None:
        """Длительность потоковой реплики стала известна (поток кончился) - старт не сдвигается (#3930)."""
        with self._lock:
            rec.duration_s = max(0.0, duration_s)

    def schedule_boundary_stop(self, rec: SpeechRecord) -> None:
        """``boundary=sentence``: заглушить на ближайшем конце предложения, но слышимо не позже
        ``SPEECH_STOP_AUDIBLE_MAX_S`` (§5.6.4); срок наступил раньше конца предложения — режется на сроке."""
        spoken = self.spoken_chars(rec)
        deadline = self._clock() + kn.SPEECH_STOP_AUDIBLE_MAX_S - kn.SPEECH_OUTPUT_LATENCY_MS / 1000.0
        with self._lock:
            rec.stop_chars = next((e for e in rec.ends if e >= spoken), rec.text_len)
            share = rec.stop_chars / rec.text_len if rec.text_len else 0.0
            rec.stop_at = min(deadline, (rec.started_at or self._clock()) + rec.duration_s * share)

    def due_stops(self) -> List[SpeechRecord]:
        """Играющие реплики, чья граница отмены уже наступила."""
        now = self._clock()
        with self._lock:
            due = [r for r in self._records.values() if r.stop_at is not None and now >= r.stop_at]
            for rec in due:
                rec.stop_at = None
            return due

    def elapsed_s(self, rec: SpeechRecord) -> float:
        return 0.0 if rec.started_at is None else max(0.0, self._clock() - rec.started_at)

    def due_progress(self) -> List[Tuple[SpeechRecord, int]]:
        """Концы предложений, пройденные играющими репликами с прошлого вызова."""
        out: List[Tuple[SpeechRecord, int]] = []
        with self._lock:
            playing = [r for r in self._records.values() if r.state == "playing"]
        for rec in playing:
            spoken = self.spoken_chars(rec)
            while rec.progress_idx < len(rec.ends) - 1 and rec.ends[rec.progress_idx] <= spoken:
                out.append((rec, rec.ends[rec.progress_idx]))
                rec.progress_idx += 1
        return out

    def close(self, speech_id: str) -> Optional[SpeechRecord]:
        with self._lock:
            return self._records.pop(speech_id, None)

    def playing(self) -> bool:
        """Есть дело для тика владельца: реплика играет (прогресс по предложениям) или ждёт отмены на границе."""
        with self._lock:
            return any(r.state == "playing" or r.stop_at is not None for r in self._records.values())


class SpeechOwner:
    """События, огибающая и отмена владельца речи ``tts_node``."""

    def __init__(self, node: Any, *, output_latency_ms: int = 0, ledger: Optional[SpeechLedger] = None) -> None:
        self._node = node
        self.output_latency_ms = int(output_latency_ms)
        self.ledger = ledger or SpeechLedger()
        self._event_pub: Any = None
        self._envelope_pub: Any = None
        self._msgs: Any = None
        self.presynth = Presynth()
        #: Тик — только пока реплика играет (#6604); запускает его :meth:`started`.
        self._ticker = DemandTimer(self.tick, busy=self.ledger.playing)

    def attach(self) -> None:
        """Подписки и публикаторы ``/voice/speech/*`` на ноде-владельце."""
        from rob_box_dialog_msgs import msg  # noqa: PLC0415 - образ voice-assistant

        node, self._msgs = self._node, msg
        self._event_pub = node.create_publisher(msg.SpeechEvent, "/voice/speech/event", 10)
        self._envelope_pub = node.create_publisher(msg.SpeechEnvelope, "/voice/speech/envelope", 10)
        node.create_subscription(msg.SpeechRequest, "/voice/speech/request", self.on_request, 10)
        node.create_subscription(msg.SpeechCancel, "/voice/speech/cancel", self.on_cancel, 10)
        self._ticker.bind(node.create_timer(TICK_S, self._ticker.tick))

    def on_request(self, msg: Any) -> None:
        chunk = chunk_from_request(msg)
        if "voice" not in chunk:  # реплика без своего голоса: у ТАРС - его выбор (голоса по агенту, voice_owner)
            own = agent_voice(self._node, chunk["_speech"]["agent"])
            if own:
                chunk["voice"] = own
        reason = unsupported_field(msg)
        if reason:
            rec = SpeechRecord(chunk["speech_id"], SpeechMeta.from_chunk(chunk), 0, (0,))
            self._emit("rejected", rec, reason=reason)
            return
        if not msg.commit or chunk["sink"] == HEADSET_SINK:
            # Ветка шлема конвейера tts_node реплику в журнал не заводит — заводим здесь, иначе финал не даст события.
            self.admit(chunk, chunk["speech_id"])
        if not msg.commit:
            self.presynth.run(self._node, chunk, self._presynth_done, self.ledger.is_cancelled)
            return
        self._node.dialogue_callback(_JsonMsg(json.dumps(chunk, ensure_ascii=False)))

    def on_cancel(self, msg: Any) -> None:
        targets = self.ledger.select_cancel(msg.speech_id, int(msg.epoch), msg.agent)
        dropped = self._drop_presynth({rec.speech_id for rec in targets} | {msg.speech_id} - {""})
        now = int(getattr(msg, "boundary", CANCEL_AS_REQUESTED)) == CANCEL_NOW
        self._log(
            f"🛑 SpeechCancel speech_id={msg.speech_id[:8] or '-'} epoch<={msg.epoch} "
            f"agent={msg.agent} reason={msg.reason or '-'}{' сразу' if now else ''}: отменено {len(targets)}"
            + (f", пред-синтез выброшен: {dropped}" if dropped else "")
        )
        playing = [rec for rec in targets if rec.state == "playing"]
        on_boundary = [rec for rec in playing if rec.meta.boundary == 1 and not now]
        for rec in on_boundary:
            self.ledger.schedule_boundary_stop(rec)  # заглушит tick на границе
        if len(on_boundary) < len(playing):
            self._node._interrupt_playback()  # ожидающие снимут FIFO-ворота tts_node

    def _drop_presynth(self, speech_ids: set) -> int:
        """Выбросить готовый пред-синтез отменённых реплик и закрыть их ``cancelled`` (#3834: и по эпохе)."""
        dropped = [sid for sid in speech_ids if self.presynth.drop(sid)]
        for sid in dropped:
            rec = self.ledger.close(sid)
            if rec is not None:
                self._emit("cancelled", rec, spoken_chars=0, reason="cancelled")
        return len(dropped)

    def shutdown(self) -> None:
        """Нода уходит: пул пред-синтеза гасится, ждущие сегменты не синтезируются."""
        self.presynth.shutdown()

    # -- переходы, которые зовёт конвейер tts_node -------------------------------

    def admit(self, chunk: Dict[str, Any], speech_id: str) -> None:
        meta = SpeechMeta.from_chunk(chunk)
        self._emit("queued", self.ledger.admit(speech_id, meta, plain_text(chunk.get("text", ""))))

    def synthesized(
        self, speech_id: Optional[str], duration_s: float, ctx: Dict[str, Any], voice: Optional[str]
    ) -> None:
        rec = self.ledger.mark(speech_id or "", "synthesized", duration_s)
        if rec is None:
            return
        provider, applied = ctx.get("used_provider") or "", ctx.get("used_voice") or ""
        result = ctx.get("result") or {}
        rec.provider, rec.downbeat_s = provider, result.get("downbeat_s")
        prefetch = bool(ctx.get("prefetch"))  # commit=true взял готовый пред-синтез: подмену голоса сказал он сам
        if prefetch:
            provider = PREFETCH_PROVIDER
        if result.get("stream") is not None:
            duration_s = 0.0  # поток (#3930): длительность неизвестна до конца синтеза - 0 = «не сообщена»
        self._emit("synthesized", rec, duration_ms=int(duration_s * 1000), provider=provider)
        if voice and applied and applied != voice and not prefetch:
            self._emit("voice_changed", rec, voice_requested=voice, voice_applied=applied,
                       provider=provider, reason="voice_unavailable")

    def started(self, speech_id: Optional[str], audio: Any, sample_rate: int,
                duration_s: Optional[float] = None) -> bool:
        """Дождаться ``at``, огибающая и ``started`` перед ``play_audio``; ``False`` - отменена.

        ``duration_s`` - длительность реплики, если ``audio`` - не вся она (поток #3930: ``0`` - неизвестна,
        придёт в :meth:`streamed`)."""
        rec = self.ledger.get(speech_id)
        if rec is None:
            return True
        shape = mouth(rec, audio, sample_rate, self._log)  # до ожидания: губы куплета считаются 65 мс, мимо такта
        if rec.meta.at > 0:
            self._wait_beat(rec, audio, sample_rate)
        if rec.cancelled:
            return False
        if duration_s is None:
            duration_s = len(audio) / sample_rate if sample_rate else 0.0
        self.ledger.mark(rec.speech_id, "playing", duration_s)
        self._ticker.wake()
        rec.t0_ns = self._publish_envelope(rec, shape)
        self._emit("started", rec, duration_ms=int(duration_s * 1000))
        return True

    def _wait_beat(self, rec: SpeechRecord, audio: Any, sample_rate: int) -> None:
        """Дождаться, когда пора включить запись, чтобы в ``at`` прозвучал её такт. Где он в записи, говорит адаптер
        голоса, который сам клал куплет на такты; не сказал — это первый удар голоса: впереди у MiniMax 0,3–0,4 с
        тишины и согласные."""
        beat_s = downbeat_s(audio, sample_rate) if rec.downbeat_s is None else rec.downbeat_s
        now_s = self._node.get_clock().now().nanoseconds / 1e9
        self._log(f"🥁 [at] speech_id={rec.speech_id[:8]}: такт записи на {beat_s:.2f} с, "
                  f"до него {rec.meta.at - now_s:.2f} с")
        rec.wake.wait(at_delay_s(now_s, rec.meta.at - beat_s, self.output_latency_ms))

    def streamed(self, speech_id: Optional[str], audio: Any, sample_rate: int, offset_s: float,
                 total_s: Optional[float] = None) -> None:
        """Поток (#3930): огибающая куска, пришедшего после ``started`` (``t0`` первого звука + ``offset_s``);
        ``total_s`` - длительность реплики, когда поток кончился (прогресс по предложениям ждёт её)."""
        rec = self.ledger.get(speech_id)
        if rec is None or rec.t0_ns is None:
            return
        if audio is not None and len(audio):
            self._publish_envelope(rec, mouth(rec, audio, sample_rate, self._log), rec.t0_ns + int(offset_s * 1e9))
            rec.heard_s = max(rec.heard_s, offset_s + len(audio) / sample_rate)
            rec.played_s = max(rec.played_s, min(rec.heard_s, self.ledger.elapsed_s(rec)))
        if total_s is not None:
            self.ledger.set_duration(rec, total_s)

    def terminal(self, speech_id: str, success: bool, error: Optional[str], queued: bool) -> None:
        """Финал реплики из единой воронки финалов ``tts_node._publish_tts_finished`` (String-топика v1 нет с #4252
        ч.2); событие — только у реплик, принятых в журнал (``admit``)."""
        rec = None if queued else self.ledger.close(speech_id)
        if rec is None:
            return
        if success:
            self._emit("finished", rec, spoken_chars=rec.text_len)
        elif error in _CANCEL_ERRORS or rec.cancelled:
            self._emit("cancelled", rec, spoken_chars=self.ledger.spoken_chars(rec), reason=error or "cancelled")
        else:
            # Обрыв потока после звука (#3930): доля — по факту буфера (``heard_s``), не ноль и не весь текст.
            spoken = self.ledger.heard_chars(rec) if error == "minimax_stream_broken" else 0
            self._emit("rejected", rec, spoken_chars=spoken, reason=error or "error")

    def is_cancelled(self, speech_id: Optional[str]) -> bool:
        return self.ledger.is_cancelled(speech_id)

    def claim_presynth(self, speech_id: Optional[str]) -> Any:
        """Аудио пред-синтеза ``commit=false`` того же ``speech_id`` (``None`` — синтез в пути)."""
        return self.presynth.claim(speech_id)

    def tick(self) -> None:
        for rec, chars in self.ledger.due_progress():
            self._emit("progress", rec, spoken_chars=chars)
        for rec in self.ledger.due_stops():
            self._log(f"✂️ отмена на границе предложения: speech_id={rec.speech_id[:8]} chars={rec.stop_chars}")
            self._node._interrupt_playback()

    def _presynth_done(self, speech_id: str, duration_s: float, ctx: Dict[str, Any]) -> None:
        if self.ledger.is_cancelled(speech_id):  # отменили, пока синтезировали: PCM не держим (правка выступления)
            self.presynth.drop(speech_id)
            rec = self.ledger.close(speech_id)
            if rec is not None:
                self._emit("cancelled", rec, spoken_chars=0, reason="cancelled")
            return
        # Запись остаётся в журнале до ``commit=true`` с тем же speech_id: так отмена
        # по эпохе находит и готовый пред-синтез, а не только ждущий (#3834). Голос сегмента сверяется здесь, при
        # синтезе: подмену (``voice_unavailable``) видит ``SpeechEvent voice_changed``, а не одна строка лога (#4024).
        self.synthesized(speech_id, duration_s, ctx, ctx.get("requested_voice"))

    # -- публикация ---------------------------------------------------------------

    def _publish_envelope(self, rec: SpeechRecord, shape: Tuple[List[float], List[int], int],
                          t0_ns: Optional[int] = None) -> int:
        """Огибающая ``shape`` (:func:`mouth`) с ``t0`` (по умолчанию - сейчас + задержка вывода); возвращает ``t0``,
        нс."""
        levels, vowels, again = shape
        env = self._msgs.SpeechEnvelope()
        env.speech_id, env.turn_id, env.frame_ms = rec.speech_id, rec.meta.turn_id, FRAME_MS
        if t0_ns is None:
            t0_ns = self._node.get_clock().now().nanoseconds + self.output_latency_ms * 1_000_000
        env.t0.sec, env.t0.nanosec = divmod(int(t0_ns) - again * FRAME_MS * 1_000_000, 1_000_000_000)
        env.levels, env.vowel_hint = levels, vowels
        self._envelope_pub.publish(env)
        return int(t0_ns)

    def _emit(self, kind: str, rec: SpeechRecord, **fields: Any) -> None:
        ev = self._msgs.SpeechEvent()
        ev.kind = _KINDS.index(kind)
        ev.speech_id, ev.turn_id = rec.speech_id, rec.meta.turn_id
        ev.epoch, ev.agent, ev.text_len = int(rec.meta.epoch), rec.meta.agent, rec.text_len
        ev.seconds = float(self.ledger.elapsed_s(rec))
        for key, value in fields.items():
            setattr(ev, key, value)
        ev.stamp = self._node.get_clock().now().to_msg()
        self._event_pub.publish(ev)
        extra = " ".join(f"{k}={v}" for k, v in fields.items())
        self._log(
            f"🗣️ SpeechEvent {kind} speech_id={rec.speech_id[:8]} agent={rec.meta.agent} "
            f"epoch={rec.meta.epoch} text_len={rec.text_len} {extra}"
        )

    def voice_changed(self, request_id: str, requested: str, applied: str, provider: str, reason: str = "",
                      agent: str = VOICE_OWNER_AGENT) -> None:
        """Итог запроса смены голоса (``/voice/tts/voice_request``): не привязан к реплике.

        ``turn_id`` несёт ``request_id`` запроса - так ждущий (тул ``set_voice``) узнаёт свой ответ. ``agent`` - чей
        голос сменился: владелец голоса (голос робота, его слушает сессия личности, ``dialog_node.robot_voice_changed``)
        или ``operator`` (голос ТАРС: сессия личности его не берёт).
        """
        ev = self._msgs.SpeechEvent()
        ev.kind = _KINDS.index("voice_changed")
        ev.turn_id, ev.agent, ev.provider, ev.reason = request_id, agent, provider, reason
        ev.voice_requested, ev.voice_applied = requested, applied
        ev.stamp = self._node.get_clock().now().to_msg()
        self._event_pub.publish(ev)
        whose = "" if agent == VOICE_OWNER_AGENT else f" agent={agent}"  # строку голоса робота читают e2e - как была
        self._log(f"🗣️ SpeechEvent voice_changed request={request_id[:8]} requested={requested!r} "
                  f"applied={applied!r} provider={provider} reason={reason}" + whose)

    def _log(self, text: str) -> None:
        self._node.get_logger().info(text)


class _JsonMsg:
    """Минимальный ``std_msgs/String``: конвейер tts_node читает только ``.data``."""

    __slots__ = ("data",)

    def __init__(self, data: str) -> None:
        self.data = data


class _NullOwner:
    """Владелец для тестовых заглушек ``TTSNode`` без ``__init__``: ничего не публикует."""

    def admit(self, *args: Any) -> None:
        return None

    def synthesized(self, *args: Any) -> None:
        return None

    def terminal(self, *args: Any) -> None:
        return None

    def is_cancelled(self, speech_id: Optional[str]) -> bool:
        return False

    def started(self, *args: Any) -> bool:
        return True

    def streamed(self, *args: Any) -> None:
        return None

    def claim_presynth(self, speech_id: Optional[str]) -> Any:
        return None

    def shutdown(self) -> None:
        return None


def owner_of(node: Any) -> Any:
    """Владелец речи ноды (пустой - у тестовой заглушки без ``__init__``)."""
    return getattr(node, "_speech", None) or _NullOwner()
