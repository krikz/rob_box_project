"""Служебная информация и контекст для экрана ТАРС 1 (issue #3253, Ш3).

Чистая логика без ROS: собирает то, что quest_node реально слышит в графе
(``/voice/music/state``, ``/voice/speaker/result``, ``/voice/tts/provider_state``,
``/voice/llm_status``, ``/voice/wake_words``, ``/avatar/alone_mode``), в событие ``tars_status`` и решает, пора ли его
слать (троттлинг).

Правило ADR-0018: нет источника — нет ключа в событии, клиент рисует прочерк.
llm и wake приходят latched-топиками dialog_node (Ш3б); пока их никто не
опубликовал (нода не стартовала), ключей нет.

Режим «наедине» (#5972): ``/avatar/alone_mode`` — защёлкнутая тема супервизора ``{"on", "until", "ts"}``
(секунды unix платы Sound). Включён — в событии ``alone: true`` и ``alone_until_ms``; выключен или не слышали —
ключей нет.

У Личности свой режим «наедине» (``/dialog/alone_mode`` от dialog_node, та же форма): включён — в событии
``personality_alone: true`` и ``personality_alone_until_ms``.
"""

from __future__ import annotations

import json
import time
from typing import Any, Callable, Optional

from rob_box_core.speaker_wire import speaker_result_to_payload

# Не чаще одного события в 1.5 с при изменениях.
MIN_INTERVAL_S = 1.5
# Повтор без изменений — чтобы клиент, подключившийся позже, получил статус.
HEARTBEAT_S = 10.0
# «Рядом» устаревает: речь была давно — человек мог уйти.
NEARBY_TTL_S = 120.0


def _clean(value: Any) -> Optional[str]:
    if not isinstance(value, str):
        return None
    value = value.strip()
    return value or None


def format_tts(provider: Optional[str], voice: Optional[str]) -> Optional[str]:
    """«provider · voice»; без провайдера значения нет (None → прочерк)."""
    p = _clean(provider)
    v = _clean(voice)
    if not p:
        return None
    return f"{p} · {v}" if v else p


def tars_voice(active_voice: Optional[str], operator_voice: Optional[str]) -> Optional[str]:
    """Голос, которым говорит ТАРС: свой ``operator_voice`` (#5827), а без него — голос личности ``active_voice``.

    ``operator_voice`` ``""`` — ТАРС своего голоса не выбирал, ``None`` — робот голоса агентов не различает; в обоих
    случаях ТАРС говорит голосом личности. Строка «синтез» на ТАРС 1 — про ТАРС: 16.12 она показывала голос личности
    (English_Jovialman), пока ТАРС говорил Russian_ReliableMan.
    """
    return _clean(operator_voice) or active_voice


def format_llm(payload: Any) -> Optional[str]:
    """``/voice/llm_status`` → «provider · model»; без провайдера None."""
    if not isinstance(payload, dict):
        return None
    return format_tts(payload.get("provider"), payload.get("model"))


def format_wake(payload: Any) -> Optional[str]:
    """``/voice/wake_words`` → «слово, слово»; пустой список — None."""
    if not isinstance(payload, dict) or not isinstance(payload.get("words"), list):
        return None
    words = [w for w in (_clean(x) for x in payload["words"]) if w]
    return ", ".join(words) if words else None


def parse_alone_mode(payload: Any) -> Optional[tuple[bool, Optional[int]]]:
    """``/avatar/alone_mode`` → (включён ли, до какого момента в мс unix); не тот формат — None."""
    if not isinstance(payload, dict) or not isinstance(payload.get("on"), bool):
        return None
    until = payload.get("until")
    until_ms = int(until * 1000) if isinstance(until, (int, float)) and not isinstance(until, bool) else None
    return payload["on"], until_ms


class TarsStatusAggregator:
    """Копит сигналы и отдаёт ``tars_status`` с троттлингом."""

    def __init__(self) -> None:
        self._dj_enabled: Optional[bool] = None  # None — снимок плеера ещё не слышали
        self._dj_theme: Optional[str] = None
        self._llm: Optional[str] = None
        self._wake: Optional[str] = None
        self._nearby: Optional[str] = None
        self._nearby_at: float = 0.0
        self._alone_until_ms: Optional[int] = None
        self._alone = False
        self._personality_alone_until_ms: Optional[int] = None
        self._personality_alone = False
        self._last_sent: Optional[dict[str, Any]] = None
        self._last_sent_at: float = 0.0

    def note_music_state(self, payload: Any) -> None:
        """``/voice/music/state`` (latched-снимок плеера): поле ``dj`` — ``{enabled, theme?, ...}``."""
        dj = payload.get("dj") if isinstance(payload, dict) else None
        if not isinstance(dj, dict) or not isinstance(dj.get("enabled"), bool):
            return
        self._dj_enabled = dj["enabled"]
        self._dj_theme = _clean(dj.get("theme")) if self._dj_enabled else None

    def note_llm(self, payload: Any) -> None:
        """``/voice/llm_status``: ``{provider, model?, ...}`` (latched)."""
        value = format_llm(payload)
        if value:
            self._llm = value

    def note_wake(self, payload: Any) -> None:
        """``/voice/wake_words``: ``{words: [...]}`` (latched)."""
        value = format_wake(payload)
        if value:
            self._wake = value

    def note_alone_mode(self, payload: Any) -> None:
        """``/avatar/alone_mode``: ``{on, until, ts}`` (latched, издаётся только на смену)."""
        parsed = parse_alone_mode(payload)
        if parsed is None:
            return
        self._alone, self._alone_until_ms = parsed

    def note_personality_alone(self, payload: Any) -> None:
        """``/dialog/alone_mode``: режим «наедине» Личности, та же форма ``{on, until, ts}``."""
        parsed = parse_alone_mode(payload)
        if parsed is None:
            return
        self._personality_alone, self._personality_alone_until_ms = parsed

    def note_speaker(self, payload: Any, now: float) -> None:
        """``/voice/speaker/result``: узнанный по голосу человек.

        Неузнанный и «inconclusive» кадры не стирают узнанного: это «не знаю»,
        а не «ушёл».
        """
        if not isinstance(payload, dict) or payload.get("inconclusive"):
            return
        if payload.get("is_known") is not True:
            return
        name = _clean(payload.get("name"))
        if name:
            self._nearby = name
            self._nearby_at = now

    def _topic(self) -> Optional[str]:
        if self._dj_enabled is None:
            return None
        if not self._dj_enabled:
            return "обычный режим"
        return f"DJ · {self._dj_theme}" if self._dj_theme else "DJ"

    def snapshot(
        self, now: float, tts_provider: Optional[str], tts_voice: Optional[str]
    ) -> dict[str, Any]:
        """Поля, для которых есть данные. Остальных ключей нет (→ прочерк)."""
        snap: dict[str, Any] = {}
        if self._llm:
            snap["llm"] = self._llm
        if self._wake:
            snap["wake"] = self._wake
        tts = format_tts(tts_provider, tts_voice)
        if tts:
            snap["tts"] = tts
        topic = self._topic()
        if topic:
            snap["topic"] = topic
        if self._nearby and now - self._nearby_at <= NEARBY_TTL_S:
            snap["nearby"] = self._nearby
        if self._alone:
            snap["alone"] = True
            if self._alone_until_ms is not None:
                snap["alone_until_ms"] = self._alone_until_ms
        if self._personality_alone:
            snap["personality_alone"] = True
            if self._personality_alone_until_ms is not None:
                snap["personality_alone_until_ms"] = self._personality_alone_until_ms
        return snap

    def _should_send(self, snap: dict[str, Any], now: float) -> bool:
        if self._last_sent is None:
            return bool(snap)  # нечего сообщать — молчим
        since = now - self._last_sent_at
        if snap != self._last_sent:
            return since >= MIN_INTERVAL_S
        return since >= HEARTBEAT_S

    def poll(
        self,
        now: float,
        ts_ms: int,
        tts_provider: Optional[str],
        tts_voice: Optional[str],
    ) -> Optional[dict[str, Any]]:
        """Событие к отправке или None. Вызывать по таймеру."""
        snap = self.snapshot(now, tts_provider, tts_voice)
        if not self._should_send(snap, now):
            return None
        self._last_sent = dict(snap)
        self._last_sent_at = now
        return {"type": "tars_status", **snap, "ts_ms": ts_ms}


class TarsStatusRelay:
    """Связка агрегатора с ROS/WS: колбэки подписок и таймера (ADR-0145 —
    вынесено из QuestNode, чтобы не раздувать класс)."""

    def __init__(
        self,
        get_tts: Callable[[], tuple[Optional[str], Optional[str]]],
        broadcast: Callable[[dict[str, Any]], None],
        log_debug: Callable[[str], None],
    ) -> None:
        self._agg = TarsStatusAggregator()
        self._get_tts = get_tts
        self._broadcast = broadcast
        self._log_debug = log_debug

    @staticmethod
    def _parse(msg: Any) -> Any:
        try:
            return json.loads(msg.data or "")
        except (json.JSONDecodeError, TypeError, AttributeError):
            return None

    def on_music_state(self, msg: Any) -> None:
        """Колбэк ``/voice/music/state``."""
        self._agg.note_music_state(self._parse(msg))

    def on_llm_status(self, msg: Any) -> None:
        """Колбэк ``/voice/llm_status``."""
        self._agg.note_llm(self._parse(msg))

    def on_wake_words(self, msg: Any) -> None:
        """Колбэк ``/voice/wake_words``."""
        self._agg.note_wake(self._parse(msg))

    def on_alone_mode(self, msg: Any) -> None:
        """Колбэк ``/avatar/alone_mode`` (режим «наедине», #5972)."""
        self._agg.note_alone_mode(self._parse(msg))

    def on_personality_alone(self, msg: Any) -> None:
        """Колбэк ``/dialog/alone_mode`` (режим «наедине» Личности, #5972)."""
        self._agg.note_personality_alone(self._parse(msg))

    def on_speaker_result(self, msg: Any) -> None:
        """Колбэк ``/voice/speaker/result`` (``SpeakerResult``, ADR-0150 PR-2)."""
        self._agg.note_speaker(speaker_result_to_payload(msg), time.monotonic())

    def on_timer(self) -> None:
        """Колбэк таймера 1 Гц: событие уходит только если пора."""
        provider, voice = self._get_tts()
        event = self._agg.poll(
            time.monotonic(), int(time.time() * 1000), provider, voice
        )
        if event is None:
            return
        try:
            self._broadcast(event)
        except Exception as e:  # noqa: BLE001
            self._log_debug(f"tars_status broadcast failed: {e}")
