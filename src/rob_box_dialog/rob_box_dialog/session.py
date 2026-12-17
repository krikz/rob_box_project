"""Сессия агента с одним владельцем (ADR-0150 §7.1–7.2, §7.5 п.1, решение В11).

Пишет только владелец — через owner-методы :class:`Session`; все остальные (LLM, ноды, тесты) видят
неизменяемый :class:`SessionSnapshot`. Сцены — стек кадров с явным ``pop`` и TTL. Каждое изменение —
событие :class:`SessionChanged` подписчикам. Рестарт процесса = новая сессия: новый ``session_id``, эпоха 0.
"""

from __future__ import annotations

import time
import uuid
from dataclasses import dataclass, field, replace
from types import MappingProxyType
from typing import Any, Callable, List, Mapping, Optional, Sequence, Tuple

from rob_box_core.speaker_wire import NAME_CONFIRMED, NAME_CONTESTED, NAME_TENTATIVE, NAME_UNKNOWN
from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Ask

#: Состояния имени собеседника (ADR-0130 §2.6): по имени обращаться можно только при ``confirmed``. ``contested`` —
#: голос похож на знакомого, но кто из похожих — спорно: имени и профиля нет, как у незнакомца.
#: Значения — словарь ``speaker_wire.NAME_*``; профиль без имени (``nameless``) здесь — ``unknown`` с
#: ``person_ref`` (``speaker_adapter.speaker_ref``).
NAME_STATES: Tuple[str, ...] = (NAME_UNKNOWN, NAME_TENTATIVE, NAME_CONFIRMED, NAME_CONTESTED)


@dataclass(frozen=True)
class SceneFrame:
    """Кадр стека сцен: ``Silence``, ``Persona``, ``DJ``, ``OperatorHold``, ``Identity``."""

    kind: str
    set_by: str
    ttl_until: Optional[float] = None
    payload: Mapping[str, Any] = field(default_factory=lambda: MappingProxyType({}))


@dataclass(frozen=True)
class VoiceState:
    """Голос: что просили, что применил владелец речи, у какого провайдера (одно место вместо трёх)."""

    requested: Optional[str] = None
    applied: Optional[str] = None
    provider: Optional[str] = None


@dataclass(frozen=True)
class SpeakerRef:
    """Собеседник — контракт шва с восприятием (§7.5 п.1); источник — адаптер, не диалог."""

    person_ref: Optional[str] = None
    track_ref: Optional[str] = None
    name: Optional[str] = None
    name_state: str = NAME_UNKNOWN
    azimuth_deg: Optional[float] = None
    since: float = 0.0
    channels: Tuple[str, ...] = ("voice",)
    #: Профиль ``person_ref`` заведён из этой же фразы (``speaker_wire.first_heard``): голос слышен впервые -
    #: «узнан» он быть не мог. Следующая фраза того же голоса - уже обычное узнавание.
    first_heard: bool = False


@dataclass(frozen=True)
class MusicStateRef:
    """Копия latched-снимка владельца плеера (``/voice/music/state``)."""

    state: str = "idle"
    track_id: Optional[str] = None
    bpm: Optional[float] = None
    title: Optional[str] = None


@dataclass(frozen=True)
class ProviderHealth:
    """Здоровье провайдера одного вида (llm/stt/tts) из ``ProviderState`` (§8)."""

    health: str = "ok"
    since: float = 0.0
    last_error_code: Optional[str] = None


@dataclass(frozen=True)
class SessionSnapshot:
    """Неизменяемый снимок сессии — то, что видят LLM (структурным блоком) и все, кроме владельца."""

    agent: str
    session_id: str
    epoch: int
    started_at: float
    #: Поколение сессии: +1 на ``reset`` (новая сессия), ``replace_epoch`` (стоп) не трогает.
    #: ``session_id`` reset не меняет — по нему новую сессию не отличить (ADR-0175 §1.2).
    session_generation: int = 0
    scenes: Tuple[SceneFrame, ...] = ()
    voice: VoiceState = VoiceState()
    speaker: Optional[SpeakerRef] = None
    pending_ask: Optional[Ask] = None
    music: MusicStateRef = MusicStateRef()
    providers: Mapping[str, ProviderHealth] = field(default_factory=lambda: MappingProxyType({}))
    #: Звучит ли речь агента сейчас (``SpeechEvent started`` без ``finished/cancelled``) — канал громкости (§4.2).
    speaking: bool = False
    #: Последний канал громкости, который трогали (``knowledge.VOLUME_CHANNELS``): «громче» в тишине — он.
    volume_channel: str = "tts"
    #: Таблица вейков личности из профиля продукта (ADR-0167 Ш1б): ей правила снимают вейк с реплики (грамматика
    #: Tier-1, ответы на вопросы, перебивание). Ставит хост при создании сессии; ``None`` - хост не передал.
    wake_words: Optional[Tuple[str, ...]] = None
    #: Владельцы тулов продукта из профиля (ADR-0167 Ш1в, ``owners.TOOL_OWNERS``): по ним срез тулов агента
    #: (``agents.tools_for``). Ставит хост при создании сессии; ``None`` - хост не передал (умолчание ядра - без тулов).
    owners: Optional[Tuple[str, ...]] = None
    #: Автоматический раздел фактов собеседника виден до ``reset``; в новой сессии факты читаются явными тулами памяти.
    speaker_memory_visible: bool = True

    def top(self, kind: str) -> Optional[SceneFrame]:
        """Верхний кадр этого вида или ``None``."""
        return next((f for f in reversed(self.scenes) if f.kind == kind), None)

    @property
    def music_playing(self) -> bool:
        """Музыка звучит: играющий трек в снимке плеера или кадр диджея. Единственная проверка «играет» диалога v2:
        срез тулов, путь пения и ворота искажённого вейка (``address.decide_in_session``) читают её отсюда."""
        return self.top("DJ") is not None or self.music.state == "playing"


@dataclass(frozen=True)
class SessionChanged:
    """Событие владельца: что поменялось (имя owner-метода) и снимок после изменения."""

    change: str
    snapshot: SessionSnapshot


Listener = Callable[[SessionChanged], None]

#: TTL кадров по умолчанию: пользовательская тишина — 10 мин, вопрос «X, это ты?» — 15 с.
_DEFAULT_TTL_S: Mapping[Tuple[str, str], float] = MappingProxyType({
    ("Silence", "user"): float(kn.SILENCE_TTL_S),
    ("Identity", "code"): float(kn.IDENTITY_TTL_S),
    (kn.ALONE_SCENE, "user"): float(kn.ALONE_IDLE_S),
})


class Session:
    """Владелец сессии одного агента. Писать в неё может только код через эти методы."""

    def __init__(self, agent: str, clock: Callable[[], float] = time.monotonic,
                 session_id: Optional[str] = None, wake_words: Optional[Sequence[str]] = None,
                 owners: Optional[Sequence[str]] = None) -> None:
        """``session_id`` — имя сессии канала (телеграм: ``telegram:<chat_id>``, §9.2); ``None`` — новое uuid.
        ``wake_words`` — таблица вейков личности из профиля продукта (``profile.ProductProfile.wake_personality``),
        ``owners`` — владельцы тулов продукта (``profile.ProductProfile.owners``)."""
        if agent not in kn.AGENTS:
            raise ValueError(f"Session: agent must be one of {kn.AGENTS}, got {agent!r}")
        self._clock = clock
        self._listeners: List[Listener] = []
        self._snap = SessionSnapshot(agent=agent, session_id=session_id or uuid.uuid4().hex, epoch=0,
                                     started_at=clock(),
                                     wake_words=None if wake_words is None else tuple(wake_words),
                                     owners=None if owners is None else tuple(owners))
        #: Сколько раз за сессию уже отдали вопрос об имени этому собеседнику (A29). Не в снимке: модель это не решает.
        self.identity_asked: dict[str, int] = {}

    @property
    def snapshot(self) -> SessionSnapshot:
        return self._snap

    def now(self) -> float:
        """Время часов сессии (то же, по которому считается TTL кадров)."""
        return self._clock()

    def subscribe(self, listener: Listener) -> None:
        self._listeners.append(listener)

    def push_scene(self, kind: str, set_by: str, ttl_s: Optional[float] = None,
                   payload: Optional[Mapping[str, Any]] = None) -> SceneFrame:
        """Положить кадр; TTL по умолчанию — из :mod:`.knowledge` (тишина пользователя, вопрос личности). Кадр из
        ``knowledge.TOOL_ASK_CLOSED_BY`` (новый вопрос робота, тишина, оператор) снимает окна вопроса кода (тула и
        поездки, ``knowledge.CODE_ASK_SCENES``)."""
        if kind not in kn.SCENE_KINDS or set_by not in kn.SCENE_SETTERS:
            raise ValueError(f"push_scene: unknown kind/set_by {kind!r}/{set_by!r}")
        ttl = _DEFAULT_TTL_S.get((kind, set_by)) if ttl_s is None else ttl_s
        frame = SceneFrame(kind, set_by, None if ttl is None else self._clock() + ttl,
                           MappingProxyType(dict(payload or {})))
        scenes = _without_tool_ask(self._snap.scenes) if kind in kn.TOOL_ASK_CLOSED_BY else self._snap.scenes
        self._commit("push_scene", scenes=scenes + (frame,))
        return frame

    def pop_scene(self, kind: str, set_by: Optional[str] = None) -> Optional[SceneFrame]:
        """Снять верхний кадр вида ``kind``; ``set_by`` — только кадр этого автора (оператор не снимает тишину
        пользователя, и наоборот). Нечего снимать — ``None``, событие не шлётся."""
        scenes = list(self._snap.scenes)
        for i in range(len(scenes) - 1, -1, -1):
            if scenes[i].kind == kind and set_by in (None, scenes[i].set_by):
                frame = scenes.pop(i)
                self._commit("pop_scene", scenes=tuple(scenes))
                return frame
        return None

    def arm_scene(self, kind: str, ttl_s: float, payload: Optional[Mapping[str, Any]] = None) -> Optional[SceneFrame]:
        """Верхнему кадру вида ``kind`` задать TTL от сейчас и дополнить данные (кадр ждал события).
        Нет такого кадра — ``None``, событие не шлётся."""
        scenes = list(self._snap.scenes)
        for i in range(len(scenes) - 1, -1, -1):
            if scenes[i].kind == kind:
                merged = {**scenes[i].payload, **(payload or {})}
                scenes[i] = replace(scenes[i], ttl_until=self._clock() + ttl_s, payload=MappingProxyType(merged))
                self._commit("arm_scene", scenes=tuple(scenes))
                return scenes[i]
        return None

    def expire(self) -> Tuple[SceneFrame, ...]:
        """Снять кадры с истёкшим TTL (и вопрос, если истёк его кадр: ``Identity``, ``PerformAsk``)."""
        now = self._clock()
        gone = tuple(f for f in self._snap.scenes if f.ttl_until is not None and f.ttl_until <= now)
        if gone:
            asked = {"pending_ask": None} if any(f.kind in kn.ASK_SCENES for f in gone) else {}
            self._commit("expire", scenes=tuple(f for f in self._snap.scenes if f not in gone), **asked)
        return gone

    def reset(self, *, speaker_memory_visible: Optional[bool] = None) -> None:
        """Новая сессия разговора: эпоха + 1, стек и вопрос очищены; голос, собеседник, музыка, провайдеры
        и постоянные факты — не трогаются («забудь всё» ≠ «выключи музыку»). ``speaker_memory_visible`` задаёт
        автоматическую память в снимке новой эпохи; ``None`` сохраняет текущий режим для служебного сброса окна.
        Счётчик вопроса об имени (A29) сбрасывается: новая сессия — новый акт."""
        visible = self._snap.speaker_memory_visible if speaker_memory_visible is None else speaker_memory_visible
        self.identity_asked = {}
        self._commit(
            "reset",
            epoch=self._snap.epoch + 1,
            session_generation=self._snap.session_generation + 1,
            scenes=(),
            pending_ask=None,
            speaker_memory_visible=visible,
        )

    def replace_epoch(self) -> int:
        """Перебивание стопом (REPLACE, §6.2, ``interrupt.py``): эпоха + 1 — речь, ответ LLM и исходы действий
        прошлой эпохи больше не исполняются; сцены, вопрос и всё остальное — как были (это не новая сессия), кроме
        окон вопроса кода: после «стоп» «да» не подтверждает ни необратимое, ни предложенную поездку."""
        self._commit("replace_epoch", epoch=self._snap.epoch + 1, scenes=_without_tool_ask(self._snap.scenes))
        return self._snap.epoch

    def set_voice(self, requested: Optional[str] = None, applied: Optional[str] = None,
                  provider: Optional[str] = None) -> None:
        """Обновить голос: переданные поля заменяются, ``None`` — оставить как было."""
        old = self._snap.voice
        voice = VoiceState(requested if requested is not None else old.requested,
                           applied if applied is not None else old.applied,
                           provider if provider is not None else old.provider)
        self._commit("set_voice", voice=voice)

    def set_speaker(self, speaker: Optional[SpeakerRef]) -> None:
        if speaker is not None and speaker.name_state not in NAME_STATES:
            raise ValueError(f"set_speaker: name_state must be one of {NAME_STATES}")
        self._commit("set_speaker", speaker=speaker)

    def set_music(self, music: MusicStateRef) -> None:
        """Копия latched-снимка плеера (его пишет владелец плеера; сессия только помнит последний)."""
        self._commit("set_music", music=music)

    def set_pending_ask(self, ask: Optional[Ask]) -> None:
        """Вопрос робота словами модели. Новый вопрос снимает окна вопроса кода (тула и поездки): «да» после него —
        ответ ему, а не подтверждение удаления или поездки."""
        scenes = _without_tool_ask(self._snap.scenes) if ask is not None else self._snap.scenes
        self._commit("set_pending_ask", pending_ask=ask, scenes=scenes)

    def _commit(self, change: str, **fields: Any) -> None:
        self._snap = replace(self._snap, **fields)
        event = SessionChanged(change, self._snap)
        for listener in list(self._listeners):
            listener(event)


def _without_tool_ask(scenes: Tuple[SceneFrame, ...]) -> Tuple[SceneFrame, ...]:
    """Стек без окон вопроса кода (``knowledge.CODE_ASK_SCENES``): вопроса тула (``tool_ask``) и предложения поехать
    (``trip_ask``, rob_box_project#6159)."""
    return tuple(f for f in scenes if f.kind not in kn.CODE_ASK_SCENES)
