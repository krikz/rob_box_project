"""Планировщик ресурсов в ноде v1 (ADR-0150 §5.6, PR-7b #3699): сборка исполнителя тулов и корм снимка владельцев.

Функции модуля, а не методы ``DialogueNode`` (бюджет класса ADR-0145 не растёт): нода зовёт их из своих колбэков.
Снимок (:class:`rob_box_dialog.plan.resources.ResourceState`) кормят только события владельцев: ``SpeechEvent``
(tts_node), ``SoundEvent`` (sound_node), снимок ``/voice/music/state`` (плеер). Движение в v1 снимком не ведётся
(Nav2-результат нода не слушает): «стой» исполняет Tier-1 грамматика, «направо» во время песни — MERGE по таблице.

Выступление (PR-7c, :mod:`.perform_host`): его реплики видит только его хост (их ``SpeechEvent`` в снимок речи не
идут — пред-синтез без звука голос не занимает); колонку ``perform`` снимка ведут события блока
(``block_start``/``prediction``/``block_end``).
"""

from __future__ import annotations

import json
import time
from typing import Any, Optional

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Busy
from rob_box_dialog.plan.plan_events import PlanEvent
from rob_box_dialog.plan.runner import PlanRunner
from rob_box_dialog.turn import route_waits
from rob_box_dialog_msgs.msg import PlanEvent as PlanEventMsg
from rob_box_dialog_msgs.msg import SoundEvent, SpeechEvent

from rob_box_dialog_host.tts_voice_registry import (gender_of, known_provider, role_voices_for, tts_context_fields,
                                                    voices_for)

from . import clip_end, perform_ask, perform_host
from rob_box_dialog_host.music_player_state import parse_music_event
from .demand_timer import DemandTimer
from .perform_host import TICK_S, PerformHost
from .plan_tools import PlanToolExecutor
from .turn_context import tts_state

PLAN_EVENT_TOPIC = "/dialog/plan_event"
#: Фактический провайдер TTS (публикует tts_node после старта, фолбека и каждого синтеза).
TTS_PROVIDER_STATE_TOPIC = "/voice/tts/provider_state"
_SPEECH_KINDS = {getattr(SpeechEvent, n): n[5:].lower() for n in dir(SpeechEvent) if n.startswith("KIND_")}
_SOUND_KINDS = {getattr(SoundEvent, n): n[5:].lower() for n in dir(SoundEvent) if n.startswith("KIND_")}


def make_tool_executor(node: Any, provider_adapter: Any, on_tool: Any) -> PlanToolExecutor:
    """Исполнитель тулов личности под планом и хост выступления; ``PlanEvent`` — в ``/dialog/plan_event`` и логом."""
    pub = node.create_publisher(PlanEventMsg, PLAN_EVENT_TOPIC, 10)

    def publish(event: PlanEvent) -> None:
        msg = PlanEventMsg()
        msg.block_id, msg.turn_id, msg.epoch, msg.agent = event.block_id, event.turn_id, event.epoch, event.agent
        msg.kind, msg.segment_no, msg.after_block = event.code, event.segment_no, event.after_block
        msg.eta_ms, msg.synced, msg.reason = event.eta_ms, event.synced, event.reason
        msg.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)

    planner = PlanRunner(publish=publish, log=node.get_logger().info)
    executor = PlanToolExecutor(provider_adapter, planner, on_tool=on_tool)

    def perform_event(event: PlanEvent) -> None:
        """Событие выступления: колонка ``perform`` снимка (APPEND «а потом …» ждёт конца выступления) и публикация."""
        active = event.kind != "block_end"
        remaining = event.eta_ms / 1000.0 if event.kind == "prediction" else None
        if event.kind in ("block_start", "prediction", "block_end"):
            planner.state.on_block("perform", event.block_id, active, remaining)
            planner.changed()
        note_perform_end(node, event)
        planner.emit(event)

    _arm_chimera_abort(node)
    executor.performer = PerformHost(node, executor.execute_owned, lambda: getattr(node, "_loop", None),
                                     perform_event, kn.SPEECH_OUTPUT_LATENCY_MS, clock=lambda: _now(node),
                                     steady=lambda: _steady(node),
                                     playing=lambda: _foreign_music(node),
                                     on_ask=lambda title: perform_ask.open_window(node, title),
                                     speaking=lambda: "speech" in planner.state.busy(),
                                     on_start=lambda: ticker.wake())
    # Тик выступления — только пока оно идёт (#6604): в покое таймер стоит и не будит исполнитель ноды 10 раз в секунду.
    ticker = DemandTimer(executor.performer.tick, busy=lambda: performing(executor.performer))
    ticker.bind(node.create_timer(TICK_S, ticker.tick))
    return executor


def performing(host: PerformHost) -> bool:
    """Идёт выступление: блок есть и не кончился. Без блокировки хоста — его старт зовёт таймер под своей (#6604)."""
    block = host.block
    return block is not None and not block.ended


def _arm_chimera_abort(node: Any) -> None:
    """Стоп диалога обрывает крик Химеры: играет его нода звука, до неё доходит только топик.

    Сообщение — JSON ``{"abort": "chimera"}``, не голый ``STOP``: тот закрывает голосовой стрим рации.
    """
    from std_msgs.msg import String

    pub = node.create_publisher(String, "/voice/sound/stop", 10)

    def publish() -> bool:
        msg = String()
        msg.data = json.dumps({"abort": "chimera"})
        pub.publish(msg)
        return True

    node.publish_chimera_abort = publish


def note_perform_speech(node: Any, host: Any, kind: str, speech_id: str, spoken_chars: int) -> str:
    """Конец реплики выступления — в журнал хода (n808): «повтори» берёт то, что человек слышал.

    ``SpeechEvent`` текста не несёт, его знает хост (:func:`perform_host.heard`). Пред-синтез и старт не пишутся:
    звука ещё не было. Реплики чата и ноды без движка — ``""``.
    """
    if kind not in ("finished", "cancelled"):
        return ""
    from .perform_host import heard as heard_line  # noqa: PLC0415

    line = heard_line(host, speech_id, spoken_chars)
    if line is None:
        return ""
    turn_id, text, chars = line
    from rob_box_dialog.turn_log import note_heard  # noqa: PLC0415 — журнал хода, не планировщик

    engine = getattr(node, "_engine", None)
    said = note_heard(engine.log, turn_id, speech_id, text, chars) if engine is not None else ""
    chats = getattr(node, "_chats", None)
    if chats is not None:
        chats.note_heard(turn_id, speech_id, text, chars)
    return said


def note_perform_end(node: Any, event: PlanEvent) -> None:
    """Конец выступления - журналу ходов движка dialog v2 (#3973): просьба «расскажи сказку» закрыта исходом, и LLM не
    исполняет её заново на чужую реплику. Выступление на роботе одно - и у Личности, и у пульта чата Telegram
    (``chats.ChatTurns``, #4142 п.2): его запись «идёт» закрывается и в окне каждого чата, иначе модель чата видела
    «выступление идёт», пока ход не выпадал из окна. У ноды без движка (v1) выступления в журнал не пишутся."""
    if event.kind != "block_end":
        return
    engine = getattr(node, "_engine", None)
    if engine is not None:
        engine.log.performance_ended(event.turn_id, event.reason, event.segment_no)
    chats = getattr(node, "_chats", None)
    if chats is not None:
        chats.performance_ended(event.turn_id, event.reason, event.segment_no)


def _foreign_music(node: Any) -> str:
    """Что играет сейчас (трек, сет) — описание для вопроса «выключить и зачитать?» (О9′): короткое из фактов трека
    (``brief``: «название», стиль, темп - без номера и метки заказа, #4060), без него - ``title``; тишина — ``""``."""
    player = getattr(node, "_music_player_state", None)
    if player is None or not (player.is_playing() or player.dj):
        return ""
    info = player.dj_info or {}
    return str(info.get("brief") or info.get("title") or "музыка")


def on_tts_provider_state(node: Any, msg: Any) -> None:
    """``/voice/tts/provider_state`` (JSON ``{"provider": …}`` от tts_node) → фактический провайдер TTS для каталога
    голосов (``turn_context.tts_state``). Выступлению провайдер не нужен: такт едет в реплике, паузы ставит адаптер
    голоса (ADR-0160 §2.2, #4241).
    Принимается только провайдер из каталога реестра: ``prefetch`` (#4024) факт не затирает — иначе каталог голосов
    пуст и голоса сегментов сказки не сверяются.

    Вместе с провайдером запоминается голос РОБОТА у него (``robot_voice`` - выбор владельца голоса, #5819): после
    пересоздания контейнера ``tts_node`` восстанавливает выбор владельца из файла, а новая сессия диалога о нём не
    знает. Поле ``voice`` того же сообщения не читается: это голос последней реплики, у роли сказки он свой (#4045)."""
    try:
        payload = json.loads(msg.data or "{}") or {}
        provider = known_provider(payload.get("provider"))
        voice = str(payload.get("robot_voice") or "")
    except (ValueError, TypeError, AttributeError):
        return
    if provider:
        node._actual_tts_provider = provider
        node._robot_voice_told = (provider, voice)


def _now(node: Any) -> float:
    """Время выступления — ROS-часы ноды (стенные, как ``SpeechRequest.at`` и ``beat_at`` плеера)."""
    return node.get_clock().now().nanoseconds / 1e9


def _steady(node: Any) -> float:
    """Часы, что не прыгают: по ним выступление видит, что стенные переставили. В симуляторе временем правит ``/clock`` — идёт
    в своём темпе и встаёт на паузу, с монотонными его не сверяют: это часы самой ноды."""
    return _now(node) if getattr(node.get_clock(), "ros_time_is_active", False) else time.monotonic()


def _planner(node: Any) -> Any:
    return getattr(getattr(node, "_tool_executor", None), "planner", None)


def performer(node: Any) -> Optional[PerformHost]:
    """Хост выступления ноды (``None`` — исполнителя тулов нет)."""
    return getattr(getattr(node, "_tool_executor", None), "performer", None)


def recited(node: Any) -> Optional[str]:
    """Текст последнего выступления для тулов хода (:func:`.perform_host.recited`)."""
    return perform_host.recited(performer(node))


def begin_turn(node: Any, user_input: str) -> None:
    """Tier-1 плана по словам человека этого хода («а потом …»)."""
    planner = _planner(node)
    if planner is not None:
        planner.begin_turn(user_input, getattr(node, "_wake", None))


def on_speech(node: Any, msg: SpeechEvent) -> None:
    kind = _SPEECH_KINDS.get(int(msg.kind), "")
    host = performer(node)
    if host is not None and host.owns(msg.speech_id):
        host.on_speech(kind, msg.speech_id, int(msg.duration_ms), int(msg.spoken_chars))
        note_perform_speech(node, host, kind, msg.speech_id, int(msg.spoken_chars))
        return
    planner = _planner(node)
    if planner is None:
        return
    planner.state.on_speech(
        kind, msg.speech_id, turn_id=msg.turn_id, epoch=int(msg.epoch),
        text_len=int(msg.text_len), duration_ms=int(msg.duration_ms), spoken_chars=int(msg.spoken_chars),
        seconds=float(msg.seconds))
    planner.changed()


def on_sound(node: Any, msg: SoundEvent) -> None:
    """``SoundEvent`` владельца звука: снимку плана - занят ли звук, журналу хода - конец клипа, что шёл (#5748)."""
    kind = _SOUND_KINDS.get(int(msg.kind), "")
    planner = _planner(node)
    if planner is not None:
        planner.state.on_sound(kind, msg.request_id)
        planner.changed()
    clip_end.on_sound(node, kind, msg.request_id, msg.reason)


def on_music(node: Any, snapshot: Any) -> None:
    """Снимок плеера: играет ли трек и сколько осталось (``stops_at`` конечного трека, по стенным часам)."""
    planner = _planner(node)
    if planner is None or snapshot is None:
        return
    now = time.time()
    stops_at = getattr(snapshot, "stops_at", None)
    planner.state.on_music(bool(snapshot.is_playing(now)), str(getattr(snapshot, "track_id", "") or ""),
                           remaining_s=None if stops_at is None else max(0.0, float(stops_at) - now))
    planner.changed()


def on_music_event(node: Any, msg: Any) -> None:
    """``/voice/music/event`` — выступлению: события его подложки и ``started`` любой музыки. ``ts`` события идёт
    вместе с полями: песня или пьеса, вставшая раньше чтения, чтению не помеха, позже — чтение ей уступает."""
    host = performer(node)
    event = parse_music_event(getattr(msg, "data", None))
    if host is not None and event is not None:
        host.on_music_event(event.event, event.track_id, {"ts": event.ts, **event.fields})


#: Род речи робота, когда пол голоса неизвестен (голос вне каталога) или средний: РОББОКС - «он» (фразы кода -
#: «Приехал.», «Повернулся.»).
SPEECH_GENDER_DEFAULT = "male"


def speech_gender(node: Any) -> str:
    """Раздел ``speech_gender`` снимка хода: в каком роде робот говорит о себе («я сделал» / «я сделала») - по полу
    звучащего голоса робота (:func:`robot_voice`, ``gender_of`` каталога голосов), как задумано в #3696: решает код,
    не модель по имени голоса. Подсказка модели велит брать род отсюда, а раздел пропал вместе с путём v1 (#4359,
    04.11.2026) - модель угадывала: сцена владельца 18.12.2026 07:20Z, голос «Весельчак» (мужской) - «я видела», «я
    приехала, понаблюдала». Пол неизвестен или средний - :data:`SPEECH_GENDER_DEFAULT`."""
    provider, fallback = tts_state(node)
    gender = gender_of(provider, robot_voice(node, provider, fallback))
    return gender if gender in ("male", "female") else SPEECH_GENDER_DEFAULT


def robot_voice(node: Any, provider: str, fallback: str) -> str:
    """Голос РОБОТА сейчас - им звучит рассказчик выступления (реплики с пустым ``voice``, #4084), и роль не должна
    звучать так же (#4045). Нода v2 не хранит ``_actual_tts_voice`` (его пишет только v1), а ``tts_state`` без него
    отдавал голос провайдера по умолчанию, не тот, что робот применил по ``set_voice``: герой сказки получал голос
    рассказчика. Голос робота знает сессия (``session.voice``: ответ владельца голоса на ``set_voice``, подмена голоса
    сегмента выступления её не меняет - ``dialog_node.robot_voice_changed``). Сессия голоса ещё не знает (она новая:
    контейнер пересоздан, а владелец восстановил прежний выбор из файла) - голос робота, который владелец назвал в
    ``/voice/tts/provider_state`` (:func:`on_tts_provider_state`, #5819). Голос другого провайдера (звучит уже
    запасной после сбоя основного) каталога звучащего не касается - тогда ``fallback`` (``tts_state``: факт v1 или
    голос провайдера по умолчанию). У ноды без сессии (v1) - тоже он."""
    voice = getattr(getattr(getattr(node, "_session", None), "snapshot", None), "voice", None)
    applied = getattr(voice, "applied", None)
    if applied and getattr(voice, "provider", None) in (None, "", provider):
        return str(applied)
    told_provider, told_voice = getattr(node, "_robot_voice_told", None) or ("", "")
    if told_voice and told_provider == provider:
        return told_voice
    return fallback


def tts_context(node: Any) -> dict:
    """Раздел ``tts_context`` снимка хода (#4370, ADR-0148): звучащий провайдер и голос робота с именем для людей из
    реестра. Голос - :func:`robot_voice` (ответ владельца на ``set_voice``), провайдер - :func:`tts_state`. Скорости и
    тона здесь нет: хозяин их не публикует, придумывать их нельзя."""
    provider, fallback = tts_state(node)
    return tts_context_fields(provider, current_voice=robot_voice(node, provider, fallback))


def on_the_way(node: Any) -> bool:
    """Робот в пути у голосового агента: тул поездки Личности ещё не ответил (``V2Ports.trips_in_flight`` -
    ``Executor.trips``, #5524) или робот стоит на остановке маршрута, с которой поедет дальше (``turn.route_waits``,
    ADR-0165 §9.2): «дальше поеду в аудиторию» там - правда. Портов и движка ещё нет (старт ноды) или у портов нет
    такого порта - ``False``."""
    ask, engine = getattr(getattr(node, "_ports", None), "trips_in_flight", None), getattr(node, "_engine", None)
    return bool(callable(ask) and ask()) or (engine is not None and route_waits(engine))


def perform_busy(node: Any, driving: bool = False) -> Busy:
    """Что занято для валидатора команды: идущее выступление, его ACTIVE-сегмент (``edit_pending``) и роли с голосами
    (``Busy.cast``: правка их не перекрашивает), и каталог голосов РОЛЕЙ с полом — русские голоса звучащего провайдера
    без рассказчика (голос робота, :func:`robot_voice`; голоса каста марафона нерусские и в каталог ролей не входят,
    :func:`role_voices_for`, #3998, #4084): из него код даёт голос роли выступления (``rob_box_dialog.cast``).
    Голос реплики ``voice`` сверяется не с ролями, а с каталогом провайдера (``Busy.voice_catalogue``,
    :func:`voices_for`, #5103): явно названный голос из каталога принимается, роли от этого не растут.
    ``driving`` - робот в пути (:func:`on_the_way`): тогда «Еду к точке …» в речи - правда, а не слова без действия
    (``Busy.driving``, #5524). Его даёт тот, кто собирает мост агента: признак у каждого агента свой."""
    host = performer(node)
    provider, fallback = tts_state(node)
    voices = tuple(role_voices_for(provider, robot_voice(node, provider, fallback)))
    return Busy(active_segment=None if host is None else host.active_segment, voices=voices,
                voice_catalogue=tuple(voices_for(provider)),
                voice_genders=tuple((voice, gender_of(provider, voice)) for voice in voices),
                cast=tuple((getattr(host, "cast", None) or {}).items()), driving=driving)


__all__ = ["PLAN_EVENT_TOPIC", "TTS_PROVIDER_STATE_TOPIC", "begin_turn", "make_tool_executor",
           "note_perform_end", "note_perform_speech", "on_music", "on_music_event", "on_sound", "on_speech",
           "on_the_way", "on_tts_provider_state", "perform_busy", "performer", "recited", "robot_voice",
           "speech_gender", "tts_context"]
