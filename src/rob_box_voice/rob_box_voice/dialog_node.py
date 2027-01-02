"""dialog_node — тонкий ROS-хост диалога v2 (ADR-0150 §2.2, §3; PR-8 ч.8e2 #3702).

Стартует из launch (``rob_box_core.dialog_engine.launch_nodes``); нода v1 удалена в PR-15 (#3711). Вся логика хода —
``rob_box_dialog`` (``address → grammar → context → LLM → command →
Executor → respond``, :class:`rob_box_dialog.turn.TurnEngine`); транспорт — ``core.dialog_v2_ports`` (дорога
исполнения v1: LLM-цепочка с мостом команд, MCP-тулы под планировщиком ресурсов). Здесь — только ROS:

* подписки: ``/voice/stt/utterance`` (реплика → адресация → ход), ``/voice/speaker/result`` (собеседник),
  ``/voice/speech/event`` (окно озвученного, план, «говорю»), ``/voice/sound/event`` (план), ``/voice/music/state`` и
  ``/voice/music/event`` (снимок плеера, подложка выступления), ``/voice/providers/state`` (доска провайдеров),
  ``/dialog/interrupt_request`` (ясный стоп рвёт речь эпохи и ход в полёте), ``/dialog/chat/stop`` (кнопка чата) и
  ``/dialog/intent`` (движение остановили не отсюда) — ``core.chat_stop``; сервис ``/dialog/control``
  (hold/resume/reset), ``/vision/hailo/events`` (встреча лицом и ``FaceSightings``, ``core.dialog_v2_parity``, #3912),
  ``/dialog/later`` и ``/dialog/later/list`` (дела на потом: чей срок подошёл и что запланировано, ADR-0182);
* публикации: latched ``/dialog/session``, ``/dialog/turn_event`` и рефлексы, ``/dialog/intent``, ``/dialog/plan_event``
  (через ``plan_host``), ``/dialog/met`` (кто рядом - делам до встречи, ``core.meet_feed``), речь — ``speech_client``;
  ``ActionRequest`` не публикуется (подписчика нет, см. ports);
* latched ``/voice/llm_status`` и ``/voice/wake_words`` (экран ТАРС, #3912);
* таймеры: стартовая фраза (один раз), TTL кадров сцен (1 с), переиздание состояния LLM-провайдеров (2 с);
  дедлайн хода — в ``turn.py``.

Телеграм (PR-12a #3706, ADR-0150 §9.2): реплика ``Utterance source=telegram`` — не вход Личности, а ход
телеграм-агента своего чата (``rob_box_dialog.chats``: сессия ``telegram:<chat_id>``, своя история и LLM-цепочка
``telegram_*``); ответ и фразы об исходе — ``DialogOutput`` в ``/dialog/output`` (его читает ``telegram_node``).
Чат — пульт робота (#4040, :class:`RobotRemote`): выступление и ответ лицом агента чата исполняет Личность в своей
эпохе, в чат — фраза кода об исполнении (лицо в тишине Личности не показывается — фраза о причине, #4142). Путь пения
и реестр голосов у чата те же, что у Личности, музыка в его сессии — музыка робота (#4142).

Ответ-цитата и «стоп» чата (#4243, договор — ``core.chat_reply``): реплика из чата несёт в ``utterance_id`` ссылку
на сообщение человека, и каждый ``DialogOutput`` её хода уходит с этой ссылкой в ``speech_id``; конец хода —
``DialogOutput kind=turn_end``. Подписка ``/dialog/chat/stop`` (кнопка «стоп» в чате) отменяет идущий и ждущие ходы
чата тем же путём, что перебивание отменяет ход Личности, и отвечает фразой кода ``kind=stopped``; вместе с ходами
гаснут озвучки и вереницы чата и поездка, которую он начал (#3868, ``core.chat_stop``). Ясный стоп словами
(«стоп», «стой»; их же шлют ``/stop`` и кнопка меню) делает то же и ставит ход стопа: движение гасит он (#7002).

Перебивание (PR-9 #3703, ``rob_box_dialog.interrupt``): ясный стоп — с ``/dialog/interrupt_request`` (ранний
сегмент STT) или с адресованной реплики — отменяет речь эпохи (граница по слову) и все хода в полёте: отмена задачи
хода доходит до ``await`` LLM-провайдера, HTTP-запрос закрывает его клиент. Ход стопа (Tier-1) кладёт эпоху + 1.
Не стоп во время хода — новый ход ждёт конца текущего (APPEND), речь не рвётся.

Текст ходов на диск — только в e2e-БД вне ``/data`` (непустой ``e2e_db_path``, ``rob_box_dialog.e2e_events``; #3904).
Журнал смены (#4076, ``rob_box_dialog.shift_log``) — в памяти: приходы из сессии и встречи, треки плеера, исходы хода.
"""

from __future__ import annotations

import asyncio
import contextlib
import contextvars
import functools
import json
import logging
import threading
import time
import uuid
from types import MappingProxyType, SimpleNamespace
from typing import Any, Awaitable, Callable, Dict, List, Mapping, Optional, Sequence, Tuple

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rob_box_mcp_tools.ros_exit import shutdown_rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, String

from rob_box_core import speech_client
from rob_box_core.e2e_mode import E2EModeFollower
from rob_box_core.provider_publisher import make_publisher, publish_provider_states
from rob_box_core.speaker_wire import speaker_result_to_payload
from rob_box_core.tools_db import TOOLS_E2E_DB_DEFAULT, tools_db_path
from rob_box_dialog import face_group
from rob_box_dialog import knowledge as kn
from rob_box_dialog import stop_talk
from rob_box_dialog.address import (
    ASK_REPLY,
    BARE_WAKE,
    HELD,
    Addressed,
    NotAddressed,
    decide_in_session,
    heard_from,
    log_label,
    person_ref_from,
)
from rob_box_dialog.backlog import Backlog
from rob_box_dialog.chats import LOG_MARK as CHAT_LOG_MARK
from rob_box_dialog.chats import PROGRESS_KIND, ChatPorts, ChatTurns, channel_ref
from rob_box_dialog.e2e_events import open_events
from rob_box_dialog.execute import transport_timeouts
from rob_box_dialog.interrupt import TurnsInFlight, on_interrupt
from rob_box_dialog.later import heard as later_due
from rob_box_dialog.memory import profiled_person
from rob_box_dialog.music_state import MusicStateMemory, music_ref
from rob_box_dialog.pickup_parties import rights_speaker
from rob_box_dialog.prompts import personality_prompt, telegram_prompt
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.scenes import HOLD, RESET, RESUME, SceneDirector, apply_control
from rob_box_dialog.session import SceneFrame, Session
from rob_box_dialog.shift_log import ShiftLog
from rob_box_dialog.speaker_adapter import confident_name, named_self, speaker_ref
from rob_box_dialog.turn import TurnEngine, host_sections, name_answered, note_late, say_late
from rob_box_dialog.turn_log import TurnLog
from rob_box_dialog.voice_warmth import WarmVoices
from rob_box_dialog.way_back import WayBack
from rob_box_dialog.window_reset import REASON_E2E_OFF, REASON_E2E_ON, reset_if_idle
from rob_box_dialog_host.dialog_v2_ports import CallCounter, V2Ports, assemble_llm
from rob_box_dialog_host.later_registry import LaterRegistry
from rob_box_dialog_host.later_turns import LaterTurns
from rob_box_dialog_host.map_item_registry import MapItemRegistry
from rob_box_dialog_host.music_player_state import MUSIC_EVENT_TOPIC, MUSIC_STATE_TOPIC, parse_music_state
from rob_box_dialog_host.now_section import now_section, robot_zone
from rob_box_dialog_host.speaker_memory import SpeakerMemory
from rob_box_dialog_host.tts_voice_registry import robot_default_voice
from rob_box_dialog_host.people_registry import PeopleRegistry
from rob_box_dialog_host.robot_pose import RobotPose
from rob_box_dialog_host.trip_confirm_store import TripConfirmStore
from rob_box_dialog_host.trip_left import TripLeft
from rob_box_dialog_host.waypoint_registry import WaypointRegistry
from rob_box_dialog_msgs.msg import DialogOutput
from rob_box_dialog_msgs.msg import Intent as IntentMsg
from rob_box_dialog_msgs.msg import (
    InterruptRequest,
    ProviderStateArray,
    SessionState,
    SoundEvent,
    SpeakerResult,
    SpeechEvent,
)
from rob_box_dialog_msgs.msg import Utterance as UtteranceMsg
from rob_box_dialog_msgs.srv import DialogControl
from rob_box_llm.provider import LLMSettings
from rob_box_mcp_tools.voice_request import REQUEST_TOPIC as VOICE_REQUEST_TOPIC
from rob_box_voice.core import alone_feed, call_response, long_speech_face
from rob_box_voice.core.known_piece_port import robot_knows
from rob_box_voice.core.sound_answer import SoundAnswerGate, SpeechAsClip, _session_generation, default_manifest
from rob_box_voice.observability import is_metrics_enabled, start_metrics_server

from . import robot_profile
from .core import chat_reply
from .core import dialog_v2_parity as parity
from .core import early_answer, echo_window, greeting_window, identity_question, meet_feed, mind_feed, plan_host, task_board
from .core import registry_feeds
from .core.backlog_voice import note_backlog_voice
from .core.chat_stop import TurnSteps, interrupt_chat, on_chat_stop, on_motion_stop
from .core.dialog_metrics import llm_metrics, record_interrupt
from .core.provider_reporter import ProviderStateReporter, on_provider_states, reporter_context
from .core.turn_context import tts_voices
from .core.utterance_speaker import UtteranceSpeakerRegistry, settle_speaker

#: ``DialogControl.Request.ACTION_*`` -> действие :func:`rob_box_dialog.scenes.apply_control`.
_CONTROL_ACTIONS = {
    DialogControl.Request.ACTION_HOLD: HOLD,
    DialogControl.Request.ACTION_RESUME: RESUME,
    DialogControl.Request.ACTION_RESET: RESET,
}
_LATCHED = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def declare_params(node: Any) -> None:
    """Параметры ноды (``dialog_node.yaml``; ключи API — из окружения, как у ``dialog_node``)."""
    node.declare_parameter("metrics_port", 9100)  # Prometheus-экспортер (#4328); 0 - выключен
    node.declare_parameter("llm_providers", "deepseek,minimax")
    # Профиль продукта (ADR-0167 Ш1б): робот без своего профиля не стартует - нейтральных умолчаний ядра (вейк
    # выключен, персона без имени) роботу нельзя, он отвечал бы на каждую фразу мастерской. Промпт Личности - основа
    # ядра с персоной профиля (Ш1б-3), своего файла промпта у Личности нет.
    node.declare_parameter("profile_path", robot_profile.path())  # /config/assistant.yaml (env ROB_BOX_PROFILE)
    node.declare_parameter("temperature", 0.0)
    node.declare_parameter("max_tokens", 0)
    # Номинальный провайдер TTS, пока tts_node не сказал фактический (паузы MiniMax выступления, #3901).
    node.declare_parameter("tts_provider", "minimax")
    node.declare_parameter("e2e_db_path", "")
    # Телеграм-агент (§9.2, PR-12a): своя цепочка; значения — бывшие мёртвые llm_* telegram_bot.yaml (V27). Промпт -
    # основа ядра с именем продукта из профиля (ADR-0167 Ш1б-4), своего файла промпта у телеграма нет.
    node.declare_parameter("telegram_llm_providers", "deepseek,minimax")
    node.declare_parameter("telegram_temperature", 0.7)
    node.declare_parameter("telegram_max_tokens", 0)
    # Стартовая фраза (#1003, перенос v1 #3912): через N с после старта; 0 — выкл; пустой текст — случайная фраза.
    node.declare_parameter("startup_greeting_sec", kn.STARTUP_GREETING_DELAY_S)
    node.declare_parameter("startup_greeting_text", "")
    # Память встреч лицом (rob_box_dialog.meeting, seen_file): «когда видели» знакомых переживает перезапуск ноды.
    # Пустой путь - память только в процессе: каждый перезапуск - «давно не виделись» каждому знакомому.
    node.declare_parameter("meeting_seen_file", "")
    # «Робот помнит собеседника» (#3919, core/speaker_memory.py): профиль - harness_voice.db (шов note_seen, как у v1),
    # факты - voice_facts БД инструментов, куда пишет memory_save; в e2e - e2e-БД фактов MCP. Пути фактов по умолчанию -
    # из rob_box_core.tools_db, те же, что у mcp_server (#4082); в YAML их нет. Пустой путь - этой части нет.
    node.declare_parameter("sqlite_db_path", "")
    node.declare_parameter("voice_facts_db_path", tools_db_path())
    node.declare_parameter("e2e_voice_facts_db_path", TOOLS_E2E_DB_DEFAULT)
    # Выбиратель пути пения (#4079) — тот же режим, что у пути музыки: значение ``mcp_server.music_chooser`` передаёт
    # launch (``rob_box_core.dialog_engine.shared_params``); пусто — умолчание ``chooser_model`` (цепочка).
    node.declare_parameter("music_chooser", "")
    # Каталог файлов режима «отвечай звуками». Пустой — криков нет, робот отвечает словами.
    node.declare_parameter("sound_answer_clip_dir", "")
    # Спрашивать ли перед поездкой («не переспрашивай», «всегда спрашивай», ADR-0165 §9.3): где режим переживает
    # перезапуск. Пустой путь - помнит до него.
    node.declare_parameter("trip_confirm_file", "")


def wire_sound_answer(node: Any) -> SpeechAsClip:
    """Режим «отвечай звуками»: речь хода в режиме уходит криком на штатный ``/voice/sound/trigger``.

    «Обычным голосом» снимает режим до хода; фразу об этом уже скажет ``set_voice``, второй реплики нет.
    Имена, которые звуком не подменяются, диалог отдаёт сам (:func:`sound_answer_names`).
    """
    pub = node.create_publisher(String, "/voice/sound/trigger", 10)

    def publish(payload: str) -> None:
        msg = String()
        msg.data = payload
        pub.publish(msg)

    gate = SoundAnswerGate(
        default_manifest(),
        str(node.get_parameter("sound_answer_clip_dir").value or ""),
        name_source=lambda: sound_answer_names(node),
    )
    clip = SpeechAsClip(gate, node._ports.say, publish, node._session, lambda line: node.get_logger().info(line))
    node._ports.say = clip
    node._sound_stop_pub = node.create_publisher(String, "/voice/sound/stop", 10)
    return clip


def sound_answer_names(node: Any) -> Tuple[str, ...]:
    """Имена, известные диалогу сейчас: собеседник снимка и уверенно узнанные голоса фраз.

    Тот же источник, что у гейта ``register_speaker``: имя снимка сессии (``known_speaker_name``
    читает его же) и :func:`confident_name` по биометрии каждой ещё живой фразы. Список читается
    в момент решения, не на старте ноды: имя, узнанное позже, клипом уже не подменяется.
    """
    names = []
    speaker = getattr(getattr(getattr(node, "_session", None), "snapshot", None), "speaker", None)
    if getattr(speaker, "name", None):
        names.append(str(speaker.name))
    names.extend(_confident_voice_names(getattr(node, "_speakers", None)))
    return tuple(dict.fromkeys(name for name in names if name))


def _confident_voice_names(registry: Any) -> Tuple[str, ...]:
    """Имена, под которыми биометрия уверенно узнала ещё живые фразы. Реестра нет — имён нет."""
    results = getattr(registry, "_results", None)
    if not isinstance(results, dict):
        return ()
    lock = getattr(registry, "_lock", None)
    with lock if lock is not None else contextlib.nullcontext():
        voices = tuple(results.values())
    return tuple(name for name in (confident_name(voice) for voice in voices) if name)


def _prefix(agent: str) -> str:
    """Префикс параметров агента: у Личности его нет (``llm_providers``), у телеграма — ``telegram_``."""
    return "" if agent == kn.AGENTS[0] else f"{agent}_"


def _settings(node: Node, prefix: str = "") -> Optional[LLMSettings]:
    temperature = float(node.get_parameter(f"{prefix}temperature").value or 0.0)
    max_tokens = int(node.get_parameter(f"{prefix}max_tokens").value or 0)
    if temperature <= 0 and max_tokens <= 0:
        return None
    return LLMSettings(temperature=temperature or None, max_tokens=max_tokens or None)


def start_metrics(node: Any) -> bool:
    """Prometheus-экспортер ноды на порту ``metrics_port`` (#4328, 9100; 0 - выключен), как у tts/stt/audio."""
    port = int(node.get_parameter("metrics_port").value or 0)
    if port <= 0 or not is_metrics_enabled():
        return False
    started = start_metrics_server(port)
    if started:
        node.get_logger().info(f"📊 dialog metrics server listening on :{port}/metrics")
    else:
        node.get_logger().warning(f"📊 dialog metrics port {port} not bound (busy or prometheus_client missing)")
    return started


def agent_prompt(node: Any, agent: str) -> str:
    """Основа системного промпта агента - из данных ядра и профиля робота (``node.product_profile``, ADR-0167): у
    Личности - основа с персоной (Ш1б-3), у телеграма - основа чата с именем продукта (Ш1б-4)."""
    if agent == kn.AGENTS[0]:
        return personality_prompt(node.product_profile.persona)
    return telegram_prompt(node.product_profile.name)


def build_llm(node: Any, counter: CallCounter, agent: str = kn.AGENTS[0]) -> tuple:
    """LLM-цепочка v2 агента: тот же ``build_llm_chain``, все провайдеры — в режиме команд моста (валидатор знает
    агента), вызовы считаются. У каждого агента своя цепочка — своё здоровье провайдеров."""
    prefix = _prefix(agent)
    raw = str(node.get_parameter(f"{prefix}llm_providers").value)
    return assemble_llm(
        raw.split(","),
        counter,
        prompt=agent_prompt(node, agent),
        settings=_settings(node, prefix),
        agent=agent,
        log=node.get_logger().info,
        # «в пути» - только у Личности: поездки чата и пульта её исполнитель не видит, им признак не даётся (#5524)
        busy=lambda: plan_host.perform_busy(node, driving=agent == kn.AGENTS[0] and plan_host.on_the_way(node)),
        owners=node.product_profile.owners,
    )


#: Скрытый контекст хода для MCP-тулов (``llm_adapter.TURN_CONTEXT_ARGS``): ``heard_text`` — реплика хода (опора
#: слотов ``request_music``/``dj_set``/``generate_music``, #4013), ``utterance_id`` — её id и ``self_intro_name`` /
#: ``known_speaker_name`` — как человек назвал себя и кем голос уверенно узнан (гейт ``register_speaker``, #2925;
#: :func:`voice_turn_context`). Задача хода ставит его себе (:func:`in_tool_turn`); вызов тула идёт в копии её
#: контекста (``Executor`` → ``asyncio.ensure_future`` → ``asyncio.to_thread``): ход Личности и ход чата Telegram не
#: путают реплики.
_TOOL_TURN: "contextvars.ContextVar[Mapping[str, Any]]" = contextvars.ContextVar(
    "dialog_v2_tool_turn", default=MappingProxyType({})
)


def tool_turn_context() -> Mapping[str, Any]:
    """Контекст хода, в котором идёт вызов тула (``LLMToolCallAdapter.turn_context``); вне хода — пусто. Значение-вызов
    (``voice_turn_context``: биометрия фразы приходит, пока идёт LLM) читается сейчас, в момент вызова тула; ещё не
    известное — ключа нет."""
    context: Dict[str, Any] = {}
    for key, value in _TOOL_TURN.get().items():
        now = value() if callable(value) else value
        if now is not None or not callable(value):
            context[key] = now
    return context


async def in_tool_turn(context: Mapping[str, Any], work: Awaitable[Any]) -> Any:
    """Работа хода (задача asyncio) с её контекстом тулов: реплика и её id едут в вызовы тулов этого хода."""
    _TOOL_TURN.set(MappingProxyType(dict(context)))
    return await work


def voice_turn_context(
    speakers: Any, uid: str, text: str, wake_words: Optional[Sequence[str]] = None, named: str = ""
) -> Dict[str, Any]:
    """Контекст хода голосом для MCP-тулов (``tool_turn_context``): реплика и её id, а для гейта ``register_speaker``
    (#2925, ADR-0127 §8) - как человек назвал себя в реплике (``self_intro_name``, код по её словам) и кем голос ЭТОЙ
    реплики уверенно узнан (``known_speaker_name``, из реестра биометрии по ``utterance_id``, читается при вызове тула:
    биометрия приходит, пока идёт LLM). Без этого гейт в v2 молчал и «запомни, что Саша любит чай» голосом Нины
    переименовывало бы живой профиль (#4054). Ход чата Telegram ключей гейта не получает: диктора-голоса у него нет.
    ``named`` - имя в ответ на «Как тебя зовут?» дел на потом: голое «Саша» - тоже представление (ADR-0182)."""
    context: Dict[str, Any] = {"utterance_id": uid or None, "heard_text": text}
    intro = named_self(text, wake_words=wake_words) or named
    if intro:
        context["self_intro_name"] = intro
    if uid:
        context["known_speaker_name"] = functools.partial(_voice_name, speakers, uid)
    return context


def recited_context(node: Any) -> Dict[str, Any]:
    """``recited`` — что робот читает или только что прочёл: «спой хором эту песню» — об этом (#5542). Смотрится при
    вызове тула: к тому времени чтение уже остановлено, а текст его ещё помнится."""
    return {"recited": functools.partial(plan_host.recited, node)}


def _voice_name(speakers: Any, uid: str) -> Optional[str]:
    """Имя, под которым биометрия уверенно узнала голос фразы ``uid``; результата нет или голос не уверенный - ``None``."""
    return confident_name(speakers.peek(uid))


def publish_seconds(pub: Any, seconds: float) -> None:
    """Событие окна ответа (``echo_window.REPLY_WINDOW_TOPIC``, #4509): окно открыто ещё ``seconds``, ``0`` — закрыто."""
    msg = Float32()
    msg.data = float(seconds)
    pub.publish(msg)


def robot_voice_changed(msg: Any) -> bool:
    """``voice_changed`` сменил голос РОБОТА (#4045): событие владельца голоса — ответ на ``set_voice``/возврат голоса
    сцены (``speech_client.VOICE_OWNER_AGENT``, без реплики). Подмена голоса одной реплики или сегмента выступления (у
    события есть ``speech_id``: голос роли сказки недоступен, #4043) голос робота не меняет и в ``session.voice`` не
    идёт."""
    return msg.agent == speech_client.VOICE_OWNER_AGENT and not msg.speech_id


def late_outcome(engine: TurnEngine, say: Callable[[ActionResult], Any], result: ActionResult) -> None:
    """Поздний итог действия (``Executor.on_late``, #3960) у любого агента: журнал хода — правда владельца вместо
    прежнего ``timeout``/``pending`` — и событие итога в ленту «что в голове у робота» (``turn.note_late``, ядро 0.7.81,
    #5895: поездка закрывается и тогда, когда итог не звучит), затем фраза итога своим каналом ``say``: Личность —
    ``turn.say_late`` («Включаю музыку.»), чат — ``ChatPorts.late``."""
    note_late(engine, result)
    say(result)


def no_words(_result: ActionResult) -> None:
    """Канал ``say`` позднего итога, о котором не говорят (``V2Ports.on_quiet``, #5824): поездку остановил свой стоп
    или исход пришёл в новой эпохе. Журнал хода итог получил (:func:`late_outcome`), слов нет."""


def _mcp_provider(node: Any, sender: str, for_telegram: bool = False) -> Any:
    """Провайдер MCP-тулов под подписью ``sender`` (``LLMToolCallAdapter`` → ``ROSMCPToolProvider``). Итог тула с
    сроком класса транспорт ждёт не меньше срока (поездка 120 с, #4344), с поздним итогом - дольше срока класса
    (``execute.transport_timeouts``, #3960)."""
    from rob_box_harness.core.tool_registry import ToolRegistry  # noqa: PLC0415
    from rob_box_harness.executors import ROSMCPToolProvider, adapt_tool_provider  # noqa: PLC0415
    from rob_box_mcp_tools.llm_adapter import LLMToolCallAdapter  # noqa: PLC0415

    adapter = LLMToolCallAdapter(node, sender=sender, turn_context=tool_turn_context)
    provider = ROSMCPToolProvider(adapter, tool_timeouts=transport_timeouts())
    provider.update_tools(
        [
            {
                "type": "function",
                "function": {"name": s.name, "description": s.description, "parameters": dict(s.parameters)},
            }
            for s in ToolRegistry(for_telegram=for_telegram).list_tools()
        ]
    )
    if not provider.list_tools():
        raise RuntimeError("dialog_node: каталог MCP-тулов пуст — команды молча не исполнялись бы")
    return adapt_tool_provider(provider)


def build_tools(node: Any) -> Any:
    """MCP-тулы Личности под планировщиком ресурсов — как у v1. Подпись и срез — личности, а не по имени ROS-ноды
    ``dialog_node`` (#3853)."""
    from rob_box_mcp_tools.mcp_auth import PERSONALITY_SENDER  # noqa: PLC0415

    return plan_host.make_tool_executor(node, _mcp_provider(node, PERSONALITY_SENDER), lambda *_: None)


def build_sing(node: Any, states: Callable[[], Any]) -> Any:
    """Путь пения хода Личности до основной модели (#4079): ``SingRouteHost`` — решение ``rob_box_music.source``,
    выбиратель — тот же, что у пути музыки: режим ``music_chooser`` (значение ``mcp_server.music_chooser``,
    ``chooser_from_env``: цепочка Jev → LLM → кубик при неясном разрыве или детерминированный). «Сыграй калинку» хост
    узнаёт через :func:`robot_knows` (#3609), «сегодня всё играем вживую» и что сет ждёт конца песни — из снимка плеера
    (#6949)."""
    from rob_box_mcp_tools.engine.chooser_model import chooser_from_env  # noqa: PLC0415
    from rob_box_mcp_tools.engine.evening import live_evening  # noqa: PLC0415
    from rob_box_mcp_tools.engine.set_break import set_waits  # noqa: PLC0415
    from rob_box_mcp_tools.engine.sing_route import SingRouteHost  # noqa: PLC0415

    mode = str(node.get_parameter("music_chooser").value or "")
    return SingRouteHost(chooser_from_env(mode, log=node.get_logger), states, node.get_logger().info,
                         known=functools.partial(robot_knows, node),
                         live=lambda: live_evening(getattr(node, "_music_player_state", None)),
                         waits=lambda: set_waits(getattr(node, "_music_player_state", None)))


def build_chat_tools(node: Any, personality_tools: Any) -> Any:
    """MCP-тулы агента чата: своя подпись (срез ``telegram`` с ``say_aloud``), планировщик ресурсов — общий с
    Личностью (одни владельцы, одна занятость); хост выступления остаётся у Личности."""
    from rob_box_mcp_tools.mcp_auth import TELEGRAM_SENDER  # noqa: PLC0415
    from rob_box_voice.core.plan_tools import PlanToolExecutor  # noqa: PLC0415

    return PlanToolExecutor(_mcp_provider(node, TELEGRAM_SENDER, True), personality_tools.planner)


class RobotRemote:
    """Пульт робота для агента чата (#4040, решение Шифу 28.10: чат Telegram — пульт робота, ``chats.Robot``): то,
    что чат исполняет РОБОТОМ, идёт портам Личности в ЕЁ эпохе — выступление её хосту (голос робота в колонки, бит;
    «Робот, хватит» голосом его гасит), лицо — её лицу без стадии хода. Со стороны робот делает это сам: служебного
    текста агента чата здесь нет. Порты Личности читаются при вызове: нода создаёт их после чатов."""

    def __init__(self, node: Any) -> None:
        self._node = node

    def perform(self, turn_id: str, perf: Any, edit: bool) -> Optional[Mapping[str, Any]]:
        return self._node._ports.perform(turn_id, self._epoch(), perf, edit)

    def show(self, turn_id: str, expression: Any) -> str:
        """Лицо — лицу робота; исход показа строит код ДО показа (#4142 п.1, ADR-0148): у Личности тишина (кадр
        ``Silence`` её сессии — по нему же ``face_node`` заклеивает рот и отвечает ``skipped{silenced}``) — лицо не
        уходит, причина ``silenced``; иначе «» — запрос лицу робота отдан."""
        snap = self._node._session.snapshot
        if snap.top("Silence") is not None:
            return kn.REMOTE_SILENCED
        self._node._ports.show(turn_id, int(snap.epoch), expression)
        return ""

    def _epoch(self) -> int:
        return int(self._node._session.snapshot.epoch)


def build_chats(
    node: Any,
    tools: Any,
    intent_pub: Any,
    wake: Any,
    hold: Any = lambda: False,
    robot: Any = None,
    sing: Any = None,
    voices: Any = None,
    send: Any = None,
) -> ChatTurns:
    """Телеграм-агент: своя LLM-цепочка, исполнитель — свой под общим планировщиком Личности (те же владельцы),
    ответ — ``DialogOutput``; ``hold`` — держит ли оператор Личность (отказ ``say_aloud``, §9.2.3); ``robot`` — пульт
    робота (:class:`RobotRemote`, #4040): выступление и ответ лицом чата исполняет робот. ``sing`` и ``voices`` — те же
    путь пения и реестр голосов, что у Личности (#4142: «спой» из чата решает тот же код, что голосом — живое или
    Suno, «с Suno», «на синтезаторе», «спой голосом X»)."""
    counter = CallCounter()
    llm, system = build_llm(node, counter, kn.TEXT_CHANNEL_AGENT)
    send = send if send is not None else ChatOutput(node)
    log = node.get_logger().info

    def progress(ref: str, label: str) -> None:
        send(ref, label, "", kind=PROGRESS_KIND)

    chat_tools = build_chat_tools(node, tools)

    def make_engine(chat_id: int) -> TurnEngine:
        session = Session(
            kn.TEXT_CHANNEL_AGENT,
            clock=time.time,
            session_id=channel_ref(chat_id),
            wake_words=wake,
            owners=node.product_profile.owners,
        )
        base = V2Ports(
            node,
            llm,
            counter,
            chat_tools,
            agent=kn.TEXT_CHANNEL_AGENT,
            intent_pub=intent_pub,
            log=log,
            epoch=lambda: session.snapshot.epoch,
            on_ask=llm_metrics(llm),
            waypoints=node._waypoints.names,  # точки карты и место старта - те же, что у голоса (ADR-0165 §9.7)
            map_items=node._map_items.names,  # «покажи Барсика» (#4369)
            trip_confirm=node._trip_confirm,  # режим один у голоса и чатов (ADR-0165 §9.3)
            way_back=node._way_back,
            planned=functools.partial(node._later_plan.planned, channel_ref(chat_id)),  # свои напоминания (ADR-0182)
        )
        ports = ChatPorts(base, chat_id, send, log, hold, robot, progress)
        chats.adopt(base.executor, chat_id)  # по чату - чьи озвучки снимает его стоп (#3868)
        engine = TurnEngine(
            session,
            ports,
            system_prompt=system,
            log=_RosLog(node.get_logger()),  # потолок хода (В31)
            sing=sing,
            voices=voices,
            sections=lambda _snap, text: now_section(text),
        )
        base.on_late = functools.partial(late_outcome, engine, ports.late)
        base.on_quiet = functools.partial(late_outcome, engine, no_words)  # итог без слов - журналу чата (#5824)
        return engine

    chats = ChatTurns(make_engine, wake, log)
    return chats


class ChatOutput:
    """Издатель ``/dialog/output`` агента чата: реплики, подписи шагов, снимки, границы хода.

    #4243: у вывода, сделанного внутри хода, в ``speech_id`` уходит ссылка на сообщение человека, начавшее ход
    (``chat_reply.REPLY_REF``): чат привязывает ответ к вопросу цитатой. Поле для текста в чат раньше несло
    случайный id, который никто не читал, — речи у этого текста нет. Вывод вне хода идёт с прежним id.

    Подписи шагов заодно идут в :attr:`steps`: по ним «стоп» чата знает, начал ли ход действие и едет ли робот.
    """

    def __init__(self, node: Any) -> None:
        self._pub = node.create_publisher(DialogOutput, "/dialog/output", 10)
        self.steps = TurnSteps()

    def __call__(self, ref: str, text: str, speech_id: str, role: str = "", kind: str = "") -> None:
        msg = DialogOutput()
        msg.agent, msg.channel_ref, msg.text = kn.TEXT_CHANNEL_AGENT, ref, text
        msg.speech_id = chat_reply.output_id(speech_id)
        msg.role, msg.kind = role, kind
        if kind == PROGRESS_KIND:
            self.steps.note(ref, chat_reply.REPLY_REF.get(), text)
        self._pub.publish(msg)


def chat_turn_end(node: Any, chat_id: int, ref: str) -> chat_reply.TurnEnd:
    """«Конец хода» чата для сообщения ``ref``: вывод ``turn_end``."""

    def send() -> None:
        node._chat_send(channel_ref(chat_id), "", ref, kind=chat_reply.TURN_END_KIND)

    return chat_reply.TurnEnd(send)


async def chat_turn(node: Any, chat_id: int, decision: Addressed, ref: str, end: chat_reply.TurnEnd) -> Any:
    """Ход чата со ссылкой на сообщение человека (#4243).

    Ссылка ставится задаче хода: каждый вывод, сделанный внутри хода (и вереницами, которые он запустил), уходит
    с ней, и чат знает, на что это ответ. Чем бы ход ни кончился — ответом, молчанием, отменой, — в чат уходит
    «конец хода»: по нему гаснет индикатор. Ход, отменённый до первого шага, сюда не доходит — за него «конец
    хода» шлёт ``end.on_done`` (:class:`chat_reply.TurnEnd`), и исполнять такой ход уже нельзя.
    """
    chat_reply.REPLY_REF.set(ref)
    if not end.begin():
        raise asyncio.CancelledError
    try:
        with node._chat_send.steps.turn(channel_ref(chat_id), ref):
            return await node._chats.run(chat_id, decision)
    finally:
        end.finish()


async def later_turn(node: Any, addressed: Addressed) -> None:
    """Ход Личности по делу, чей срок подошёл (ADR-0182): «стоп» рвёт его, как ход реплики (``TurnsInFlight``)."""
    turn = asyncio.run_coroutine_threadsafe(node._turn(addressed), node._loop)
    await asyncio.wrap_future(node._turns.add(turn))


async def later_chat_turn(node: Any, chat_id: int, addressed: Addressed) -> None:
    """То же для дела, о котором просили из чата: ход этого чата. Сообщения человека у него нет, а конец есть - по нему в чате
    гаснет индикатор; кнопка «стоп» его отменяет."""
    end = chat_turn_end(node, chat_id, "")
    turn = asyncio.run_coroutine_threadsafe(chat_turn(node, chat_id, addressed, "", end), node._loop)
    turn.add_done_callback(end.on_done)
    await asyncio.wrap_future(node._chat_turns.add(chat_id, "", turn))


def on_later(node: Any, msg: Any) -> None:
    """``/dialog/later``: подошёл срок дела на потом - таймер, напоминание, «через пять минут поезжай в столовую» (ADR-0182).
    Тулы его хода видят слова просьбы и чат, из которого её дали, - как у реплики."""
    due = later_due(msg.data)
    if due is None:
        node.get_logger().warning(f"⏰ [later] дело не разобрано: {str(msg.data)[:120]!r}")
        return
    context = {"heard_text": due.text, **({"chat": due.chat} if due.chat else {}), **recited_context(node)}
    asyncio.run_coroutine_threadsafe(in_tool_turn(context, node._later.work(due)), node._loop)


class DialogNode(Node):
    """ROS-хост хода v2: подписки → ``TurnEngine``, порты → топики."""

    def __init__(self) -> None:
        super().__init__("dialog_node")
        self._package_logs = RosLogHandler.attach(self.get_logger())  # INFO python-логгеров rob_box_dialog (#4061)
        declare_params(self)
        start_metrics(self)
        self.last_turn: Any = None  # concurrent.futures.Future последнего хода (журнал, тесты)
        self.last_chat_turn: Any = None  # то же для хода телеграм-агента
        #: Ходы чатов в работе и в очереди (#4243): по ним кнопка «стоп» находит, что отменять.
        self._chat_turns = chat_reply.ChatTurnBook()
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._loop.run_forever, name="dialog_v2_loop")
        self._turn_lock = asyncio.Lock()
        self._turns = TurnsInFlight()
        self._session_pub = self.create_publisher(SessionState, identity_question.SESSION_TOPIC, _LATCHED)
        # Вейки, персона и владельцы тулов - из профиля робота (ADR-0167 Ш1б, Ш1в): таблица одна на адресацию, сессию
        # и правила хода; владельцы - на срез тулов сессии и мост команд.
        self.product_profile = robot_profile.load(str(self.get_parameter("profile_path").value))
        self.get_logger().info(robot_profile.tool_catalog_line())  # каталог тулов продукта (#4932 шаг 3)
        self._wake = list(self.product_profile.wake_personality)
        self._session = Session(
            "personality", clock=time.time, wake_words=self._wake, owners=self.product_profile.owners
        )
        self._session.subscribe(functools.partial(identity_question.publish, self))
        self._shift = ShiftLog()  # журнал смены (#4076): живёт дольше сессии разговора
        self._session.subscribe(self._shift.observe)
        self._voice_pub = self.create_publisher(String, VOICE_REQUEST_TOPIC, 10)
        reply_pub = self.create_publisher(Float32, echo_window.REPLY_WINDOW_TOPIC, 10)  # окно ответа → stt_node (#4509)
        self.announce_reply_window = functools.partial(publish_seconds, reply_pub)
        # Окно ответа на остановке маршрута (#5756): без события stt_node отсеет короткий ответ сразу за словами
        # робота как их эхо. Кадр StopTalk кладёт и снимает вереница ядра.
        stop_talk.watch(self._session, self.announce_reply_window)
        long_speech_face.watch(self, String)  # лицо «слушаю», пока человек рассказывает роботу длинное (#6125 шаг 5)
        self._scenes = SceneDirector(self._session, self._restore_voice, robot_default_voice())
        self._backlog = Backlog()
        self._speakers = UtteranceSpeakerRegistry()
        self._music = MusicStateMemory()
        self._speaker_memory = SpeakerMemory(
            str(self.get_parameter("sqlite_db_path").value),
            str(self.get_parameter("voice_facts_db_path").value),
            e2e_facts_db=str(self.get_parameter("e2e_voice_facts_db_path").value),
            is_e2e=lambda: self._e2e_follower.applied,
            log=self.get_logger(),
        )
        # #3904: режим e2e один - владельца /speaker_id_node; профиль собеседника в e2e не идёт в боевую БД (#3919).
        self._e2e_follower = E2EModeFollower(self, self._apply_e2e_mode)
        self._turn_memory: Any = (None, None)  # (person_ref, раздел speaker_memory) хода в работе
        self._music_player_state: Any = None
        self._actual_tts_provider: Optional[str] = None  # из /voice/tts/provider_state (plan_host)
        self._robot_voice_told = ("", "")  # (провайдер, голос робота) оттуда же: выбор владельца голоса (#5819)
        counter = CallCounter()
        llm, system = build_llm(self, counter)
        self._tool_executor = build_tools(self)
        intent_pub = self.create_publisher(IntentMsg, "/dialog/intent", 10)
        voices = functools.partial(tts_voices, self)  # реестр имён Tier-1 «голос <имя>» (#4086) — и для чата (#4142)
        sing = build_sing(self, lambda: self._reporter.all_states())  # путь пения (#4079): один на Личность и чат
        chat_sing = sing.for_log(CHAT_LOG_MARK)  # тот же выбор, строка лога чата не похожа на голосовую (ревью #4153)
        self._chat_send = ChatOutput(self)
        # «не переспрашивай» и «всегда спрашивай» перед поездкой (ADR-0165 §9.3): режим один у голоса и чатов
        self._trip_confirm = TripConfirmStore(str(self.get_parameter("trip_confirm_file").value or ""),
                                              self.get_logger().warning)
        self._chats = build_chats(
            self,
            self._tool_executor,
            intent_pub,
            self._wake,
            hold=lambda: self._session.snapshot.top("OperatorHold") is not None,
            robot=RobotRemote(self),  # пульт робота (#4040): порты Личности ниже
            sing=chat_sing,
            voices=voices,
            send=self._chat_send,
        )
        # реестры хода (#6159, core/registry_feeds.py): точки карты и имена знакомых - ход сверяет поездки и поиск;
        # клички предметов карты (#4369) - «поезжай к Барсику» открывает тулы предметов
        self._waypoints = WaypointRegistry()
        self.create_subscription(String, registry_feeds.WAYPOINTS_TOPIC, registry_feeds.feeder(self._waypoints),
                                 registry_feeds.latched_qos())
        self._people = PeopleRegistry()
        self.create_subscription(String, registry_feeds.PEOPLE_TOPIC, registry_feeds.feeder(self._people),
                                 registry_feeds.latched_qos())
        self._map_items = MapItemRegistry()
        self.create_subscription(String, registry_feeds.MAP_ITEMS_TOPIC, registry_feeds.feeder(self._map_items),
                                 registry_feeds.latched_qos())
        self._trip_left = TripLeft()  # остаток пути поездки: «далеко ещё?», слова по дороге (ADR-0165 §9.5)
        self.create_subscription(String, registry_feeds.TRIP_LEFT_TOPIC, registry_feeds.feeder(self._trip_left), 5)
        # откуда послали: «съезди в холл и вернись сюда», «вернись обратно» (ADR-0165 §9.7) - одно у голоса и чатов
        pose = RobotPose()
        self.create_subscription(PoseWithCovarianceStamped, registry_feeds.POSE_TOPIC,
                                 registry_feeds.pose_feeder(pose), 1)
        self._way_back = WayBack(pose.spot, self._waypoints.map_name, lambda: self._trip_left.meters() is not None)
        self._later_plan = LaterRegistry(robot_zone())  # что запланировано: «отмени», «сколько осталось?» (ADR-0182)
        self.create_subscription(String, registry_feeds.LATER_PLAN_TOPIC, registry_feeds.feeder(self._later_plan),
                                 registry_feeds.latched_qos())
        self._ports = V2Ports(
            self,
            llm,
            counter,
            self._tool_executor,
            intent_pub=intent_pub,
            log=self.get_logger().info,
            epoch=lambda: self._session.snapshot.epoch,
            performer=functools.partial(plan_host.performer, self),
            on_ask=llm_metrics(llm),
            waypoints=self._waypoints.names,
            people=self._people.names,
            map_items=self._map_items.names,
            trip_left=self._trip_left.meters,
            trip_starts=lambda: self._trip_left.starts,
            trip_confirm=self._trip_confirm,
            way_back=self._way_back,
            planned=self._later_plan.planned,
        )
        self._sound_answer = wire_sound_answer(self)
        self._reporter = ProviderStateReporter(
            llm, functools.partial(publish_provider_states, make_publisher(self)), self._speak_direct
        )
        self._warm = WarmVoices()  # прогретые голоса без имени: просьба назваться в подхвате (Шифу 05.11)
        # #5895: лента «что в голове у робота» для экрана мостика — события хода, поверх e2e-БД (если открыта);
        # доска задач по тем же событиям — ТАРС отвечает по ней на «какие задачи» (``/dialog/tasks``, раздел robot_tasks).
        self._tasks = task_board.TaskBoard(_tasks_publisher(self), "personality")
        self._mind = mind_feed.MindFeed(_mind_publisher(self), "personality", log=self.get_logger().warning,
                                        board=self._tasks)
        self.create_timer(30.0, self._tasks.flush)  # «идёт» без итога снимается по сроку (task_board.ACTING_TTL_S)
        self._tasks.flush()  # снимок «задач нет» сразу: ТАРС после старта скажет «задач нет», а не «данных нет»
        self._engine = TurnEngine(
            self._session,
            self._ports,
            system_prompt=system,
            sections=self._sections,
            voices=voices,
            turn_log=TurnLog(on_outcome=self._shift.outcome),  # исходы — в смену
            events=self._mind.wrap(self._open_events()),
            log=_RosLog(self.get_logger()),
            sing=sing,
            phrase_voice=self._speakers.resolve,  # голос фразы по её id (#4141)
            warm_voices=self._warm.warm,
        )
        self._ports.on_late = functools.partial(
            late_outcome, self._engine, functools.partial(say_late, self._engine)
        )  # поздний итог (#3960)
        self._ports.on_quiet = functools.partial(late_outcome, self._engine, no_words)  # он же без слов (#5824)
        self._later = LaterTurns(lambda: self._engine, functools.partial(later_turn, self),
                                 SimpleNamespace(run=functools.partial(later_chat_turn, self)), self.get_logger().info,
                                 moving=lambda: self._trip_left.meters() is not None)
        self._meets = meet_feed.watch(self)  # кого видит и слышит - делам «когда придёт Маша…» (ADR-0182)
        self._subscribe()
        # Паритет с v1 (#3912): статус LLM/вейков для ТАРС, приветствие по встрече лицом, стартовая фраза.
        self._tars_status_feeds = parity.start_v2_status_feeds(self, String)
        parity.subscribe_meeting(self)
        self._startup_greeting = parity.arm_startup_greeting(self)
        self.create_service(DialogControl, "/dialog/control", self._on_control)
        self.create_timer(1.0, self._session.expire)
        # «наедине» Личности (#5972): защёлкнутая тема режима для мостика (core/alone_feed.py); вышедший срок
        # снимает expire строкой выше - лента издаёт «выключен» по событию сессии
        alone_pub = self.create_publisher(String, alone_feed.PERSONALITY_TOPIC, alone_feed.latched_qos())
        alone_feed.follow(self._session, alone_feed.to_topic(alone_pub, String))
        self.create_timer(5.0, self._chats.tick)
        self.create_timer(2.0, self._reporter.tick)
        self.add_on_set_parameters_callback(self._on_params)
        self._thread.start()
        self.get_logger().info(
            f"✅ dialog_node v2: {kn.AGENTS[0]}, " f"wake={self._wake[:3]}…, e2e={self._engine_events_state()}"
        )

    def _subscribe(self) -> None:
        # Пароль-отзыв без вейка (#6706) отвечается кодом раньше адресации; остальное — в _on_utterance.
        self.create_subscription(UtteranceMsg, "/voice/stt/utterance", call_response.guard(self, self._on_utterance), 10)
        self.create_subscription(SpeakerResult, "/voice/speaker/result", self._on_speaker, 10)
        self.create_subscription(SpeechEvent, "/voice/speech/event", self._on_speech_event, 10)
        self.create_subscription(SoundEvent, "/voice/sound/event", functools.partial(plan_host.on_sound, self), 10)
        self.create_subscription(String, MUSIC_STATE_TOPIC, self._on_music_state, _LATCHED)
        self.create_subscription(String, MUSIC_EVENT_TOPIC, functools.partial(plan_host.on_music_event, self), 10)
        self.create_subscription(
            String, plan_host.TTS_PROVIDER_STATE_TOPIC, functools.partial(plan_host.on_tts_provider_state, self), 10
        )
        self.create_subscription(
            ProviderStateArray,
            "/voice/providers/state",
            functools.partial(on_provider_states, self._reporter.board, time.time),
            _LATCHED,
        )
        self.create_subscription(InterruptRequest, "/dialog/interrupt_request", self._on_interrupt, 10)
        # Кнопка «стоп» чата (#4243); стоп движения от кого угодно гасит вереницы всех разговоров (#3868).
        self.create_subscription(String, chat_reply.STOP_TOPIC, functools.partial(on_chat_stop, self), 10)
        self.create_subscription(IntentMsg, "/dialog/intent", functools.partial(on_motion_stop, self), 10)
        self.create_subscription(String, registry_feeds.LATER_TOPIC, functools.partial(on_later, self), 10)

    # -- вход ---------------------------------------------------------------------------------------------------

    def _on_utterance(self, msg: Any) -> None:
        """Реплика: адресация кодом (вейк, бэклог, окна ответа); адресованная — ход в asyncio-loop ноды."""
        now = time.time()
        self.get_logger().info(f"🎤 STT: {log_label(msg)}")
        if msg.source == UtteranceMsg.SOURCE_TELEGRAM and msg.chat_id:
            self._on_chat(int(msg.chat_id), msg.text, now, chat_reply.ref_of_utterance(msg))
            return
        uid = str(getattr(msg, "utterance_id", "") or "")
        msg.text = early_answer.continued(self, msg)  # человек договорил после раннего ответа (#6125, шаг 4)
        heard = heard_from(msg, now=now, person_ref=person_ref_from(self._speakers, uid), faces=self._faces)
        snap = self._session.snapshot
        decision = decide_in_session(heard, self._backlog, self._wake, snap, greeting=greeting_window.window(self))
        decision = meet_feed.by_word(self, decision, heard)  # «когда я скажу „вечеринка“, включи музыку» (ADR-0182)
        if isinstance(decision, NotAddressed) and decision.reason == HELD:
            self.get_logger().info("[hold] оператор держит личность — реплика не слушается")
            return
        if isinstance(decision, NotAddressed):
            greeting_window.not_a_reply(self, heard)  # окно после приветствия открыто, а фраза не ответ (#3776)
            meet_feed.overheard(self, heard)  # «спасибо» на напоминание: повторять его не нужно (ADR-0182)
            self._backlog.add(heard)
            self._mind.heard(heard.text, decision.reason)  # #5895: услышано, но не роботу
            voice = self._speakers.peek(uid) if uid else None
            if voice is not None:  # биометрия успела раньше STT: автор фразы — её голос, не нынешний собеседник
                note_backlog_voice(self, uid, voice)
            self.get_logger().info(
                f"[backlog] accumulated reason={decision.reason} entries=" f"{self._backlog.background_phrases(now)}"
            )
            return
        self._later.heard(reply=decision.source == ASK_REPLY)
        meet_feed.on_reply(self, decision)  # что ответил тот, кого просили спросить (ADR-0182)
        greeting = greeting_window.take_reply(self, decision.source, heard)
        self._interrupt(decision.text, uid, "utterance")
        named = name_answered(self._engine, decision.source, decision.text)
        context = voice_turn_context(self._speakers, uid, decision.text, self._wake, named)
        turn = in_tool_turn({**context, **recited_context(self)}, self._turn(decision, greeting, snap.epoch))
        self.last_turn = self._turns.add(asyncio.run_coroutine_threadsafe(turn, self._loop), uid)

    def _on_chat(self, chat_id: int, text: str, now: float, ref: str = "") -> None:
        """Реплика чата — ход телеграм-агента этого чата (не Личности); «Клод …» — никому (координатору).
        ``ref`` — ссылка на сообщение человека (``Utterance.utterance_id`` реплики из чата, #4243)."""
        decision = meet_feed.by_word(self, self._chats.decide(chat_id, text, now), chat=channel_ref(chat_id))
        if isinstance(decision, Addressed):
            interrupt_chat(self, chat_id, decision.text)
            end = chat_turn_end(self, chat_id, ref)
            context = {"heard_text": decision.text, "chat": channel_ref(chat_id)}  # чат — куда прислать песню (#5542)
            turn = in_tool_turn({**context, **recited_context(self)}, chat_turn(self, chat_id, decision, ref, end))
            future = asyncio.run_coroutine_threadsafe(turn, self._loop)
            future.add_done_callback(end.on_done)  # отмена до первого шага: тело хода и его finally не исполняются
            self.last_chat_turn = self._chat_turns.add(chat_id, ref, future)

    async def _turn(
        self, decision: Addressed, greeting: Optional[SceneFrame] = None, greeting_epoch: Optional[int] = None
    ) -> None:
        if self._turn_lock.locked():  # не стоп во время хода — APPEND: новый ждёт конца текущего, речь не рвётся
            self.get_logger().info("🧭 [turn-v2] ход уже идёт — новый ждёт его конца")
        async with self._turn_lock:
            try:
                await self._note_speaker(decision)
                self._settle_window_before_mode(greeting, greeting_epoch)
                self._sound_answer.gate.observe(
                    decision.text, self._session.snapshot.session_id, _session_generation(self._session.snapshot)
                )
                self._sound_answer.report()
                await self._engine.run(decision)
            except Exception as exc:  # noqa: BLE001 — упавший ход не роняет ноду, но громко
                self.get_logger().error(f"🧭 [turn-v2] ход упал: {type(exc).__name__}: {exc}")

    def _apply_e2e_mode(self, enabled: bool) -> bool:
        """Режим владельца применён: на входе в e2e профиль e2e-собеседников начинается с нуля (счёт диалогов акта).
        Окно диалога сбрасывается в обе стороны (#4258): ходы e2e-ролей в боевой разговор не переходят и наоборот."""
        if enabled:
            self._speaker_memory.reset_e2e()
        self._warm.reset()  # беседа с голосами без имени — заново, как окно диалога
        self._later.forget()  # просьба другого режима, что ждёт свободного робота, не исполнится (ADR-0182)
        self._loop.call_soon_threadsafe(self._engine.reset_window, REASON_E2E_ON if enabled else REASON_E2E_OFF)
        return True

    def _settle_window_before_mode(self, greeting: Optional[SceneFrame], greeting_epoch: Optional[int]) -> None:
        """Сброс окна этого хода — до включения режима, не после.

        ``engine.run`` сбрасывает устаревшее окно уже после ``observe``. Включение тогда пишется
        на поколение, которое этот же ход сейчас уничтожит: строка «включён» есть, а речь следующего
        хода режима не видит и молчит (проба #5067). Здесь сброс делается тем же ``reset_if_idle``
        и тем же касанием окна, что сделал бы ход, поэтому ``engine.run`` окно второй раз не сбрасывает.
        Поздний ``reset`` режим по-прежнему снимает.
        """
        greeting_window.keep_greeting_after_idle_reset(self, greeting, greeting_epoch)
        engine = self._engine
        if reset_if_idle(self._session, engine.log, engine._window, engine._clock(), engine._log):
            face_group.dropped(engine)
        engine._window.touch(engine._clock())

    async def _note_speaker(self, decision: Addressed) -> None:
        """Начало хода: профиль подтверждённого собеседника ведёт код, раздел ``speaker_memory`` - в снимок (#3919).
        Подхват бэклога - профиль автора фразы, а не того, кто сказал «Робот» (``pickup_parties``, 05.11)."""
        await settle_speaker(self._speakers, self._session, decision.utterance_id, self.get_logger())
        speaker = rights_speaker(decision, self._session.snapshot.speaker)
        counts = decision.source != BARE_WAKE and bool(decision.text.strip())  # пустой ход - не диалог (как у v1)
        section = await self._speaker_memory.section(speaker) if counts else None
        self._turn_memory = (profiled_person(speaker), section)

    def _on_speaker(self, msg: Any) -> None:
        """Биометрия фразы: реестр по ``utterance_id`` и собеседник сессии (имя — только при ``confirmed``; фраза без
        оценки биометрии, ``inconclusive``, собеседника не сбрасывает — решает ``speaker_ref``, #2863/#4141)."""
        data = speaker_result_to_payload(msg)
        if data.get("event"):
            return
        if msg.utterance_id:
            self._speakers.submit(msg.utterance_id, data)
            note_backlog_voice(self, msg.utterance_id, data)  # фраза в бэклоге: кто сказал её (#3767, #3892)
            self._warm.note(data)  # сколько реплик у голоса без имени (voice_warmth)
            self._meets.voice(confident_name(data) or "")
        self._session.set_speaker(speaker_ref(data, now=time.time(), prev=self._session.snapshot.speaker))

    def _on_speech_event(self, msg: Any) -> None:
        plan_host.on_speech(self, msg)
        if not speech_client.is_speech_end(msg):  # конец — ниже, до ``spoken``
            greeting_window.on_speech_event(self, int(msg.kind), msg.speech_id, msg.agent, int(msg.spoken_chars))
        if msg.kind == SpeechEvent.KIND_VOICE_CHANGED:  # голос хранит tts_node; сессия помнит, что он применил
            if robot_voice_changed(msg):
                self._session.set_voice(msg.voice_requested or None, msg.voice_applied or None, msg.provider or None)
            else:
                self.get_logger().info(
                    f"🗣️ [voice] подмена голоса реплики speech_id={msg.speech_id[:8]} "
                    f"{msg.voice_requested!r}→{msg.voice_applied!r}: голос робота не меняется"
                )
            return
        if msg.agent == kn.TEXT_CHANNEL_AGENT:  # итог say_aloud чата (PR-12b): «Озвучил (N с)» по событию
            self._chats.on_speech(msg)
            return
        if msg.agent != kn.AGENTS[0]:
            return
        if msg.kind == SpeechEvent.KIND_STARTED:
            self._engine.speech_started(msg.speech_id)
        elif speech_client.is_speech_end(msg):  # finished / cancelled / rejected - одно знание о конце реплики
            greeting_window.on_speech_event(self, int(msg.kind), msg.speech_id, msg.agent, int(msg.spoken_chars))
            self._engine.speech_ended(msg.speech_id, int(msg.spoken_chars))

    def _on_music_state(self, msg: Any) -> None:
        snap = parse_music_state(msg.data)
        if snap is None:
            return
        self._music_player_state = snap
        self._music.observe_state(snap)
        self._shift.music(snap, self._music.last_ended)  # что звучало за смену и как кончилось (#4076)
        plan_host.on_music(self, snap)
        music = music_ref(snap)
        self._session.set_music(music)
        self._chats.set_music(music)  # чат — пульт робота: путь пения и срез судят по музыке робота (#4142)
        self._scenes.on_music(bool(snap.dj), snap.dj_info)

    def _on_interrupt(self, msg: Any) -> None:
        """Сегмент фразы с вейком во время речи (stt_node): ясный стоп — перебивание; спорный решит ход (Tier-1/LLM)."""
        self._interrupt(msg.text_partial or "", msg.utterance_id or "", "interrupt_request")

    def _interrupt(self, text: str, uid: str, via: str) -> bool:
        """Ясный стоп (``interrupt.on_interrupt``): речь эпохи — отмена по границе слова, хода в полёте — отмена до
        HTTP-клиента LLM. Эпоху +1 кладёт ход стопа (Tier-1). Не стоп — ничего (речь не рвётся).

        Клип режима рвётся тем же стопом: STOP на ``/voice/sound/stop`` доходит до владельца клипа, ожидание
        снимается сразу — поздний ``finished`` «Сказал.» уже не скажет.
        """
        started = time.monotonic()
        snap = self._session.snapshot
        stop = on_interrupt(text, snap, self._wake)
        if not stop.interrupts:
            return False
        speech_client.cancel(
            self, agent=kn.AGENTS[0], epoch=snap.epoch, reason=f"interrupt:{uid or '-'}", boundary=stop.speech_boundary
        )
        self._stop_sound_answer()
        if stop.stop_motion and via == "interrupt_request":
            # Колёса - сразу: свой stop_motion ход стопа пошлёт, когда придёт вся фраза от облака, а это до пяти секунд
            self._ports.intent("", snap.epoch, "stop_motion")
        cancelled = self._turns.cancel(keep_key=uid)
        record_interrupt()
        self.get_logger().info(
            f"🛑 [interrupt] {stop.policy} via={via} {text[:60]!r} epoch={snap.epoch} "
            f"boundary={stop.speech_boundary} turns_cancelled={cancelled} "
            f"за {(time.monotonic() - started) * 1000:.1f} мс utterance={uid or '-'}"
        )
        return True

    def _stop_sound_answer(self) -> None:
        """Голосовой «стоп» до владельца звука: ``STOP`` на ``/voice/sound/stop`` рвёт крик режима. Что оборвано,
        пишет он же."""
        body = String()
        body.data = "STOP"
        self._sound_stop_pub.publish(body)

    def _on_control(self, request: Any, response: Any) -> Any:
        """``DialogControl``: hold — кадр ``OperatorHold`` (TTL), resume — снять его, reset — новая сессия.
        Чужой ``set_by`` или неизвестное действие — ``ok=false`` (кадры не тронуты)."""
        action = _CONTROL_ACTIONS.get(int(request.action), "")
        response.ok = apply_control(self._session, action, request.set_by or "operator", float(request.ttl_s))
        if response.ok and action == RESET:
            self._engine.log.reset()
        snap = self._session.snapshot
        response.epoch = int(snap.epoch)
        response.scenes = identity_question.session_state(snap).scenes
        return response

    def _restore_voice(self, provider: str, voice: str) -> None:
        """Вернуть голос (конец персоны сета, ``reset``): просьба владельцу голоса, тот ответит ``voice_changed``."""
        body = String()
        body.data = json.dumps(
            {"request_id": uuid.uuid4().hex[:12], "voice": voice, "provider": provider}, ensure_ascii=False
        )
        self._voice_pub.publish(body)
        self.get_logger().info(f"🎭 [scene] голос возвращается: {provider}:{voice}")

    # -- выход и служебное ---------------------------------------------------------------------------------------

    def _sections(self, snap: Any, text: str) -> Dict[str, Any]:
        """Разделы снимка хода из владельцев: день и час, собеседник, провайдеры, музыка, звучащий голос (``tts_context``,
        #4370) и род речи робота по нему (``speech_gender``) — данные, не правила; журнал смены — на вопрос о ней
        (``shift_log.shift_asked``, #4076): самого собеседника он кличкой не зовёт (ADR-0164 §4.1)."""
        return {
            **now_section(text),
            **host_sections(snap, self._music, reporter_context(self._reporter), self._turn_memory),
            "tts_context": plan_host.tts_context(self),
            "speech_gender": plan_host.speech_gender(self),
            **self._shift.section(text, speaker=snap.speaker),
        }

    def _speak_direct(self, text: str) -> None:
        """Фраза кода вне хода (смена провайдера): речь личности текущей эпохи."""
        self._ports.say("", self._session.snapshot.epoch, text)

    def _open_events(self) -> Any:
        try:
            return open_events(str(self.get_parameter("e2e_db_path").value), self._session.snapshot.session_id)
        except ValueError as exc:
            self.get_logger().error(f"🧪 [e2e] e2e-БД не открыта: {exc}")
            return None

    def _engine_events_state(self) -> str:
        events = getattr(self._engine, "_events", None)
        return getattr(events, "path", "off") if events is not None else "off"

    def _on_params(self, params: List[Any]) -> SetParametersResult:
        """Харнесс ставит/очищает ``e2e_db_path`` на лету (``ros2 param set``): e2e-БД открывается/закрывается сразу."""
        if any(p.name == "e2e_db_path" for p in params):
            self._loop.call_soon_threadsafe(self._reopen_events)
        return SetParametersResult(successful=True)

    def _reopen_events(self) -> None:
        old = getattr(self._engine, "_events", None)
        if old is not None:
            old.close()
        self._engine._events = self._mind.wrap(self._open_events())
        self.get_logger().info(f"🧪 [e2e] e2e-БД: {self._engine_events_state()}")

    def shutdown(self) -> None:
        self._loop.call_soon_threadsafe(self._loop.stop)
        self._thread.join(timeout=5.0)
        self._package_logs.close()


def _mind_publisher(node: Any) -> Callable[[str], None]:
    """Издатель ленты ``/dialog/mind`` (#5895): строка JSON → ``std_msgs/String``."""
    pub = node.create_publisher(String, mind_feed.TOPIC, 10)
    return lambda message: pub.publish(String(data=message))


def _tasks_publisher(node: Any) -> Callable[[str], None]:
    """Издатель доски задач ``/dialog/tasks`` (#5895): защёлкнутая — ТАРС и после своего перезапуска получает снимок."""
    pub = node.create_publisher(String, task_board.TOPIC, _LATCHED)
    return lambda message: pub.publish(String(data=message))


class _RosLog:
    """``logging.Logger``-подобная обёртка логгера ROS для ``TurnEngine``."""

    def __init__(self, logger: Any) -> None:
        self.info, self.warning, self.error = logger.info, logger.warning, logger.error


#: Пакет, чьи python-логгеры (``logging.getLogger(__name__)`` в ``execute``, ``turn``, ``chats``, ``plan.*``) нода
#: пускает в свой лог: у python logging без обработчика INFO не выводится вовсе (#4061).
DIALOG_LOGGER = "rob_box_dialog"


class RosLogHandler(logging.Handler):
    """Python-логгеры пакета ``rob_box_dialog`` -> логгер ROS ноды (#4061): одно место решает, куда они пишут.

    Живой робот 27.10: строка ``📨 [execute] событие …`` (#3960/#4042) в ``docker logs`` не появилась ни разу, хотя тулы
    вызывались, - ``Executor`` пишет в ``logging.getLogger(__name__)``, а у python logging без обработчика уровня INFO
    нет (только WARNING и выше, через ``lastResort``). Передавать ``log=`` каждому модулю по отдельности - значит терять
    строки тех, кому его забыли дать (``turn.py``, ``plan.rap_pauses``); обработчик на логгер пакета берёт их все.

    Запись принадлежит логгеру ROS, а не корневому обработчику python (28.10: строка ``📨 [execute] …`` шла в лог дважды -
    через этот обработчик и второй раз через корневой с префиксом ``[… - rob_box_dialog.execute:228 - INFO]``):
    ``attach`` ставит логгеру пакета ``propagate=False``, ``close`` возвращает прежнее значение.
    """

    def __init__(self, ros_logger: Any, package: str = DIALOG_LOGGER) -> None:
        super().__init__(logging.INFO)
        self._ros = ros_logger
        self._package = logging.getLogger(package)
        self._was_level = self._package.level
        self._was_propagate = self._package.propagate

    @classmethod
    def attach(cls, ros_logger: Any, package: str = DIALOG_LOGGER) -> "RosLogHandler":
        """Подключить к логгеру пакета; обработчик прежнего запуска ноды (тесты, перезапуск в одном процессе) снят."""
        for old in [h for h in logging.getLogger(package).handlers if isinstance(h, cls)]:
            old.close()
        handler = cls(ros_logger, package)
        handler._package.addHandler(handler)
        handler._package.setLevel(logging.INFO)
        handler._package.propagate = False  # строка уже в логе ROS: корневой обработчик python её не дублирует
        return handler

    def emit(self, record: logging.LogRecord) -> None:
        """Запись -> метод логгера ROS своего уровня. Ветки разнесены по строкам намеренно: rclpy не даёт менять
        уровень вызова из одной и той же строки кода (``Logger severity cannot be changed between calls``)."""
        try:
            text = self.format(record)
            if record.levelno >= logging.ERROR:
                self._ros.error(text)
            elif record.levelno >= logging.WARNING:
                self._ros.warning(text)
            else:
                self._ros.info(text)
        except Exception:  # noqa: BLE001 — сбой логирования ход не роняет (контракт logging)
            self.handleError(record)

    def close(self) -> None:
        """Отвязать от логгера пакета и вернуть ему прежние уровень и ``propagate`` (повторно безопасно)."""
        if self in self._package.handlers:
            self._package.removeHandler(self)
            self._package.setLevel(self._was_level)
            self._package.propagate = self._was_propagate
        super().close()


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = DialogNode()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        shutdown_rclpy(rclpy)  # обработчик SIGINT мог закрыть контекст сам - без RCLError и «exit code 1» (ros_exit)


if __name__ == "__main__":
    main()
