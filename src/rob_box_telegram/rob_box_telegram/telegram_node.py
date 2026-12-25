#!/usr/bin/env python3
import asyncio, functools, json, logging, os, threading, time, uuid
from typing import Optional
import rclpy
from geometry_msgs.msg import Twist
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from nav_msgs.msg import OccupancyGrid
from rob_box_dialog.address import is_coordinator_call
from rob_box_dialog.chats import ASK_KIND, PHOTO_KIND, PROGRESS_KIND, chat_of
from rob_box_dialog_msgs.msg import DialogOutput, SpeechEvent
from rob_box_dialog_msgs.msg import Utterance as UtteranceMsg
from std_msgs.msg import String
from telegram.ext import Application
# AV-23 (issue #1915): ``audio_common_msgs`` — отдельный ROS-пакет, он есть
# на роботе, но его нет в окружениях, где ``rob_box_telegram`` импортируют
# без полного workspace (юнит-тесты, lint). Жёсткий top-level импорт ронял
# весь модуль и уносил с собой тесты моста, не имеющие к рации отношения.
# Держим его мягким: без пакета рация просто недоступна, остальной бот
# работает. Ошибку не глотаем — она видна в WARNING при старте ноды.
try:
    from audio_common_msgs.msg import AudioData  # type: ignore
except ImportError:  # pragma: no cover — окружение без audio_common_msgs
    AudioData = None  # type: ignore[assignment]

from rob_box_core.avatar_command import (
    AVATAR_COMMAND_RESULT_TOPIC,
    AVATAR_COMMAND_TOPIC,
    build_command,
    encode_command,
    make_telegram_client_id,
)
# voice-vr 12 (issue #2197, ADR-0080 §1.3 / §2.3): единый сборщик реплики (голый текст, ADR-0160 §2.3).
from rob_box_core import speech_client
from rob_box_core.utterance import Sink, Utterance

from . import polling_guard
from .camera_cache import CameraCache
from .camera_on_demand import OnDemandCameraSubscriptions
from .command_menu import publish_menu
from .handlers import commands as _cmds
from .handlers.callbacks import callback_handler
from .handlers.messages import (
    attachment_message_handler,
    edited_message_handler,
    every_update_handler,
    text_message_handler,
    unknown_command_handler,
    voice_message_handler,
)
from .update_routing import register_handlers

# AV-23 (issue #1915, P8): per-chat /radio mode — голосовые из Telegram
# как рация → /avatar/voice_in. См. radio.py + voice_transcode.py.
from . import chat_refs, item_photo, observe_video, person_photo, route_ask, song_file
from .chat_sender import KIND_BEGIN, KIND_STOP, ChatSender
from .radio import RadioPublisher
from .speech_receipts import SpeechReceipts

# Issue #1160 — Prometheus metrics (этап 1 observability). Telegram-bot —
# отдельный контейнер, поэтому у него свой лёгкий observability-модуль
# (не тянет rob_box_voice).
from .observability import (
    is_metrics_enabled,
    journal_package_lines,
    record_telegram_message,
    start_metrics_server,
)

# AV-10 (issue #1604, ADR-0028 §4.4) — клиент avatar_supervisor.
# Phase 1 живёт в monitor-режиме (только локальный grant), Phase 2
# переключается параметром ``supervisor_mode=active``.
from .supervisor_client import Floor, SupervisorClient
from rob_box_supervisor.ros_exit import shutdown_rclpy

_BE = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1
)
_RE = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10
)
_TL = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
# AV-23 (issue #1915, P8): рация из Telegram публикует в /avatar/voice_in.
# best-effort + volatile — как делает quest_node (D7), чтобы sound_node не
# доигрывал stale-чанки после потери соединения.
_VOICE_IN_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)



def _say_with_receipt(node, text: str, chat_id: Optional[int]) -> str:
    """Сказать ``text`` ровно одним SpeechRequest; квитанцию ждёт ``speech_id``, заведённый ДО публикации."""
    speech_id = str(uuid.uuid4())
    if chat_id is not None:
        node._speech_receipts.expect(speech_id, chat_id)
    return node.publish_tts(text, speech_id=speech_id)


def _send_chat_text(node, chat_id: int, text: str, role: str = "", kind: str = "", ref: str = "") -> None:
    """Текст в чат с ROS-потока: через очередь telegram-loop, как эхо диалога (без run_coroutine_threadsafe).
    Элемент очереди - ``(chat_id, text)``, у героя/хода процесса ``(chat_id, text, role, kind)``, а когда известно,
    на какое сообщение человека это ответ (#4243), - ``(chat_id, text, role, kind, ref)``."""
    loop, queue = node._telegram_loop, node._response_queue
    if ref:
        item = (int(chat_id), text, role, kind, ref)
    else:
        item = (int(chat_id), text, role, kind) if role or kind else (int(chat_id), text)
    if not (loop and queue and chat_id):
        node.get_logger().warning(f"Квитанция не доставлена: бот не готов (chat_id={chat_id!r}): {text!r}")
        return
    try:
        loop.call_soon_threadsafe(queue.put_nowait, item)
    except RuntimeError as exc:
        node.get_logger().error(f"Не удалось отправить квитанцию (loop закрыт?): {exc!r}")


def _begin_chat_turn(node, chat_id: int, text: str, ref: str) -> None:
    """Реплика чата ушла диалогу: «печатает» сразу (``chat_sender``). «Клод …» - координатору: диалог на такое не
    отвечает, и индикатор висел бы до потолка хода, поэтому на него он не включается."""
    if not is_coordinator_call(text):
        _send_chat_text(node, chat_id, "", kind=KIND_BEGIN, ref=ref)


def _on_speech_event(receipts, send, msg) -> None:
    """``/voice/speech/event`` -> квитанция в чат, если это итог реплики из /say."""
    receipt = receipts.on_event(int(msg.kind), msg.speech_id, msg.reason, float(msg.seconds))
    if receipt is not None:
        send(*receipt)


def _on_dialog_output(send, msg) -> None:
    """``/dialog/output`` (v2): ответ телеграм-агента своему чату (ADR-0150 §9.2, PR-12a); чужой канал — мимо."""
    chat_id = chat_of(msg.channel_ref)
    if msg.agent != "telegram" or chat_id is None:
        return
    role, kind = str(getattr(msg, "role", "") or ""), str(getattr(msg, "kind", "") or "")
    # #4243: у вывода хода в speech_id - ссылка на сообщение человека, на которое это ответ (chat_refs).
    ref = chat_refs.ref_of(getattr(msg, "speech_id", ""))
    if kind == chat_refs.TURN_END_KIND:  # конец хода: текста нет, чат снимает индикатор
        send(chat_id, "", kind=kind, ref=ref)
    elif not msg.text:
        return
    elif ref:
        send(chat_id, msg.text, role=role, kind=kind, ref=ref)
    elif role or kind:  # реплика героя / подпись шага: оформитель чата (chat_render, chat_sender)
        send(chat_id, msg.text, role=role, kind=kind)
    else:
        send(chat_id, msg.text)


def _subscribe_replies(node, group):
    """Ответы в чат — ответ телеграм-агента своего чата ``/dialog/output`` (dialog_node, PR-12a #3706). Эхо Личности
    v1 ``/voice/dialogue/response`` удалено вместе с v1 (#4354 A3)."""
    send = functools.partial(_on_dialog_output, functools.partial(_send_chat_text, node))
    return node.create_subscription(DialogOutput, "/dialog/output", send, _RE, callback_group=group)


def _unpack(item):
    """Элемент очереди чата -> ``(chat_id, text, role, kind, ref)``: у квитанций и простого ответа только
    ``(chat_id, text)``, ссылка на сообщение человека есть только у вывода хода."""
    chat_id, text, *rest = item
    role, kind, ref = (rest + ["", "", ""])[:3]
    return chat_id, text, role, kind, ref


def _sender_of(app, sender, last_incoming=None):
    """Отправщик чата на текущем боте приложения; приложения ещё нет - ``None``."""
    if app is None:
        return None
    if sender is not None and sender.bot is app.bot:
        return sender
    return ChatSender(app.bot) if last_incoming is None else ChatSender(app.bot, last_incoming=last_incoming)


async def _dispatch(
    sender, chat_id: int, text: str, role: str, kind: str, fetch=None, ref: str = "", clip_fetch=None, asks=None,
    item_fetch=None,
) -> None:
    """Начало, конец и остановка хода и подпись шага - в индикатор процесса, остальное - ответ в чат с оформлением.
    Фраза «остановил» (``kind=stopped``) - обычная реплика. ``asks`` - вопросы о маршруте (:mod:`.route_ask`):
    новая реплика человека и «стоп» снимают их кнопки."""
    asks = asks or route_ask.RouteAsks()
    if kind == KIND_BEGIN:
        sender.begin(chat_id, ref) if ref else sender.begin(chat_id)
        await route_ask.strip(sender.bot, chat_id, asks.asked)
    elif kind == KIND_STOP:
        await sender.stop(chat_id)
        await route_ask.close(sender.bot, chat_id, asks)
    elif kind == chat_refs.TURN_END_KIND:
        await sender.turn_ended(chat_id, ref)
    elif kind == PROGRESS_KIND:
        sender.set_progress(chat_id, text)
    elif kind == PHOTO_KIND and item_photo.is_item(text):  # #4369: снимок предмета - байты у слоя карты на Main
        await item_photo.deliver(sender, chat_id, text, item_fetch)
    elif kind == PHOTO_KIND:
        await sender.send_person_photo(chat_id, text, fetch)
    elif kind == observe_video.VIDEO_KIND:  # #6158: ролик наблюдения - байты у узла наблюдения на Vision
        await observe_video.deliver(sender, chat_id, text, clip_fetch)
    elif kind == song_file.SONG_KIND:  # #5542: песня, которую робот спел по просьбе из чата
        await song_file.deliver(sender, chat_id, text)
    elif kind == ASK_KIND:  # #3868: маршрут из чата - вопросом с кнопками
        await route_ask.deliver(sender, asks, chat_id, text, role, ref)
    elif ref:
        await sender.deliver(chat_id, text, role, ref)
    else:
        await sender.deliver(chat_id, text, role)


def _task_error(task) -> Optional[BaseException]:
    """Exception a finished task died with, or ``None`` if it ended cleanly."""
    if task.cancelled():
        return None
    return task.exception()


def _flush_expired(receipts, send) -> None:
    for chat_id, text in receipts.expired():
        send(chat_id, text)


class TelegramNode(Node):
    """Telegram Bot API ↔ /voice/stt/utterance + /dialog/output bridge.

    AV-10 (ADR-0028 §4.4): после рефакторинга эта нода — клиент
    ``avatar_supervisor``. Движение и TTS публикуются только после
    успешного ``AcquireFloor{client_id="telegram", floor=...}``.
    """

    # AV-10 — параметр для переключения monitor/active (Phase 1/2).
    SUPERVISOR_MODE_PARAM = "supervisor_mode"
    SUPERVISOR_DEFAULT_MODE = SupervisorClient.DEFAULT_MODE

    def __init__(self):
        super().__init__("telegram_node")
        self.declare_parameter(
            "camera_topic", "/camera/camera/color/image_raw/compressed"
        )
        self.declare_parameter(
            "camera_depth_topic", "/camera/camera/depth/image_rect_raw/compressedDepth"
        )
        self.declare_parameter(
            "camera_up_topic", "/ceiling_camera/image_raw/compressed"
        )
        self.declare_parameter("camera_cache_ttl", 5.0)
        # Подписка на камеры только по запросу фото: сколько ждать первый
        # кадр и сколько держать подписку после последнего запроса.
        self.declare_parameter("camera_wait_s", 5.0)
        self.declare_parameter("camera_linger_s", 10.0)
        # Issue #1160 — Prometheus metrics endpoint. 9101 — telegram-bot.
        self.declare_parameter("metrics_port", 9101)
        # AV-10 — режим клиента супервизора: ``monitor`` (default,
        # Phase 1 — все floors выдаются локально) или ``active``
        # (Phase 2 — реальные service-calls в avatar_supervisor).
        self.declare_parameter(self.SUPERVISOR_MODE_PARAM, self.SUPERVISOR_DEFAULT_MODE)
        # AV-23 (issue #1915, P8) — лимиты рации из Telegram.
        self.declare_parameter("radio_max_duration_s", 30.0)
        self.declare_parameter("radio_max_bytes", 5 * 1024 * 1024)
        self.declare_parameter("radio_chunk_ms", 20)
        # Выпало при W8-рефакторинге (b2ed9480), хотя handlers/messages.py
        # и telegram_bot.yaml их по-прежнему используют — voice_message_handler
        # падал AttributeError на любом голосовом вне /radio (issue найден 03.09).
        self.declare_parameter("voice_stt_method", "yandex")
        self.declare_parameter("voice_stt_language", "ru-RU")
        # Пределы кнопок «Движение» — выпали тем же W8: правка telegram_bot.yaml ни на что не влияла.
        self.declare_parameter("max_linear_speed", 0.3)
        self.declare_parameter("max_angular_speed", 0.5)
        self.declare_parameter("move_duration", 0.5)
        p = self.get_parameter
        self.camera_topic, self.camera_depth_topic, self.camera_up_topic = (
            p("camera_topic").value,
            p("camera_depth_topic").value,
            p("camera_up_topic").value,
        )
        self.voice_stt_method: str = p("voice_stt_method").value
        self.voice_stt_language: str = p("voice_stt_language").value
        self.max_linear_speed = float(p("max_linear_speed").value)
        self.max_angular_speed = float(p("max_angular_speed").value)
        self.move_duration = float(p("move_duration").value)
        self.camera_cache = CameraCache(ttl=p("camera_cache_ttl").value)
        self.latest_map_grid = self._active_chat_id = self._telegram_app = None
        # Issue #1195 — echo path (LLM replies back into the chat).
        # ``_telegram_loop`` is the asyncio loop owned by the telegram
        # thread; ``_response_queue`` is consumed by ``_chat_echo_worker``
        # inside that loop. The ROS executor thread only does
        # ``call_soon_threadsafe`` — no ``run_coroutine_threadsafe``
        # (t_aad8e224: loop closed/None → swallowed AttributeError).
        self._telegram_loop: Optional[asyncio.AbstractEventLoop] = None
        self._response_queue: Optional[asyncio.Queue] = None
        self._echo_task: Optional[asyncio.Task] = None
        g = ReentrantCallbackGroup()
        # Камеры — только по запросу: постоянная подписка держала OAK-D и
        # потолочную камеру включёнными (lazy publisher) — ~90% CPU и
        # ~10 МБ/с zenoh на Vision Pi без единого запроса фото.
        self.camera_wait_s = float(p("camera_wait_s").value)
        self.camera_subscriptions = OnDemandCameraSubscriptions(
            self,
            self.camera_cache,
            CompressedImage,
            _BE,
            callback_group=g,
            linger_s=float(p("camera_linger_s").value),
        )
        self._camera_reap_timer = self.create_timer(
            2.0, self.camera_subscriptions.reap, callback_group=g
        )
        self.create_subscription(
            OccupancyGrid, "/rtabmap/grid_prob_map", self._on_map, _TL, callback_group=g
        )
        # ADR-0150 PR-2: тот же типизированный топик, что у stt_node; источник
        # (telegram/operator) и chat_id - поля, а не префикс "[TG:id]" в тексте.
        self._stt_pub = self.create_publisher(UtteranceMsg, "/voice/stt/utterance", _RE)
        # #4243: кнопка «стоп» в чате - просьба хосту диалога отменить ход этого чата.
        self._chat_stop_pub = self.create_publisher(String, chat_refs.STOP_TOPIC, _RE)
        #: Номера последних сообщений людей по чатам: от них зависит, нужна ли ответу цитата.
        self.incoming = chat_refs.IncomingLog()
        #: Вопросы «Поехали?» по чатам (#3868): под какими сообщениями стоят кнопки.
        self.route_asks = route_ask.RouteAsks()
        # AV-22 (Issue #1914) — producer /avatar/command для супервизор-агента.
        # Тот же топик, что и quest-нода, единый контракт
        # (worker-brief §3.3, rob_box_core.avatar_command). RELIABLE depth=10 —
        # оператор не должен потерять команду при всплеске трафика.
        self._avatar_command_pub = self.create_publisher(
            String, AVATAR_COMMAND_TOPIC, _RE
        )
        # issue #1988 — consumer /avatar/command_result: ответ ТАРС уходит
        # оператору в исходный чат (см. _on_avatar_command_result).
        # QoS = publisher'а супервизора (RELIABLE/KEEP_LAST/volatile).
        self._avatar_command_result_sub = self.create_subscription(
            String,
            AVATAR_COMMAND_RESULT_TOPIC,
            self._on_avatar_command_result,
            _RE,
            callback_group=g,
        )
        # Issue #1195 / PR-12a (#3706) — ответ телеграм-агента идёт в чат очередью (``_chat_echo_worker``).
        self._output_sub = _subscribe_replies(self, g)
        # AV-10 — direct publishers оставлены как fallback для Phase 1
        # (монитор-режим). Публикации идут только после успешного
        # AcquireFloor (см. ``publish_move_with_floor``/``publish_tts_with_floor``).
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel_web", _RE)
        # ADR-0150 PR-3 (#3688): речь из Telegram — клиентом речи (агент telegram).
        speech_client.prepare(self, "request")
        # #3727: итог /say - по SpeechEvent той же реплики (finished / rejected{reason} / cancelled / таймаут), а не
        # «Озвучиваю» до итога. Квитанции уходят в чат через ту же очередь, что эхо диалога.
        self._speech_receipts = SpeechReceipts()
        self.create_subscription(
            SpeechEvent, "/voice/speech/event",
            functools.partial(_on_speech_event, self._speech_receipts, functools.partial(_send_chat_text, self)), _RE, callback_group=g)
        self.create_timer(5.0, functools.partial(_flush_expired, self._speech_receipts, functools.partial(_send_chat_text, self)),
                          callback_group=g)
        # AV-23 (issue #1915, P8) — рация из Telegram в /avatar/voice_in
        # + явный STOP в /voice/sound/stop (закрыть stream после рации,
        # barge-in уже использует тот же канал). best-effort + volatile
        # — см. _VOICE_IN_QOS (как у quest_node, D7).
        if AudioData is None:
            # Честная деградация (ADR-0018): рация выключена, а не «работает
            # вхолостую». publish_voice_audio_chunk увидит None и не упадёт.
            self._voice_in_pub = None
            self.get_logger().warning(
                "audio_common_msgs недоступен — /radio выключен, "
                "голосовые из Telegram публиковаться не будут"
            )
        else:
            self._voice_in_pub = self.create_publisher(
                AudioData, "/avatar/voice_in", _VOICE_IN_QOS
            )
        self._voice_stop_pub = self.create_publisher(String, "/voice/sound/stop", _RE)
        self._radio = RadioPublisher(
            self,
            chunk_ms=int(p("radio_chunk_ms").value or 20),
            max_duration_s=float(p("radio_max_duration_s").value or 30.0),
            max_bytes=int(p("radio_max_bytes").value or 5 * 1024 * 1024),
        )
        # AV-10 — клиент супервизора. Создаётся до старта telegram-loop,
        # чтобы handlers могли безопасно вызывать ``acquire_floor``.
        supervisor_mode = str(p(self.SUPERVISOR_MODE_PARAM).value or self.SUPERVISOR_DEFAULT_MODE)
        self.supervisor = SupervisorClient(
            node=self,
            client_id="telegram",
            mode=supervisor_mode,
        )
        # Пробрасываем клиент в handlers (callbacks/commands/messages
        # читают ``context.bot_data["node"]``, поэтому достаточно
        # установить атрибут на self — handler-ы уже берут ``node``).
        # Heartbeat для teleop_floor — стартуем сразу, если active.
        if supervisor_mode == "active":
            self.supervisor.start_heartbeat()
            # AV-10 — подписка на /avatar/state для UI-gate.
            # handlers читают ``node.supervisor.state`` на каждый
            # callback — состояние latched и обновляется из
            # supervisor-ноды. _on_avatar_state сейчас только
            # логирует (когда supervisor-нода появится, тут будет
            # edit_message_text по сохранённым query_id).
            self._avatar_state_unsubscribe = self.supervisor.subscribe_state(self._on_avatar_state)
        # Issue #1160 — Prometheus metrics server (этап 1).
        # Порт 9101 — стандартный для telegram-bot (см. observability).
        metrics_port = int(p("metrics_port").value or 0)
        if metrics_port > 0 and is_metrics_enabled():
            if start_metrics_server(metrics_port):
                self.get_logger().info(f"📊 Telegram metrics server listening on :{metrics_port}/metrics")
            else:
                self.get_logger().warning(
                    f"📊 Telegram metrics port {metrics_port} not bound " "(busy or prometheus_client missing)"
                )
        token = os.getenv("TELEGRAM_BOT_TOKEN", "")
        if not token:
            self.get_logger().error("TELEGRAM_BOT_TOKEN not set")
            return
        self._start_telegram_bot(token)
        self.get_logger().info(
            "TelegramNode: thin ROS 2 bridge (W8), supervisor_mode="
            f"{supervisor_mode} (AV-10)"
        )

    async def fetch_camera_frame(self, topic: str) -> Optional[bytes]:
        """Свежий кадр с камеры; подписывается на топик на время запроса."""
        loop = asyncio.get_running_loop()
        return await loop.run_in_executor(
            None, self.camera_subscriptions.request, topic, self.camera_wait_s
        )

    def _on_map(self, m):
        self.latest_map_grid = m

    def _on_avatar_state(self, state) -> None:
        """AV-10: обработчик обновлений /avatar/state.

        Пока супервизор-нода не задеплоен (Phase 1) — этот метод
        вызывается один раз при init (subscribe_state даёт initial
        dispatch) и больше не вызывается. В Phase 2 — это место для
        ``bot.edit_message_text`` по запомненным query_id
        движения-кнопок, чтобы при потере floor UI сразу
        переключился на «read-only». UI gate в ``_handle_move`` уже
        работает синхронно — здесь остаётся лог для observability.
        """
        if state.teleop_floor and state.teleop_floor != "telegram":
            self.get_logger().info(
                f"AV-10: teleop_floor у {state.teleop_floor}, " "movement buttons дизейблятся (UI gate в _handle_move)"
            )
        else:
            self.get_logger().debug(
                f"AV-10: /avatar/state teleop_floor={state.teleop_floor} "
                f"voice_floor={state.voice_floor} mode={state.mode}"
            )

    def set_active_chat(self, chat_id: int) -> None:
        self._active_chat_id = chat_id

    def request_chat_stop(self, chat_id: int) -> None:
        """Человек нажал «стоп» (#4243): индикатор хода снять, хост диалога попросить отменить ход этого чата.
        Останавливать ли что-то на самом деле, решает хост: он же присылает фразу «остановил»."""
        _send_chat_text(self, chat_id, "", kind=KIND_STOP)
        msg = String()
        msg.data = f"telegram:{int(chat_id)}"
        self._chat_stop_pub.publish(msg)
        self.get_logger().info(f"⏹ [tg-stop] chat_id={int(chat_id)} → {chat_refs.STOP_TOPIC}")

    def forward_to_stt(self, text: str, chat_id: int, message_id: Optional[int] = None) -> None:
        if not text:
            return
        # Issue #1195 — источник реплики: source=telegram + chat_id. По ним dialog_node (PR-12a #3706) отдаёт её
        # телеграм-агенту этого чата, и ответ приходит в чат. chat_id обязателен: реплику без чата диалог считает
        # сказанной роботу вслух, и ответ звучит в комнате (так отвечали кнопки меню).
        # Он же становится "active chat": туда уходит ответ супервизора без адреса (_on_avatar_command_result).
        m = UtteranceMsg()
        m.text = text
        m.provider = "telegram"
        self.set_active_chat(chat_id)
        m.source = UtteranceMsg.SOURCE_TELEGRAM
        m.chat_id = int(chat_id)
        # #4243: ссылка на сообщение человека едет с репликой и возвращается с ответом (chat_refs).
        m.utterance_id = chat_refs.ref_for(chat_id, message_id)
        _begin_chat_turn(self, chat_id, text, m.utterance_id)
        # Issue #1160 — Prometheus metrics: входящее сообщение (текст/команда).
        if is_metrics_enabled():
            record_telegram_message("in", message_type="text")
        self._stt_pub.publish(m)

    def publish_avatar_command(self, text: str, chat_id: int) -> Optional[str]:
        """AV-22 (Issue #1914) — публикация команды оператора в ``/avatar/command``.

        Возвращает ``request_id`` (UUID) для логов/observability, либо
        ``None`` если ``text`` пустой (тогда публикация не делается).
        ``chat_id`` обязателен — формируем ``client_id=telegram:<chat_id>``
        на СЕРВЕРНОЙ стороне, как требует worker-brief §1.3.
        """
        if not text or not text.strip():
            return None
        try:
            payload = build_command(
                source="telegram",
                client_id=make_telegram_client_id(int(chat_id)),
                text=text,
            )
        except ValueError as exc:
            self.get_logger().warning(
                f"⚠️ [AV-22] publish_avatar_command: невалидный payload: {exc}"
            )
            return None
        m = String()
        m.data = encode_command(payload)
        self._avatar_command_pub.publish(m)
        self.get_logger().info(
            f"🎮 [telegram/cmd] → /avatar/command request_id={payload['request_id']} "
            f"chat_id={chat_id} text={text[:80]!r}"
        )
        return payload["request_id"]

    def publish_tts(self, text: str, speech_id: Optional[str] = None) -> str:
        """Сказать текст роботом (агент ``telegram``, ADR-0150 PR-3); вернуть ``speech_id``.

        Старый код (commands.py say_handler, messages.py playvoice) зовёт
        ``node.publish_tts(text)`` напрямую; ``publish_tts_with_floor`` — то же
        после AcquireFloor(voice). Раньше реплика шла JSON-ом в
        ``/voice/dialogue/response`` или старый TTS-топик (по режиму);
        теперь — один ``SpeechRequest``, итог — ``SpeechEvent`` того же id.
        """
        if is_metrics_enabled():
            record_telegram_message("out", message_type="voice")
        return speech_client.say(self, Utterance(text=text, sink=Sink.SPEAKERS, speech_id=speech_id), agent="telegram")

    def publish_tts_with_floor(self, text: str, receipt_chat_id: Optional[int] = None):
        """AV-10: publish TTS, обернув в AcquireFloor(voice).

        ``receipt_chat_id`` - чат, которому уйдёт квитанция по ``SpeechEvent`` этой реплики (#3727); ``None`` -
        квитанции нет (старое поведение остальных вызывающих).

        Returns:
            ``AcquireResult`` — вызывающий код решает, что показать
            пользователю (например, погасить кнопки если
            ``granted=False``).
        """
        return self.supervisor.with_floor(Floor.VOICE, lambda: _say_with_receipt(self, text, receipt_chat_id))

    def publish_move_with_floor(self, twist):
        """AV-10: publish cmd_vel, обернув в AcquireFloor(teleop).

        Returns:
            ``AcquireResult`` — handler решает, показать ли ошибку
            «floor удерживает другой клиент» (например, Quest).
        """

        def _do_publish() -> None:
            self.cmd_vel_pub.publish(twist)

        return self.supervisor.with_floor(Floor.TELEOP, _do_publish)

    def publish_voice_audio_chunk(self, pcm_bytes: bytes) -> None:
        """AV-23: один PCM-чанк в /avatar/voice_in (radиo из Telegram).

        ``msg.data`` — это ``list(uint8)``, как ожидает ``sound_node``
        (он нормализует через ``bytes(msg.data)`` перед ``np.frombuffer``,
        см. ``voice_in_callback``). Поэтому заворачиваем именно bytes.
        """
        if self._voice_in_pub is None:
            return
        msg = AudioData()
        msg.data = list(pcm_bytes)
        self._voice_in_pub.publish(msg)

    def publish_voice_audio_stop(self) -> None:
        """AV-23: явный STOP в /voice/sound/stop после рации.

        ``sound_node.sound_stop_callback`` закрывает голосовой stream
        (он же используется для barge-in). Без него sound_node ждёт
        ``VOICE_SILENCE_TIMEOUT = 0.3 c`` — обычно ОК, но если оператор
        шлёт голосовое каждые 250 мс, watchdog не успевает.
        """
        msg = String()
        msg.data = "STOP"
        self._voice_stop_pub.publish(msg)

    @property
    def radio(self) -> RadioPublisher:
        """AV-23: per-chat /radio паблишер (handler'ы зовут его)."""
        return self._radio

    def _on_avatar_command_result(self, msg: String) -> None:
        """Relay /avatar/command_result into the originating Telegram chat.

        issue #1988 (шаг 4а): Telegram шлёт команду в /avatar/command с
        ``client_id='telegram:<chat_id>'``; супервизор (ТАРС) отвечает в
        /avatar/command_result с ``request_id='telegram:<chat_id>:<ts_ms>'``.
        Здесь извлекаем chat_id из request_id и уводим summary оператору
        тем же echo-путём, что диалоговые ответы (_response_queue →
        _chat_echo_worker). Несводимый request_id (uuid4 — malformed_input)
        → fallback на active-чат, иначе drop.
        """
        try:
            payload = json.loads(msg.data or "")
        except (json.JSONDecodeError, TypeError):
            return
        if not isinstance(payload, dict):
            return
        summary = str(payload.get("summary", "") or "").strip()
        if not summary:
            return
        ok = bool(payload.get("ok"))
        chat_id = self._resolve_avatar_result_chat(
            str(payload.get("request_id", "") or "")
        ) or self._active_chat_id
        loop, queue = self._telegram_loop, self._response_queue
        if not (loop and queue and chat_id):
            self.get_logger().debug(
                "Dropping avatar command_result (bot not ready / no chat)"
            )
            return
        text = summary if ok else f"⚠️ {summary}"
        try:
            loop.call_soon_threadsafe(queue.put_nowait, (int(chat_id), text))
        except (RuntimeError, TypeError) as exc:
            # Loop closed underneath us — drop rather than crash the executor.
            self.get_logger().error(
                f"Failed to schedule TG avatar result: {exc!r}"
            )

    @staticmethod
    def _resolve_avatar_result_chat(request_id: str) -> Optional[int]:
        """'telegram:<chat_id>:<ts_ms>' → int(chat_id); иначе None."""
        if not request_id:
            return None
        try:
            prefix, _ts = request_id.rsplit(":", 1)
        except (ValueError, AttributeError):
            return None
        if not prefix.startswith("telegram:"):
            return None
        try:
            return int(prefix[len("telegram:") :])
        except (TypeError, ValueError):
            return None

    async def _chat_echo_worker(self) -> None:
        """Consume dialogue responses and send them into the chat.

        Runs inside the telegram asyncio loop (started by
        ``_run_telegram``); the queue is only fed from the ROS thread via
        ``call_soon_threadsafe``.
        """
        queue = self._response_queue
        if queue is None:
            return
        sender = None
        try:
            while True:
                chat_id, text, role, kind, ref = _unpack(await queue.get())
                sender = _sender_of(self._telegram_app, sender, self.incoming.last)
                if sender is None:
                    continue
                try:
                    await _dispatch(
                        sender,
                        chat_id,
                        text,
                        role,
                        kind,
                        person_photo.ros_fetch(self),
                        ref,
                        clip_fetch=observe_video.ros_fetch(self),
                        asks=self.route_asks,
                        item_fetch=item_photo.ros_fetch(self),
                    )
                except Exception as exc:  # noqa: BLE001
                    self.get_logger().warning(f"Failed to echo LLM reply to chat {chat_id}: {exc!r}")
        except asyncio.CancelledError:
            if sender is not None:
                await sender.close()

    def _start_telegram_bot(self, token: str) -> None:
        threading.Thread(
            target=self._run_telegram_loop,
            args=(token,),
            daemon=True,
            name="telegram-bot",
        ).start()

    def _retry_sleep(self, seconds: float) -> None:
        """The wait between polling restarts. Tests override this with a no-op."""
        time.sleep(seconds)

    def _run_telegram_loop(self, token: str) -> None:
        # Issue #5061: the lock is taken BEFORE the loop, so a second
        # TelegramNode in this container (a check run via ``docker exec``)
        # dies here and never reaches getUpdates. The live bot keeps the
        # descriptor open for its whole life.
        try:
            self._polling_lock = polling_guard.PollingLock(polling_guard.POLLING_LOCK_PATH)
            self._polling_lock.acquire()
        except polling_guard.PollingLockHeld as held:
            self.get_logger().error(str(held))
            return
        attempt, delay = 0, 5.0
        while rclpy.ok():
            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)
            try:
                loop.run_until_complete(self._run_telegram(token))
                polling_guard.close_loop(loop, self.get_logger())
                return
            except Exception as e:  # noqa: BLE001 — any death of polling must retry, not go quiet
                attempt += 1
                d = (
                    polling_guard.conflict_backoff_s(attempt)
                    if polling_guard.is_conflict(e)
                    else min(delay * attempt, 60.0)
                )
                self.get_logger().error(
                    f"{polling_guard.CONFLICT_LOG} (attempt {attempt}, retry in {d:.0f}s)"
                    if polling_guard.is_conflict(e)
                    else f"Bot crashed ({attempt}): {e}. Retry in {d:.0f}s"
                )
                # Не голый loop.close(): работник эха и задачи приложения доигрываются, иначе трасса в журнале
                # на каждый сбой связи и неснятый индикатор хода (#6491).
                polling_guard.close_loop(loop, self.get_logger())
                self._retry_sleep(d)

    async def _run_telegram(self, token: str) -> None:
        app = Application.builder().token(token).build()
        app.bot_data["node"] = self
        self._telegram_app = app
        # Issue #1195 — echo path: capture the loop we run on and create
        # the queue the ROS thread feeds via call_soon_threadsafe. The
        # worker task lives inside this loop, so no cross-loop coroutine
        # scheduling (t_aad8e224).
        self._telegram_loop = asyncio.get_running_loop()
        self._response_queue = asyncio.Queue()
        self._echo_task = asyncio.create_task(self._chat_echo_worker())
        register_handlers(
            app,
            commands={name[:-8]: getattr(_cmds, name) for name in dir(_cmds) if name.endswith("_handler")},
            every_update=every_update_handler,
            callback=callback_handler,
            edited=edited_message_handler,
            voice=voice_message_handler,
            attachment=attachment_message_handler,
            text=text_message_handler,
            unknown_command=unknown_command_handler,
        )
        await app.initialize()
        await publish_menu(app.bot, self.get_logger())  # меню команд в клиенте - из той же таблицы, что обработчики
        await app.start()
        try:
            await app.updater.start_polling(poll_interval=1.0, timeout=30)
        except Exception as exc:
            self.get_logger().warning(f"start_polling failed: {exc!r}; outer loop will retry")
            raise
        # Issue #5061: python-telegram-bot swallows Conflict inside its own
        # polling task and keeps polling a dead session. Watch that task; when
        # it ends (or ends with Conflict), leave this function so the outer
        # loop restarts polling instead of sleeping forever on a mute channel.
        updater_task = getattr(app.updater, "_polling_task", None)
        try:
            if updater_task is None:
                while rclpy.ok():
                    await asyncio.sleep(1.0)
            else:
                while rclpy.ok() and not await polling_guard.watch_polling(updater_task):
                    pass
                if updater_task.done():
                    # The task ending IS the failure, even with no exception:
                    # python-telegram-bot swallows TelegramError inside the
                    # task, so a clean exit still means getUpdates stopped.
                    # Raising (not returning) makes the outer loop restart it.
                    conflict = _task_error(updater_task)
                    if polling_guard.is_conflict(conflict):
                        self.get_logger().error(polling_guard.CONFLICT_LOG)
                        raise conflict
                    self.get_logger().error(
                        "Telegram polling task ended on its own; restarting so the channel is not left dead"
                    )
                    raise RuntimeError("telegram polling task ended")
        finally:
            # Дождаться работника эха, а не только отменить: на отмене он снимает индикатор хода в чате (#6491).
            echo_task, self._echo_task = self._echo_task, None
            await polling_guard.cancel_and_wait(echo_task, self.get_logger())
            await app.updater.stop()
            await app.stop()
            await app.shutdown()


def main(args=None):
    journal_package_lines()
    rclpy.init(args=args)
    node = TelegramNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # AV-10: остановить heartbeat / освободить floors перед destroy.
        sup = getattr(node, "supervisor", None)
        if sup is not None:
            try:
                sup.shutdown()
            except Exception as exc:  # noqa: BLE001
                node.get_logger().warning(f"supervisor shutdown failed: {exc!r}")
        node.destroy_node()
        shutdown_rclpy(rclpy)  # обработчик SIGINT мог закрыть контекст сам - без RCLError и «failure 1» (ros_exit)


if __name__ == "__main__":
    main()
