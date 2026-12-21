"""ROS2-нода rob_box_quest — Zenoh-мост + teleop + dead-man + safety.

Источник истины: docs/architecture/meta-quest-api.md §5/§6/§9,
docs/adr/0027 §3.3 (dead-man, watchdog, emergency B),
docs/plans/2026-08-24-meta-quest-telepresence.md §1.3.

Что делает:
1. Поднимает aiohttp WSS server (Phase 1.2) внутри ROS executor.
2. QuestBridge имплементирует Protocol из ws_server.py:
   - publish_quest → TeleopController.consume + publish cmd_vel_quest
   - publish_emergency → publish cmd_vel_emergency (edge)
   - feed_client_alive → reset Watchdog
   - emergency_stop → TeleopController.emergency_stop + close WS
3. Периодический tick loop (30 Гц) — TeleopController.tick → publish.
4. Watchdog loop — если клиент молчит > 0.5 с → emergency_stop.
5. Подписка на /odom для robot_status aggregation (Phase 1.3: базовый,
   в Phase 1.6 — battery/wifi).

Запуск:
    ros2 run rob_box_quest quest_node
    # или
    python3 -m rob_box_quest.quest_node
"""

from __future__ import annotations

import asyncio
import json
import logging
import math
import threading
import time
from typing import Any, Callable, Optional

# Phase 2 (issue #2002, ADR-0051 §2.1): kind-значения для
# ``Command.msg`` (должны совпадать с
# ``rob_box_supervisor_msgs/msg/Command.msg`` — uint8). Дублируем как
# int-константы, чтобы quest_node не зависел от IDL на mock-стенде.
_KIND_ACQUIRE_FLOOR: int = 1
_KIND_RELEASE_FLOOR: int = 2
_KIND_SET_AVATAR_MODE: int = 3

from audio_common_msgs.msg import AudioData
from geometry_msgs.msg import PolygonStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import BatteryState, CompressedImage, LaserScan
from rob_box_dialog_msgs.msg import SpeakerResult, SpeechEvent, SpeechRequest
from std_msgs.msg import String

# issue #1988 — константа топика ответа ТАРС (единый источник правды).
from rob_box_core import speech_client, voice_state
from rob_box_core.avatar_command import AVATAR_COMMAND_RESULT_TOPIC
from rob_box_core.speech_segmentation import (
    DEFAULT_ROBOT_VOICE_CONFIG,
    DEFAULT_WAKE_CONFIG,
    PhraseSegmenter,
)

from .core.nav_goal import NavGoalRequest, pose_with_age  # noqa: E402
from .core.safety import Watchdog
from .core.service_watch import ServiceWatch
from .core.tars_status import TarsStatusRelay, tars_voice  # noqa: E402
from .core.waypoints import WaypointsRelay  # noqa: E402
from .core.mind_feed import MindRelay  # noqa: E402
from .core.mind_tasks import MindTasks  # noqa: E402
from .core.ceiling_tags import CeilingTagsRelay  # noqa: E402
from .core.localization_guard import LocalizationGuardRelay  # noqa: E402
from .core.observe_feed import ObserveRelay  # noqa: E402
from .core.hil_state import HilStateRelay  # noqa: E402
from .core.nav_activity import NavActivityRelay, subscribe_nav_activity  # noqa: E402
from .server.stream_sources import ROS_STREAMS_ALWAYS, StreamSources  # noqa: E402
from .core import tars_console  # noqa: E402
from .core.teleop import TeleopController
from .server.client_silence import console_was_driving
from .server.session import WATCHDOG_TIMEOUT_S as SESSION_WATCHDOG_TIMEOUT_S
from .server.stream_size import DEFAULT_RESIZE_JPEG_QUALITY
from .server.ws_server import (
    NoOpBridge,
    WSSServer,
    apply_arbiter_state,
    build_app,
    close_sessions_on_client_silence,
)
from .streams.alerts import Alert, AlertThresholds, evaluate_alerts
from .avatar_state_codec import AvatarStateIntake, node_warning, report_missing_avatar_state_decoder
from .log_setup import configure_package_logging
from .map_start_fetch import MapStartFetcher
from .supervisor_call import call_supervisor, report_service_visibility
from .type_watcher import TypeWatcher
from .streams.battery import parse_battery_json, voltage_to_pct
from .streams.lidar import LidarScanRelay
from .nav2_goal import Nav2GoalBridge, create_nav2_goal_bridge  # noqa: E402
from .dock_bridge import create_dock_bridge  # noqa: E402
from .drive_goals import DriveGoals, report_dock_service  # noqa: E402
from .core.dock import DEFAULT_DOCK_ID, DEFAULT_DOCK_TYPE  # noqa: E402
from .streams.nav_path import (  # noqa: E402
    NAV_PATH_FRAME,
    NavPathThrottle,
    decimate_path,
    encode_nav_path,
    path_msg_points,
)
from .streams.depth import depth_compressed_to_jpeg
from .streams.frame_stamp import stamp_jpeg, stamp_seconds
from .streams.local_nav import LOCAL_POSE_DEMAND, LocalNavStreams, local_layers_demand
from .streams.occupancy import encode_map_2d, grid_to_png
from .streams.provider import CameraFrame, CameraProvider
from .streams.registry import STREAM_CATALOG
from .streams.ros_demand import DemandDrivenSubscriptions
from .streams.status import StatusAggregator
from .streams.voice_state import send_voice_state
from .streams.voice_picker import (
    operator_voice_kept,
    operator_voice_of,
    pick_voice,
    probe_source_alive,
    robot_voice_of,
    set_voice_request,
    voices_cache_verdict,
    voices_snapshot,
)
from .streams.wifi import read_wifi_rssi
from .faces_relay import FacesRelay  # noqa: E402
from .streams.detections import (  # noqa: E402
    FRAME_CLEAR_DEMAND,
    DetectionFrames,
    detections_demand,
    subscribe_frame_clear,
    subscribe_vision_events,
)

#: Таймер кадров рамок (#6037): кадр без продолжения и пустой кадр после тишины.
DETECTIONS_TICK_S = 0.1
from .tars_stage_relay import TarsStageRelay  # noqa: E402

log = logging.getLogger(__name__)

# Throttle публикации cmd_vel_quest (meta-quest-api.md §9):
# "не чаще 30 Гц, на повторный seq сервер отбрасывает".
# У нас — fixed-rate 30 Гц.
PUBLISH_RATE_HZ: float = 30.0
PUBLISH_PERIOD_S: float = 1.0 / PUBLISH_RATE_HZ

# map_2d: минимальный интервал между PNG-кадрами карты. rtabmap
# перепубликует /rtabmap/map чаще, чем решётка реально меняется, а кодирование
# 958×744 в PNG на Pi стоит миллисекунды и сотни килобайт трафика. Поза робота
# едет отдельным лёгким кадром (см. Bridge.publish_map_pose), так что карта под
# ногами не отстаёт от движения даже при редком PNG.
MAP_PNG_MIN_PERIOD_S: float = 5.0

# map_2d: как часто перевысылать последний PNG, даже если карта не менялась.
# Кадры — не история: клиент, подключившийся между двумя обновлениями
# rtabmap, иначе остался бы вообще без карты (а rtabmap перепубликует её
# только когда решётка выросла — это могут быть минуты). Перевысылка берёт
# УЖЕ закодированный PNG из кэша, так что стоит она только трафика:
# ~120 KB на реальной карте робота, то есть ~12 KB/с — на фоне 800 KB/с
# одной потолочной камеры это шум.
MAP_PNG_RESEND_PERIOD_S: float = 4.0

# Wire-режим голоса (meta-quest-api.md §5) → voice_input_mode (ADR-0027 §3.4).
# Маппинг живёт здесь, потому что quest-сервер — точка перевода wire→ROS.
WIRE_TO_VOICE_INPUT_MODE: dict[str, str] = {
    "off": "respeaker",
    "passthrough": "quest_passthrough",
    "ttts_proxy": "quest_ttts",
    "stt_llm": "quest_stt",
    "llm_formalize": "quest_llm_formalize",
}

# issue #1992 observability: публикация в /audio/quest_wake раньше не
# логировалась вовсе — «клиент не шлёт wake» и «мост не публикует»
# выглядели в docker logs одинаково (тишина). Первый пакет — сразу INFO,
# дальше сводка раз в это окно (см. QuestBridge._note_wake_audio_publish).
WAKE_AUDIO_LOG_INTERVAL_S: float = 10.0

# issue #3253 (Ш2) — стадии ТАРС-в-шлем (ADR-0078 §3.6).
# supervisor публикует сюда thinking (старт LLM) и idle (ход без речи в шлем).
AVATAR_TARS_STAGE_TOPIC: str = "/avatar/tars/stage"
# Реплика ТАРС в шлем — ``SpeechRequest(sink=headset)`` владельцу речи, её конец — ``SpeechEvent`` с тем же
# speech_id (speech_client.SPEECH_REQUEST_TOPIC / SPEECH_EVENT_TOPIC, #4252). Приёмник шлема — одна строка.
HEADSET_SINK: str = "headset"
# Период опроса трекера стадий: отложенный idle после конца звука.
TARS_STAGE_TICK_S: float = 0.1

# Защёлкнутая тема со списком голосов активного провайдера (издаёт ``tts_node``). Узел на неё подписан и у неё же
# спрашивает, виден ли издатель: пока виден — список в силе (issue #5831).
VOICES_TOPIC: str = "/voice/tts/voices"


def _notify_tars_barge_in(node: Any) -> None:
    """issue #3253 (Ш2): PTT оборвал реплику ТАРС → реле стадий шлёт idle.

    Модульная функция, а не метод QuestBridge: класс-бюджет ADR-0145.
    В unit-тестах моста ``node`` — стаб без реле: тогда no-op.
    """
    relay = getattr(node, "_tars_relay", None)
    if relay is not None:
        relay.on_barge_in()


class _AlwaysActiveWSServer:
    """Заглушка для юнит-тестов: при отсутствии реального WSSServer считаем
    что «есть активная сессия» (1) — _publish_zero() будет лить нули как
    раньше, чтобы старая логика тестов осталась валидной."""

    def get_active_sessions(self) -> int:
        return 1

    # AV-16: снимок /avatar/state в заглушке никому не рассылается (Bridge без ws_server):
    # разница пустая, рассылка ничего не делает — этого хватает ws_server.apply_arbiter_state.
    def update_floor_cache(self, snapshot: Any) -> Any:
        from rob_box_quest.core.floor import FloorViewUpdate

        return FloorViewUpdate.from_diff(prev=snapshot, next_snapshot=snapshot)

    def broadcast_state_update(self, payload: bytes) -> int:  # noqa: ARG002
        return 0


def _stop_msg() -> String:
    """String("STOP") — команда остановки воспроизведения/стрима."""
    m = String()
    m.data = "STOP"
    return m


def _string_msg(value: str) -> String:
    """std_msgs/String с заданным значением."""
    m = String()
    m.data = value
    return m


# PNG magic (89 50 4E 47 0D 0A 1A 0A) — используется, чтобы отрезать
# ConfigHeader у compressedDepth (см. _strip_compressed_depth_header).
_PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"


def _strip_compressed_depth_header(data: bytes) -> Optional[bytes]:
    """Отрезать ConfigHeader у image_transport ``compressedDepth``.

    Диагностика (2026-09-08, issue #2138.B продолжение): ``compressedDepth``
    — это НЕ голый PNG. Перед PNG-байтами image_transport кладёт бинарный
    ``ConfigHeader`` (12 байт: int32 format + float depthQuantA + float
    depthQuantB). Проверено на роботе (``ros2 topic echo`` через
    rclpy-скрипт по /camera/camera/depth/image_rect_raw/compressedDepth):

        FORMAT_FIELD: '16UC1; compressedDepth'
        FIRST_32_BYTES_HEX: 00000000ffff0000d8a37a7589504e470d0a1a0a...
        PNG_MAGIC_AT_OFFSET: 12

    ``_on_depth_image`` раньше форвардил ``msg.data`` как есть (комментарий
    «Клиент Quest отрисует их как есть» не учитывал этот заголовок).
    Клиент (``webxr_client/src/scene/video_panel.ts:ingestJpeg``) кладёт
    payload в ``Blob`` и декодирует через ``createImageBitmap()`` —
    браузер ищет PNG-сигнатуру С НАЧАЛА потока, не находит (мешают 12
    байт ConfigHeader) и тихо роняет промис (``droppedCount`` растёт,
    панель остаётся пустой, ни строки в консоли). Тот же формат уже
    корректно обрабатывается в ``rob_box_telegram/handlers/commands.py``
    (``_depth_compressed_to_jpeg``) — тем же способом (поиск PNG-сигнатуры
    вместо жёсткого ``[12:]``, т.к. длина ConfigHeader форматно-зависима).

    Возвращает None, если PNG-сигнатура не найдена (RVL-сжатие или иной
    формат, который так просто не отрисовать) — вызывающий код тогда
    кадр не публикует.
    """
    offset = data.find(_PNG_SIGNATURE)
    if offset == -1:
        return None
    return data[offset:]


def _read_alert_thresholds(node) -> AlertThresholds:
    """Читает ROS-параметры в AlertThresholds. Выделено в функцию, чтобы
    тесты могли использовать ту же логику без rclpy-ноды."""
    return AlertThresholds(
        battery_low_pct=int(node.get_parameter("alert_battery_low_pct").value),
        battery_hysteresis_pct=int(
            node.get_parameter("alert_battery_hysteresis_pct").value
        ),
        wifi_weak_dbm=int(node.get_parameter("alert_wifi_weak_dbm").value),
        wifi_hysteresis_dbm=int(node.get_parameter("alert_wifi_hysteresis_dbm").value),
        stuck_timeout_s=float(node.get_parameter("alert_stuck_timeout_s").value),
        stuck_cmd_eps=float(node.get_parameter("alert_stuck_cmd_eps").value),
        hold_ms=int(node.get_parameter("alert_hold_ms").value),
    )


def _declare_arbiter_state_max_age_s(node) -> float:
    """Объявить и прочитать параметр ``arbiter_state_max_age_s`` — срок свежести снимка арбитра, секунды (#5621).

    0 — срока нет: консоль на роботе, арбитр на той же плате. Стек площадки (``docker/site``) задаёт срок через
    ``QUEST_ARBITER_STATE_MAX_AGE_S``: там арбитр слышен только через линк до робота, и без свежего
    ``/avatar/state`` руль неизвестен — узел его не выдаёт и не держит (``server/arbiter_watch.py``).

    Тип параметра не закреплён: «3» из окружения вместо «3.0» не должно ронять узел на старте. Отрицательное
    значение читается как 0.
    """
    # Импорт здесь, а не в шапке: модуль читают и тесты без ROS, со своим списком заглушек.
    from rcl_interfaces.msg import ParameterDescriptor

    node.declare_parameter("arbiter_state_max_age_s", 0.0, ParameterDescriptor(dynamic_typing=True))
    max_age_s = max(0.0, float(node.get_parameter("arbiter_state_max_age_s").value))
    if max_age_s > 0.0:
        node.get_logger().info(
            f"Срок свежести снимка арбитра {max_age_s:.1f} с: без свежего /avatar/state руль неизвестен, "
            "узел его не выдаёт (консоль площадки, #5621)"
        )
    return max_age_s


def _read_static_build(node) -> Optional[str]:
    """Прочитать имя сборки клиента, которую отдаёт консоль, и записать его в журнал (#5721).

    Имя стоит в ``index.html`` каталога статики (``server/static_build.py``). Его получает каждая страница в
    ``WELCOME.client_build`` и сверяет со своим: так видно, что страница в шлеме открыта до замены консоли.
    """
    from .server.static_build import read_static_build

    static_build = read_static_build()
    if static_build is None:
        node.get_logger().info(
            "Сборка клиента в статике не названа (нет index.html или мета-тега rob-box-build): "
            "страницам сверять свою сборку не с чем"
        )
    else:
        node.get_logger().info(f"Сборка клиента в статике: {static_build}")
    return static_build


class OdomMotionTracker:
    """Следит за движением робота по ``/odom`` для ROBOT_STUCK детектора.

    Алгоритм:
      - берём pose (x,y) из последнего /odom;
      - сравниваем с прошлым — если дистанция > ``eps_m``, считаем что
        робот реально двигался (сбрасываем счётчик);
      - иначе накапливаем ``motion_s`` секунд (от monotonic).

    Считаем по 2D-плоскости (x,y) потому что твист — плоский; z и
    orientation используем только если 2D-плоскости нет (одометрия
    в стартовом положении).

    ``odom_motion_s`` сбрасывается в 0 при движении. Для
    ROBOT_STUCK важно «сколько секунд не двигался» — это и есть
    основное поле, передаваемое в ``evaluate_alerts``.
    """

    def __init__(self, eps_m: float = 0.01) -> None:
        self._eps_m2 = eps_m * eps_m
        self._last_x: Optional[float] = None
        self._last_y: Optional[float] = None
        self._last_motion_monotonic: Optional[float] = None

    def update(self, x: float, y: float, now_monotonic: float) -> float:
        """Обновить позицию, вернуть секунды с последнего видимого движения."""
        if self._last_x is None or self._last_y is None:
            self._last_x = float(x)
            self._last_y = float(y)
            self._last_motion_monotonic = now_monotonic
            return 0.0
        dx = float(x) - self._last_x
        dy = float(y) - self._last_y
        if (dx * dx + dy * dy) > self._eps_m2:
            self._last_x = float(x)
            self._last_y = float(y)
            self._last_motion_monotonic = now_monotonic
            return 0.0
        if self._last_motion_monotonic is None:
            self._last_motion_monotonic = now_monotonic
            return 0.0
        return float(now_monotonic - self._last_motion_monotonic)

    def seconds_since_last_motion(self, now_monotonic: float) -> Optional[float]:
        """Секунд с момента последнего видимого движения, ``None`` если
        ещё ни одного /odom не приходило. Используется в
        ``QuestNode._on_alert_timer`` для ROBOT_STUCK detector'а.
        """
        if self._last_motion_monotonic is None:
            return None
        return float(max(0.0, now_monotonic - self._last_motion_monotonic))


class QuestBridge:
    """Реализация Bridge Protocol из ws_server.py через rclpy publishers.

    Хранит TeleopController (один на Phase 1) и Watchdog.
    Publish из event-loop aiohttp безопасен (rclpy thread-safe).
    """

    def __init__(
        self,
        node: "QuestNode",
        cmd_vel_quest_pub,
        cmd_vel_emergency_pub,
        ws_server: Optional[WSSServer] = None,
        voice_in_pub=None,
        stop_speech: Optional[Callable[[], None]] = None,
        sound_stop_pub=None,
        stt_in_pub=None,
        quest_wake_pub=None,  # issue #1992: /audio/quest_wake (wake-канал → stt_node)
        wake_stream_pub=None,  # ADR-0071 step 5a: /avatar/wake_stream observability
        set_voice_mode_pub=None,
        set_voice_pub=None,
        preview_voice_pub=None,
        voice_pipeline_pub=None,  # Шаг 4б (t_80e7aa1e): /avatar/voice_pipeline (grip cfg)
        voices_cache_ttl_sec: float = 300.0,
        # Виден ли издатель темы списка голосов (issue #5831): функция без аргументов → bool. None — спросить нечем.
        voices_source_alive=None,
        heartbeat_pub=None,  # AV-19: publisher in /teleop_heartbeat
        # Phase 2 (issue #2002): QuestNode шлёт supervisor-API команды
        # через ЕДИНЫЙ /supervisor/execute (ExecuteCommand.srv,
        # ADR-0051 §2.1). supervisor.execute(Command) реально
        # проксирует в avatar_arbiter (LockManager/FSM), supervisor
        # только мост.
        supervisor_execute_client=None,
        avatar_state_subscription=None,
    ) -> None:
        self._node = node
        self._pub_quest = cmd_vel_quest_pub
        self._pub_emergency = cmd_vel_emergency_pub
        # Рация (P3): голос оператора + STOP-каналы. None в unit-тестах моста.
        self._voice_in_pub = voice_in_pub
        # ADR-0150 PR-3: отмена речи робота одним клиентом (SpeechCancel).
        self._stop_speech = stop_speech
        self._sound_stop_pub = sound_stop_pub
        # Робот-голос (P7): буфер PCM → /audio/quest_in (STT).
        self._stt_in_pub = stt_in_pub
        # issue #1992: wake-канал (stream_id=2) → /audio/quest_wake, читает
        # stt_node.quest_wake_audio_callback (маршрутизатор в /avatar/stt/result
        # при вейке «ТАРС», целевая §7.1/§9.1). None в unit-тестах моста →
        # publish_quest_wake_audio no-op.
        self._quest_wake_pub = quest_wake_pub
        # ADR-0071 step 5a: wake-channel observability.
        # None в unit-тестах моста → set_wake_stream_state no-op.
        self._wake_stream_pub = wake_stream_pub
        self._wake_active = False
        # issue #2135: сегментатор wake-потока. До него мост публиковал
        # КАЖДЫЙ 20мс-кадр отдельным AudioData, а stt_node распознаёт каждое
        # сообщение целиком — на 640 байтах распознавание всегда пусто, вейк
        # «ТАРС» из шлема не мог сработать в принципе. Теперь кадры копятся и
        # уходят одной фразой — см. rob_box_core.PhraseSegmenter
        # (issue #2199: единый сегментатор вместо четырёх правил).
        self._wake_segmenter = PhraseSegmenter(DEFAULT_WAKE_CONFIG)
        # issue #1992 observability: счётчики публикации в /audio/quest_wake.
        # См. publish_quest_wake_audio / _note_wake_audio_publish.
        self._wake_audio_publish_count = 0
        self._wake_audio_publish_bytes = 0
        self._wake_audio_window_count = 0
        self._wake_audio_window_bytes = 0
        self._wake_audio_last_log_ts: Optional[float] = None
        # voice_mode → супервизор (ADR-0028 S5): /avatar/set_voice_mode.
        self._set_voice_mode_pub = set_voice_mode_pub
        # AV-27 / issue #1919 — set_voice / preview_voice → супервизор.
        self._set_voice_pub = set_voice_pub
        self._preview_voice_pub = preview_voice_pub
        # Шаг 4б (issue #1989, t_80e7aa1e) — конфиг пайплайна грипа →
        # супервизор. ADR-0087: AV-28 set_voice_preset/language (легаси
        # style-путь) удалён — этот канал теперь единственный для стиля/языка.
        # /avatar/voice_pipeline, payload JSON {llm_enabled, preset, language}.
        # None в unit-тестах моста → publish_voice_pipeline no-op + warn.
        self._voice_pipeline_pub = voice_pipeline_pub
        # AV-19: publisher в /teleop_heartbeat. None в unit-тестах —
        # тогда relay_teleop_heartbeat будет no-op (см. его комментарий).
        self._heartbeat_pub = heartbeat_pub
        # Phase 2 (issue #2002): supervisor service-client — ЕДИНЫЙ
        # /supervisor/execute (ExecuteCommand). Legacy Trigger-клиенты
        # на /avatar_arbiter/{acquire_floor,release_floor,set_avatar_mode}
        # удалены в Phase 2 C3 (см. ADR-0013 — incremental delivery).
        # None в unit-тестах моста; реальный клиент создаётся в QuestNode
        # и прокидывается через ``supervisor_execute_client=``. Sync-обёртки
        # supervisor_acquire_floor / supervisor_release_floor /
        # supervisor_set_mode живут ниже и идут через _srv_execute.
        self._srv_execute = supervisor_execute_client
        self._state_sub = avatar_state_subscription
        # Локальный кеш последнего /avatar/state snapshot (msgpack bytes).
        # None до первого прихода callback-а; Bridge.supervisor_state() → None.
        self._avatar_state_cache: Optional[bytes] = None
        # Разбор строки темы кодеком супервизора; отказ — редкое предупреждение (#5559).
        self._avatar_state_intake = AvatarStateIntake(warn=node_warning(node))
        # Lock для cache update — не rclpy-thread-safe, ROS-callback-и
        # и WS-handler-ы (aiohttp loop) пишут/читают параллельно.
        self._avatar_state_lock = threading.Lock()
        # Текущий голосовой режим: "radio" (рация, default) | "robot_voice".
        self._voice_mode: str = "radio"
        # issue #2199: robot_voice использует общий PhraseSegmenter с peak-VAD
        # (аналог старой VOICE_SILENCE_THRESHOLD=500 / TIMEOUT=300мс; см.
        # DEFAULT_ROBOT_VOICE_CONFIG). Клиент VAD не делает на PTT-канале —
        # сегментирует сервер, пока грип зажат.
        self._voice_segmenter = PhraseSegmenter(DEFAULT_ROBOT_VOICE_CONFIG)
        # ws_server может быть None в юнит-тестах. В проде QuestNode всегда
        # передаёт реальный WSSServer — иначе _publish_zero() вернёт True
        # через заглушку и поведение будет как «есть активная сессия».
        self._ws_server = ws_server or _AlwaysActiveWSServer()
        self._teleop = TeleopController()
        self._watchdog = Watchdog(timeout_s=SESSION_WATCHDOG_TIMEOUT_S)
        # Edge-флаг: один emergency per link-loss до reset() (анти-спам).
        self._emergency_published: bool = False
        # Маппинг camera ui_name → device_id (для on_frame callback из CameraProvider).
        self._camera_id_to_ui: dict[str, str] = {}
        # map_2d: геометрия последней карты (res, w, h, origin_x, origin_y) —
        # нужна, чтобы лёгкий кадр «только поза» нёс те же размеры, что PNG.
        self._map_info: Optional[tuple[float, int, int, float, float]] = None
        # Последний закодированный PNG + отметки времени: когда кодировали
        # (дроссель на CPU) и когда в последний раз отправили (перевысылка
        # для поздно подключившихся клиентов).
        self._map_png: Optional[bytes] = None
        self._map_png_encoded_ts: float = 0.0
        self._map_png_sent_ts: float = 0.0
        # lidar_2d: скан кодирует и отдаёт LidarScanRelay; битый скан он пропускает, узел не падает.
        self._lidar_relay = LidarScanRelay(lambda payload: self.publish_frame("lidar_2d", payload))
        # ── AV-27 voices-cache ────────────────────────────────────────────
        # Кэш последнего /voice/tts/voices (latched, TRANSIENT_LOCAL). tts_node издаёт список вслед за каждым
        # provider_state (старт, смена провайдера или голоса, удачная реплика); по расписанию не повторяет.
        # Поэтому список в силе, пока у темы виден издатель (``voices_source_alive``), а срок годности считается
        # только с момента, когда издатель пропал (issue #5831: раньше срок шёл с получения, и стоило роботу
        # пять минут помолчать, как меню выбора голоса пустело). Правило —
        # ``streams.voice_picker.voices_cache_verdict``.
        self._voices_cache: list[dict[str, Any]] = []
        self._voices_cache_ts: float = 0.0
        self._voices_cache_ttl_sec: float = float(voices_cache_ttl_sec)
        self._voices_cache_lock = threading.Lock()
        self._voices_source_alive = voices_source_alive
        # Когда издатель темы последний раз был виден (time.monotonic()); 0 — ещё не видели.
        self._voices_source_seen_ts: float = 0.0
        # Кэш активного провайдера + голоса (/voice/tts/provider_state).
        self._active_provider: str = ""
        self._active_voice: str = ""
        # Голос ТАРС (#5827, provider_state.operator_voice): None — робот голоса агентов не различает, "" — ТАРС
        # говорит голосом личности.
        self._operator_voice: Optional[str] = None
        # Сохраняем loop aiohttp для отправки STATE_UPDATE из ROS-callback-а.
        # None до тех пор, пока ``QuestNode._start_aiohttp()`` не сходится.
        self._aio_send_loop: Optional[asyncio.AbstractEventLoop] = None
        # Captain Bridge волна 2 (issue #3151): nav-цель → Nav2 и путь
        # /plan → nav_path. ``_nav2`` = None в unit-тестах и в образе без
        # nav2_msgs — тогда nav_goal честно nack'ается nav2_unavailable.
        self._nav2: Optional[Nav2GoalBridge] = None
        # Цели консоли — nav-цель и стыковка со станцией (#6302): правила у них общие (drive_goals.py). Команды
        # стыковки берут объект как ``bridge.goals`` (server/dock_cmd.py), как экран «ЛИЦА» — ``bridge.faces``.
        self.goals = DriveGoals(node.get_logger(), lambda: self._teleop.is_emergency)
        self._nav_path_throttle = NavPathThrottle()
        self._nav_path_frame_warned = False

    def set_aio_send_loop(self, loop: Optional[asyncio.AbstractEventLoop]) -> None:
        """Запомнить aiohttp-loop для потокобезопасной отправки STATE_UPDATE.

        Вызывается из :py:meth:`QuestNode._start_aiohttp` (раньше аналогичный
        hook уже был у ``WSSServer.set_send_loop`` — теперь и Bridge, потому
        что supervisor-* callbacks на Bridge идут ВНЕ aiohttp thread (ROS
        executor), а ``broadcast_state_update`` в WSSServer — это send_bytes,
        требующий async-loop.
        """
        self._aio_send_loop = loop

    # --- Bridge Protocol -------------------------------------------------

    def publish_quest(self, linear: float, angular: float) -> None:
        """Bridge.feed из ws_server на teleop_twist.

        Phase 1.3: просто публикуем cmd_vel_quest с текущими значениями.
        Контроллер (dead-man) живёт на стороне клиента: при отпускании
        grip клиент шлёт JSON_CMD{cmd:'teleop_twist', deadman:false} →
        мы публикуем нулевой Twist (это обеспечивается самим клиентом).
        Здесь мы публикуем те значения, которые присланы (clamping внутри
        TeleopController).
        """
        now = time.monotonic()
        twist = self._teleop.consume(linear, angular, deadman=True, now_monotonic=now)
        if twist is None:
            # consume вернул None (emergency) → публикуем нулевой Twist
            # чтобы twist_mux увидел timeout и emergency_stop выиграл.
            self._publish_zero()
            return
        msg = Twist()
        msg.linear.x = float(twist.linear_x)
        msg.angular.z = float(twist.angular_z)
        self._pub_quest.publish(msg)

    def publish_emergency(self) -> None:
        """Edge-triggered: ОДИН Twist в cmd_vel_emergency + ОДИН WARNING.

        twist_mux видит timeout 0.1 с на cmd_vel_emergency (priority 255)
        → effective cmd_vel = 0, держится до нового feed() или reset().
        Повторные вызовы до reset() — no-op (анти-спам в логах и по сети).
        """
        if self._emergency_published:
            return
        self._emergency_published = True
        self._node.get_logger().warning(
            "🛑 EMERGENCY STOP from Quest client — publishing cmd_vel_emergency"
        )
        self._pub_emergency.publish(Twist())

    def feed_client_alive(self) -> None:
        """Клиент прислал валидный фрейм → сброс watchdog + снять edge."""
        self._watchdog.feed(time.monotonic())
        self._emergency_published = False

    def emergency_stop(self) -> None:
        """Зафиксировать emergency lock (клиент прислал stop_emergency).

        #3151: вместе с телеопом отменяем и nav-цель, #6302 — и стыковку. cmd_vel_emergency —
        один Twist с timeout 0.1 с в twist_mux, после которого Nav2 снова
        выиграл бы мультиплексор и поехал дальше. Watchdog-трип (оператор
        пропал) идёт сюда же: цель, выставленная из VR, без оператора не
        доезжает.
        """
        self._teleop.emergency_stop()
        self._publish_zero()
        for stopped in self.goals.stop_all():
            self._node.get_logger().warning(f"🛑 emergency: отменена {stopped}")

    def publish_frame(self, ui_name: str, payload: bytes) -> None:
        """Bridge.publish_frame — пересылает payload в WS-подписчикам."""
        # Передаём в WSSServer, тот сам знает про сессии и стримы.
        self._ws_server.broadcast_frame(ui_name, payload)

    def available_streams(self) -> list[dict[str, Any]]:
        """Список стримов для JSON_CMD{cmd:stream_list}."""
        items: list[dict[str, Any]] = []
        for name, spec in STREAM_CATALOG.items():
            items.append(
                {
                    "topic": name,
                    "topic_id": spec.topic_id,
                    "kind": spec.kind.value,
                    "source": spec.source,
                    "default_quality": spec.default_quality,
                    "description": spec.description,
                }
            )
        return items

    # --- Voice passthrough (рация, P3) ---------------------------------

    def publish_voice_barge_in(self) -> None:
        """PTT start: SpeechCancel всей речи робота + /voice/sound/stop (barge-in)."""
        # issue #3253 (Ш2): клиент на PTT уже оборвал реплику ТАРС в шлеме —
        # закрываем её стадию и на сервере (tars_state idle), иначе экран
        # ждёт конца звука, которого не будет.
        _notify_tars_barge_in(self._node)
        if self._stop_speech is None or self._sound_stop_pub is None:
            return
        self._stop_speech()
        self._sound_stop_pub.publish(_stop_msg())

    def publish_voice_audio(self, payload: bytes) -> None:
        """VOICE_AUDIO (stream_id=1, PTT): radio → /avatar/voice_in; robot_voice → EOU-детекция.

        В robot_voice PCM НЕ стримим в динамик, а буферизуем. По тишине
        (конец фразы, пока грип ещё зажат) буфер уходит одним AudioData в
        /audio/quest_in (STT) — распознавание успевает до отпускания грипа.
        """
        if self._voice_mode == "robot_voice":
            # issue #2199: общий PhraseSegmenter с peak-VAD. Кадры-тишины
            # не открывают новую фразу, фразу закрывает таймерный tick().
            phrase = self._voice_segmenter.add_frame(payload, time.monotonic())
            if phrase is not None:
                self._publish_voice_phrase(phrase)
            return
        if self._voice_in_pub is None:
            return
        msg = AudioData()
        msg.data = list(payload)
        self._voice_in_pub.publish(msg)

    def publish_quest_wake_audio(self, payload: bytes) -> None:
        """VOICE_AUDIO (stream_id=2, wake-channel) → ОДНА AudioData на фразу.

        Клиент уже отфильтровал silence через RMS VAD с hangover 200 мс
        (voice_capture.ts), здесь payload всегда содержит речь — но это
        отдельный кадр 20 мс / 640 байт, а не фраза.

        issue #2135: раньше каждый такой кадр уходил в /audio/quest_wake
        отдельным сообщением, а stt_node.quest_wake_audio_callback гоняет
        полный цикл распознавания на КАЖДОЕ сообщение — распознавание 20 мс
        всегда возвращает пусто, поэтому вейк «ТАРС» из шлема не мог
        сработать никогда (лог робота 2026-09-08: «Получена фраза: 0.02с
        (640 bytes)» → «ОТКЛОНЕНО (пустое)» на каждом кадре). Теперь кадры
        копятся в :class:`WakePhraseSegmenter` и уходят одной AudioData на
        фразу — то есть тот контракт топика, который stt_node и так
        предполагает в своём докстринге («распознаём VAD-сегмент»).

        Фразу закрывает пауза в потоке кадров; закрыть её по паузе может
        только :meth:`tick_wake_audio` (кадры перестали приходить →
        publish_quest_wake_audio больше не вызывается). Здесь фраза
        отдаётся, только если кадр открыл новую (пауза перед ним) или буфер
        упёрся в потолок.

        ``self._quest_wake_pub`` — None в unit-тестах моста (конструируются
        без ROS) → no-op, как publish_voice_audio.
        """
        if self._quest_wake_pub is None:
            return
        phrase = self._wake_segmenter.add_frame(payload, time.monotonic())
        if phrase is not None:
            self._publish_wake_phrase(phrase)

    def tick_wake_audio(self, now_monotonic: float) -> None:
        """Таймерный тик (30 Гц): закрыть wake-фразу по паузе в потоке кадров.

        issue #2135: оператор договорил → клиентский VAD отпустил → кадры
        кончились. Никакой WS-фрейм больше не придёт, поэтому закрыть фразу
        и отдать её в STT может только таймер. Вызывается из
        ``QuestNode._on_tick_timer`` рядом с ``tick_publish``.
        """
        if self._quest_wake_pub is None:
            return
        phrase = self._wake_segmenter.tick(now_monotonic)
        if phrase is not None:
            self._publish_wake_phrase(phrase)

    def reset_wake_audio(self) -> None:
        """WS-сессия оборвалась → выбросить недособранную wake-фразу.

        issue #2135: без этого половина фразы ушедшего оператора склеится с
        первыми кадрами следующей сессии и уедет в STT одним куском.
        Вызывается из ``WSSServer._unregister_session`` (disconnect,
        watchdog, GOODBYE) и при ``voice_listen_stop``.
        """
        dropped = self._wake_segmenter.reset()
        if dropped:
            self._node.get_logger().info(
                f"quest: wake audio buffer dropped ({dropped} bytes, "
                "session end / listen stop)"
            )

    def _publish_wake_phrase(self, phrase: bytes) -> None:
        """Готовая фраза → AudioData в /audio/quest_wake (+ observability)."""
        self._note_wake_audio_publish(len(phrase))
        msg = AudioData()
        msg.data = list(phrase)
        self._quest_wake_pub.publish(msg)

    def _note_wake_audio_publish(self, nbytes: int) -> None:
        """issue #1992 observability — публикация в /audio/quest_wake.

        До этой правки ``publish_quest_wake_audio`` не оставляло следа в
        логах вообще: и «клиент шлёт, мост публикует» и «клиент ничего не
        шлёт» выглядели в ``docker logs rob-box-quest`` одинаково —
        тишина по ``wake``/``voice_listen``/``VOICE_AUDIO``. Первый
        опубликованная фраза — сразу INFO (подтверждает, что мост хотя бы
        раз получил и передал payload дальше в ROS), дальше — сводка не
        чаще раза в :data:`WAKE_AUDIO_LOG_INTERVAL_S` секунд.

        issue #2135: «packets» здесь теперь = ФРАЗЫ, а не 20мс-кадры. До
        сегментатора сюда прилетало до 50 вызовов/сек (кадр = публикация) и
        троттлинг был обязателен, чтобы лог не захлебнулся; сейчас темп на
        два порядка ниже, но троттлинг оставлен — он же защищает от
        «залипшего» клиентского VAD, режущего поток по потолку буфера.
        """
        now = time.monotonic()
        self._wake_audio_publish_count += 1
        self._wake_audio_publish_bytes += nbytes
        self._wake_audio_window_count += 1
        self._wake_audio_window_bytes += nbytes

        if self._wake_audio_last_log_ts is None:
            self._wake_audio_last_log_ts = now
            self._wake_audio_window_count = 0
            self._wake_audio_window_bytes = 0
            self._node.get_logger().info(
                f"quest: wake audio first packet published to "
                f"/audio/quest_wake ({nbytes} bytes)"
            )
            return

        elapsed = now - self._wake_audio_last_log_ts
        if elapsed >= WAKE_AUDIO_LOG_INTERVAL_S:
            self._node.get_logger().info(
                "quest: wake audio publish summary: "
                f"{self._wake_audio_window_count} packets / "
                f"{self._wake_audio_window_bytes} bytes in {elapsed:.1f}s "
                f"(total {self._wake_audio_publish_count} packets)"
            )
            self._wake_audio_last_log_ts = now
            self._wake_audio_window_count = 0
            self._wake_audio_window_bytes = 0

    def set_wake_stream_state(self, active: bool) -> None:
        """JSON_CMD {cmd: voice_listen_start/stop} (ADR-0071 step 5а).

        Обновляет серверный флаг wake-канала и публикует latched-событие
        /avatar/wake_stream{state:active|paused} для наблюдателей
        (дашборд, e2e-тесты). Идемпотентно.
        """
        prev = getattr(self, "_wake_active", False)
        if prev == active:
            return
        self._wake_active = active
        if not active:
            # issue #2135: тумблер выключен — недособранная фраза больше
            # никому не адресована, иначе она склеится со следующим start.
            self.reset_wake_audio()
        if self._wake_stream_pub is not None:
            msg = String()
            msg.data = json.dumps(
                {
                    "state": "active" if active else "paused",
                    "ts_ms": int(time.time() * 1000),
                }
            )
            self._wake_stream_pub.publish(msg)
        self._node.get_logger().info(
            f"quest: wake stream {'active' if active else 'paused'}"
        )

    def _publish_voice_phrase(self, phrase: bytes) -> None:
        """Готовая фраза из :class:`PhraseSegmenter` → один AudioData в STT."""
        if self._stt_in_pub is None:
            return
        msg = AudioData()
        msg.data = list(phrase)
        self._stt_in_pub.publish(msg)

    def tick_voice_audio(self, now_monotonic: float) -> None:
        """Таймерный тик для PTT robot_voice (issue #2199, см. wake-аналог).

        Закрывает фразу по паузе в потоке кадров: оператор замолчал, пока
        грип ещё зажат — кадры перестали приходить, ``add_frame`` больше
        не вызывается. Вызывается из ``_on_tick_timer`` рядом с
        ``tick_wake_audio``.
        """
        if self._voice_mode != "robot_voice":
            return
        phrase = self._voice_segmenter.tick(now_monotonic)
        if phrase is not None:
            self._publish_voice_phrase(phrase)

    def reset_voice_audio(self) -> None:
        """Разрыв PTT-сессии (грип отпущен по watchdog) → выбросить
        недособранную фразу, чтобы она не ушла в STT недоговоренной."""
        self._voice_segmenter.reset()

    def publish_voice_stop(self) -> None:
        """PTT stop: STOP в /voice/sound/stop → sound_node закрывает стрим."""
        if self._sound_stop_pub is None:
            return
        self._sound_stop_pub.publish(_stop_msg())

    def publish_voice_robot_start(self) -> None:
        """PTT start (робот-голос): barge-in + перейти в режим буферизации."""
        self._voice_mode = "robot_voice"
        self._voice_segmenter.reset()
        self.publish_voice_barge_in()

    def publish_voice_robot_stop(self) -> None:
        """PTT stop (робот-голос): допихнуть последнюю фразу и выйти в radio."""
        if self._voice_mode != "robot_voice":
            return
        self._voice_mode = "radio"
        # На закрытии грипа оператор мог не дотянуть паузу (gap_timeout_s).
        # Принудительно финишируем буфер без min_phrase-проверки: если он
        # пуст — сегментатор вернёт None и ничего не уйдёт.
        phrase = self._voice_segmenter.force_close()
        if phrase is not None:
            self._publish_voice_phrase(phrase)

    def set_voice_mode(self, mode: str) -> None:
        """voice_mode cmd → запрос супервизору сменить режим голоса.

        Wire-режим (meta-quest-api.md §5) маппится в ``voice_input_mode``
        (ADR-0027 §3.4) и публикуется в /avatar/set_voice_mode. Собственно
        применяет параметр супервизор (ADR-0028 S5) — quest-сервер только
        ретранслирует запрос и НЕ трогает dialog_node напрямую.
        """
        if self._set_voice_mode_pub is None:
            return
        param_mode = WIRE_TO_VOICE_INPUT_MODE.get(mode)
        if param_mode is None:
            self._node.get_logger().warning(f"quest: unknown voice_mode {mode!r}")
            return
        self._set_voice_mode_pub.publish(_string_msg(param_mode))

    # ── Шаг 4б (issue #1989, t_80e7aa1e): конфиг пайплайна грипа ───────
    # ADR-0087 (2026-09-09, вариант (a)): AV-28 §P7 set_voice_preset/
    # set_voice_language (легаси style-путь на ноде v1) удалены —
    # ws_server больше не вызывает эти методы Bridge, публикация была
    # мёртвой (супервизор перестал подписываться на эти топики в том же
    # PR). voice_pipeline — единственный оставшийся канал стиля/языка,
    # меняет _pipeline_* на супервизоре (грип-трансформация,
    # см. supervisor_node.py:2634).
    #
    # ws_server уже провалидировал whitelist preset/language, поэтому
    # здесь — только JSON-сериализация под supervisor. Никакого
    # переименования/нормализации: supervisor ждёт строки из
    # GRIP_OFF_PRESETS = {"", "none", "off"} и из VOICE_LANGUAGES
    # 1:1, и тест test_publish_voice_pipeline_style_off_payload это
    # прибивает как регрессию.
    def publish_voice_pipeline(
        self, llm_enabled: bool, preset: str, language: str
    ) -> None:
        """Шаг 4б: конфиг пайплайна грипа → /avatar/voice_pipeline."""
        if self._voice_pipeline_pub is None:
            self._node.get_logger().warning(
                "quest: publish_voice_pipeline called but publisher not initialized"
            )
            return
        payload = json.dumps(
            {
                "llm_enabled": bool(llm_enabled),
                "preset": str(preset),
                "language": str(language),
            },
            ensure_ascii=False,
        )
        self._voice_pipeline_pub.publish(_string_msg(payload))

    # ── AV-27 TTS picker (issue #1919) ────────────────────────────────────

    def list_voices_snapshot(self) -> dict[str, Any]:
        """Sync-снимок voices-кэша + активный провайдер/голос.

        Возвращаемый словарь — это ровно та полезная нагрузка, которую ws_server
        форвардит клиенту в ``JSON_EVENT{type:"voice_list"}`` + добавляет ts_ms.
        Никаких хардкод-fallback'ов (см. design t_5b9d5d0c §52-87).

        Список в силе, пока у темы ``/voice/tts/voices`` виден издатель; издатель пропал — ещё
        ``voices_cache_ttl_sec`` (0 — без срока). Списка нет (tts_node ни разу его не прислал, провайдер только
        что сменился, издатель пропал давно) — ``voices=[]`` и ``error="tts_unreachable"``: клиент напишет
        «робот не прислал список голосов», а не «провайдер не отдаёт» (issue #5831). Пустой список от самого
        провайдера — ``voices=[]`` без ``error``.
        """
        with self._voices_cache_lock:
            cache = list(self._voices_cache)
            cache_ts = self._voices_cache_ts
        verdict = voices_cache_verdict(
            received_at=cache_ts,
            source_seen_at=self._voices_source_seen_ts,
            source_alive=probe_source_alive(self._voices_source_alive),
            now=time.monotonic(),
            ttl_s=self._voices_cache_ttl_sec,
        )
        self._voices_source_seen_ts = verdict.source_seen_at
        return voices_snapshot(cache, verdict, self._active_provider, self._active_voice, self._operator_voice)

    def set_voice(
        self, voice_id: str, preset: str | None, agent: str | None = None
    ) -> tuple[bool, str | None, str | None, list[str] | None]:
        """Sync-валидация + публикация запроса на /avatar/set_voice.

        ``agent`` (#5827, ядро 0.7.84): ``"operator"`` — голос ТАРС, ``"personality"`` или ``None`` — голос личности;
        уходит в запрос как есть (``None`` — без поля, как раньше). Список голосов у агентов общий — провайдер один.

        Валидация делается ЗДЕСЬ (а не откладывается на supervisor) чтобы
        ws_server мог сразу вернуть voice_set_nack с осмысленным reason
        (voice_unavailable / tts_unreachable / unknown_voice_id) — пользователь
        в UI Quest увидит ошибку мгновенно, а не через 1.5 с после таймаута.

        Returns:
            (ok, applied_voice_id, reason, available)
            * ok=True, applied_voice_id=voice_id (мы подтверждаем голос, зная
              что он есть у активного провайдера), reason=None, available=None —
              нормальный ack; фактическое применение подтвердится через
              /voice/tts/provider_state (republish tts_node на смену параметра).
            * ok=False, reason="tts_unreachable"|"voice_unavailable"|"missing_publisher"
              — nack; available заполняется списком id голосов активного
              провайдера когда reason="voice_unavailable" (UI-подсказка).

        Источник истины для валидации (issue #2138, fix #2138.A) — кэш
        latched-топика ``/voice/tts/voices`` (см. ``on_voices_message``), а
        не компайл-тайм реестр ``tts_voice_registry``: в образе
        ``rob-box-quest`` пакета ``rob_box_voice`` нет (конвенция «пакет
        должен оставаться импортируемым без rob_box_voice»), и старый
        код через ``_voices_for(provider)`` всегда возвращал ``[]`` →
        ``tts_unreachable`` для ЛЮБОГО голоса при живом TTS. Чистая
        логика валидации вынесена в ``streams.voice_picker.pick_voice``
        и покрыта ``test_voice_picker.py`` без rclpy/audio_common_msgs.
        """
        if self._set_voice_pub is None:
            return False, None, "missing_publisher", None
        provider = self._active_provider
        if not provider:
            return False, None, "tts_unreachable", None
        # ``list_voices_snapshot`` возвращает актуальный (с учётом TTL) кэш
        # ``/voice/tts/voices`` — это и есть реальный ответ провайдера о
        # доступных голосах. Если кэш пуст/протух — capability-honest
        # ``tts_unreachable``, не молчаливый «ОК».
        snapshot = self.list_voices_snapshot()
        choice = pick_voice(snapshot["voices"], voice_id=voice_id)
        if not choice.ok:
            return False, None, choice.reason, choice.available
        # Валидно → публикуем запрос супервизору. Формат: JSON-строка в
        # std_msgs/String (как /avatar/set_voice_mode и /avatar/set_voice).
        payload = set_voice_request(voice_id, preset, provider, int(time.time() * 1000), agent)
        # ADR-0073 / issue #2138.C: observability. Без этого лога невозможно
        # отличить «pub/sub не доезжает до supervisor» (H2/H3 в ADR §3.3) от
        # «picker ничего не прислал» (H5) — без raw-вывода в grep ничего не
        # понять. Делаем ДВА лога: «publishing...» ДО publish, «published...»
        # ПОСЛЕ успешного return из publisher.publish(). Если между ними
        # видна только первая строка — publish завис/упал.
        self._node.get_logger().info(
            f"set_voice: publishing voice_id={voice_id} provider={provider} "
            f"preset={preset} agent={agent} → /avatar/set_voice"
        )
        try:
            self._set_voice_pub.publish(
                _string_msg(json.dumps(payload, ensure_ascii=False))
            )
        except Exception as exc:  # noqa: BLE001
            self._node.get_logger().warning(
                f"set_voice: publish failed voice_id={voice_id} exc={exc}"
            )
            return False, None, "publish_failed", None
        self._node.get_logger().info(
            f"set_voice: published voice_id={voice_id} to /avatar/set_voice"
        )
        return True, voice_id, None, None

    def publish_preview_voice(self, request_id: str, voice_id: str, text: str) -> None:
        """Опубликовать запрос на preview-синтез.

        Ответ придёт асинхронно через /avatar/preview_voice/{audio,result,error}.
        ws_server держит маппинг request_id → ws и форвардит preview_voice_audio
        (BINARY_FRAME + JSON_EVENT{type:"preview_voice_audio", ...}) + итоговые
        done/error. Это разделение делает мост «publish-only»: топик односторонний,
        supervisor пишет ответ в СВОЙ топик, ws_server слушает его и шлёт клиенту.
        """
        if self._preview_voice_pub is None:
            return
        provider = self._active_provider or ""
        payload = {
            "request_id": request_id,
            "voice_id": voice_id,
            "text": text,
            "provider": provider,
            "ts_ms": int(time.time() * 1000),
        }
        try:
            self._preview_voice_pub.publish(
                _string_msg(json.dumps(payload, ensure_ascii=False))
            )
        except Exception as exc:  # noqa: BLE001
            self._node.get_logger().warning(
                f"quest: preview_voice publish failed: {exc}"
            )

    # ── AV-27 ROS hooks (tts_node → quest_node) ──────────────────────────

    def on_voices_message(self, msg: String) -> None:
        """Подписка на /voice/tts/voices (TRANSIENT_LOCAL, depth=1).

        Полученный JSON парсим и заменяем кэш. TTL — монотонный clock; устаревший
        кэш (если tts_node пропал) отдаётся как [] через list_voices_snapshot.
        """
        try:
            data = json.loads(msg.data) if msg.data else None
        except (TypeError, ValueError):
            return
        if not isinstance(data, dict):
            return
        voices_raw = data.get("voices")
        if not isinstance(voices_raw, list):
            return
        # Приводим к dict-структуре. tts_node публикует список dict'ов с
        # полями voice_id, display_name, language, gender, presets, provider;
        # голоса «без метаданных» (fallback в registry) уже включают все
        # обязательные поля — см. tts_voice_registry.voice_info_for.
        normalized: list[dict[str, Any]] = []
        for entry in voices_raw:
            if isinstance(entry, dict) and "voice_id" in entry:
                normalized.append(entry)
        with self._voices_cache_lock:
            self._voices_cache = normalized
            self._voices_cache_ts = time.monotonic()
        # active_provider/active_voice могут прилететь и в /voice/tts/voices
        # payload — обновляем по согласованию (provider_state — основной
        # источник, этот — fallback).
        provider = data.get("provider")
        voice = robot_voice_of(data)
        if isinstance(provider, str) and provider:
            self._active_provider = provider
        if isinstance(voice, str) and voice:
            self._active_voice = voice
        # Голос ТАРС (#5827): защёлкнутая тема держит его и после перезапуска консоли; нет ключа — прежнее знание.
        self._operator_voice = operator_voice_kept(data, self._operator_voice)

    def on_provider_state_message(self, msg: String) -> None:
        """Подписка на /voice/tts/provider_state (volatile, depth=10).

        Это SoT для ``active_provider``/``active_voice`` на стороне Quest.
        Полезно при холодном старте quest_node (latched /voice/tts/voices
        уже пришёл, но провайдер мог переключиться с тех пор). Также
        триггерит invalidation voices-кэша если провайдер изменился — UI
        увидит новые голоса немедленно (см. design §128-150 invalidation).
        """
        try:
            data = json.loads(msg.data) if msg.data else None
        except (TypeError, ValueError):
            return
        if not isinstance(data, dict):
            return
        provider = data.get("provider")
        voice = robot_voice_of(data)
        if isinstance(provider, str) and provider and provider != self._active_provider:
            self._active_provider = provider
            # Смена провайдера → invalidate локальный TTL, чтобы следующий
            # list_voices заставил нас либо использовать свежий latched-publish
            # от tts_node (он уже прилетит сразу за provider_state), либо
            # честно показать [] пока не получим.
            with self._voices_cache_lock:
                self._voices_cache_ts = 0.0
        if isinstance(voice, str) and voice:
            self._active_voice = voice
        self._operator_voice = operator_voice_of(data)

    def on_camera_frame(self, frame: CameraFrame) -> None:
        """Hook из CameraProvider.capture-loop (capture-thread)."""
        # device_id → ui_name reverse-lookup.
        ui_name = self._camera_id_to_ui.get(frame.device_id)
        if ui_name is None:
            return
        self.publish_frame(ui_name, frame.data)

    def on_lidar_scan(self, msg: LaserScan) -> None:
        """Hook из ROS subscription /scan → encode → broadcast (битый скан пропускается, см. ``LidarScanRelay``)."""
        self._lidar_relay.on_scan(msg)

    def on_map(self, msg, pose: Optional[tuple[float, float, float]]) -> None:
        """Hook из ROS subscription /rtabmap/map → map_2d (0x1103).

        Кодирование решётки в PNG стоит несколько миллисекунд на 958×744,
        а rtabmap перепубликует карту чаще, чем она реально меняется,
        поэтому дросселируем: не чаще одного PNG в MAP_PNG_MIN_PERIOD_S.
        Между полными кадрами позу везёт publish_map_pose.
        """
        now = time.monotonic()
        if now - self._map_png_encoded_ts < MAP_PNG_MIN_PERIOD_S:
            return
        info = msg.info
        try:
            png = grid_to_png(msg.data, info.width, info.height)
        except Exception as e:  # noqa: BLE001
            # Нет cv2/numpy или битая решётка — карта просто не появится,
            # ронять ноду из-за декорации пола нельзя.
            logging.getLogger(__name__).warning("map_2d: grid encode failed: %s", e)
            return
        self._map_png_encoded_ts = now
        self._map_png = png
        self._map_info = (
            float(info.resolution),
            int(info.width),
            int(info.height),
            float(info.origin.position.x),
            float(info.origin.position.y),
        )
        self._publish_map(png=png, pose=pose)

    def publish_map_pose(self, pose: Optional[tuple[float, float, float]]) -> None:
        """Лёгкий map_2d-кадр: та же карта, новая поза робота.

        Раз в MAP_PNG_RESEND_PERIOD_S подмешивает в кадр закодированный
        ранее PNG. Без этого оператор, надевший очки между двумя
        обновлениями rtabmap, стоял бы на пустом полу: BINARY_FRAME —
        не latched-топик, историю новому подписчику никто не отдаёт.
        """
        if self._map_info is None or pose is None:
            return
        now = time.monotonic()
        resend = (
            self._map_png is not None
            and now - self._map_png_sent_ts >= MAP_PNG_RESEND_PERIOD_S
        )
        self._publish_map(png=self._map_png if resend else None, pose=pose)

    def _publish_map(
        self,
        *,
        png: Optional[bytes],
        pose: Optional[tuple[float, float, float]],
    ) -> None:
        assert self._map_info is not None
        resolution, width, height, origin_x, origin_y = self._map_info
        rx, ry, ryaw = pose if pose is not None else (None, None, None)
        if png is not None:
            self._map_png_sent_ts = time.monotonic()
        payload = encode_map_2d(
            resolution=resolution,
            width=width,
            height=height,
            origin_x=origin_x,
            origin_y=origin_y,
            robot_x=rx,
            robot_y=ry,
            robot_yaw=ryaw,
            ts_ms=int(time.time() * 1000),
            png=png,
        )
        self.publish_frame("map_2d", payload)

    # --- Captain Bridge волна 2 (issue #3151): Nav2 ------------------------

    def attach_nav2(self, nav2: Optional[Nav2GoalBridge]) -> None:
        """Подключить мост к Nav2 (создаётся в QuestNode после ws_server)."""
        self._nav2 = nav2
        self.goals.nav2 = nav2

    def nav_goal(self, client_id: str, req: NavGoalRequest) -> Optional[str]:
        """Bridge.nav_goal: emergency lock → nack; иначе цель в Nav2 (правила — drive_goals.py)."""
        return self.goals.nav_goal(client_id, req)

    def nav_cancel(self, client_id: str) -> bool:
        """Bridge.nav_cancel: ``False`` — активной цели не было."""
        return self.goals.nav_cancel(client_id)

    def nav2_check_timeout(self) -> None:
        """Тик таймера хоста (#3151): оборвать зависшую цель или стыковку (#6302), если их сервер молчит."""
        self.goals.check_timeout()

    def on_nav_path(self, msg) -> None:
        """ROS /plan (nav_msgs/Path) → nav_path (0x1104), ≤ 2 Гц, ≤ 200 точек.

        Путь не в ``map`` не шлём вовсе: клиент кладёт точки по позе робота
        в ``map`` — чужой кадр нарисовался бы уверенно и неправильно.
        """
        frame, points = path_msg_points(msg)
        if frame.lstrip("/") != NAV_PATH_FRAME:
            if not self._nav_path_frame_warned:
                self._nav_path_frame_warned = True
                self._node.get_logger().warning(
                    f"nav_path: /plan в кадре {frame!r}, ожидался "
                    f"{NAV_PATH_FRAME!r} — кадры пути не отправляются"
                )
            return
        if not self._nav_path_throttle.admit(time.monotonic()):
            return
        self.publish_frame(
            "nav_path",
            encode_nav_path(
                frame=NAV_PATH_FRAME,
                points=decimate_path(points),
                ts_ms=int(time.time() * 1000),
            ),
        )

    def publish_nav_path_clear(self) -> None:
        """Пустой nav_path — цель завершилась, линию на полу гасим."""
        self._nav_path_throttle.admit(time.monotonic(), force=True)
        self.publish_frame(
            "nav_path",
            encode_nav_path(frame=NAV_PATH_FRAME, points=[], ts_ms=int(time.time() * 1000)),
        )

    # --- Periodic helpers (вызываются из QuestNode loop) -----------------

    def tick_publish(self, now_monotonic: float) -> None:
        """Периодическая публикация последнего Twist (30 Гц).

        Пока команда оператора свежа (dead-man 0,5 с) — повторяем её. Команды кончились — ``STOP_TAIL_S`` секунд
        нулей, чтобы робот встал сразу, а не по сроку контроллера, и дальше тишина: вход ``quest`` в ``twist_mux``
        гаснет, управление возвращается Nav2 и остальным источникам ниже приоритетом.

        До этой правки нули шли на каждом тике, пока открыт хоть один сеанс консоли: вход ``quest`` (приоритет 90)
        не гас, и сеанс без руля — открытая вкладка — глушил навигацию. Блокировать источники ниже, пока оператор
        держит руль, — дело замка ``/teleop_lock`` арбитра (ADR-0081) и нулевых twist самого клиента во взводе.
        """
        twist = self._teleop.tick_with_stop_tail(now_monotonic)
        if twist is None:
            return
        msg = Twist()
        msg.linear.x = float(twist.linear_x)
        msg.angular.z = float(twist.angular_z)
        self._pub_quest.publish(msg)

    def current_mode(self, now_monotonic: float) -> str:
        """Режим для robot_status HUD: emergency > teleop_active > idle.

        ``TeleopController.tick`` — чистое чтение (не публикует), поэтому
        его можно спросить «есть ли свежая команда» из status-таймера.
        """
        if self._teleop.is_emergency:
            return "emergency"
        if self._ws_server.get_active_sessions() == 0:
            return "idle"
        return (
            "teleop_active" if self._teleop.tick(now_monotonic) is not None else "idle"
        )

    def last_cmd_twist(self) -> tuple[float, float]:
        """Последний non-zero (linear.x, angular.z) от teleop для ROBOT_STUCK.

        Если клиент DISARMED / emergency / ничего не прислал — (0, 0).
        caller'ы (QuestNode._on_alert_timer) сравнивают с ``stuck_cmd_eps``
        и поднимают ROBOT_STUCK только при наличии значимой команды.
        """
        if self._teleop.is_emergency:
            return 0.0, 0.0
        twist = self._teleop.last_twist
        return float(twist.linear_x), float(twist.angular_z)

    def watchdog_check(self, now_monotonic: float) -> bool:
        """True если watchdog trip → safe stop нужен."""
        return self._watchdog.tripped(now_monotonic)

    def watchdog_consume_trip(self, now_monotonic: float) -> bool:
        """Edge-triggered watchdog для timer 10 Гц — True только ОДИН раз
        на trip (не спамит emergency при каждом тике)."""
        return self._watchdog.consume_trip(now_monotonic)

    def reset(self) -> None:
        """Подтверждение снятия стопа или вход без ручной блокировки. Обнуляем ход и сторож."""
        self._teleop.reset()
        self._watchdog.reset()
        self._emergency_published = False

    # --- AV-19 (ADR-0028 §4.4 S10) ---------------------------------------

    def relay_teleop_heartbeat(self, client_id: str, ts_ms: int, seq: int) -> None:
        """Опубликовать TeleopHeartbeat в ``/teleop_heartbeat`` от ``client_id``.

        Контракт (ADR-0028 §4.4 S10, issue #2189):
        - topic: ``/teleop_heartbeat``, тип — IDL
          ``rob_box_supervisor_msgs/msg/TeleopHeartbeat`` с полями
          ``client_id`` (string), ``ts_ms`` (uint64), ``seq`` (uint32).
        - Источник живости — клиент (ADR-0028 §4.4 «Не слать heartbeat на
          автомате»): мы только релеим, никогда не генерируем сами.
        - ts_ms — клиентское локальное время, seq — монотонная
          последовательность из TeleopFSM (используется для
          дедупликации на стороне супервизора и метрик).
        - ``self._heartbeat_pub`` может быть ``None`` в юнит-тестах —
          это сознательно, чтобы ws_server тестировался без rclpy.

        IDL-типизация обязательна: до #2189 pub публиковал
        ``std_msgs/String`` (JSON-payload), а супервизор-арбитр был
        подписан на ``TeleopHeartbeat`` — в ROS2 разные типы не
        соединяются, поэтому LockManager.heartbeat ни разу не вызывался,
        и dead-man 500 мс (ADR-0028 §4.4 S10) был нерабочим.
        """
        if self._heartbeat_pub is None:
            return
        # ``_heartbeat_pub`` создаётся в QuestNode.__init__ через
        # lazy-import IDL (см. _try_import_heartbeat_msg_type). Если pub
        # не создан (IDL-пакет не собран / тест без rclpy) — выходим
        # тихо, relay не критичен (ADR-0028 §4.5 monitor-safe).
        try:
            from rob_box_supervisor_msgs.msg import TeleopHeartbeat  # noqa: PLC0415

            msg = TeleopHeartbeat()
            msg.client_id = client_id
            msg.ts_ms = int(ts_ms)
            msg.seq = int(seq)
            self._heartbeat_pub.publish(msg)
        except Exception as exc:  # noqa: BLE001 — relay не должен ронять ноду
            self._node.get_logger().warning(
                f"quest: relay_teleop_heartbeat failed: {exc}"
            )

    def on_floor_lost(self, client_id: str) -> None:
        """Fail-safe при потере teleop_floor (ADR-0028 §4.4).

        Немедленно публикуем ``Twist(0,0)`` в ``cmd_vel_quest``,
        чтобы робот не продолжал ехать по инерции последнего фрейма.
        ``TeleopController.emergency_stop()`` здесь НЕ зовём — это
        другая семантика (полный lock + WS close); мы лишь
        «отрубаем подачу движения» и сбрасываем внутренний twist в
        ноль, чтобы tick() начал возвращать None.
        """
        self._teleop.emergency_stop()  # consume/tick → None до reset()
        self._publish_zero()
        # Логируем на уровне warning — это важный safety-event, Шифу
        # потом смотрит эти логи при разборе инцидентов «робот ехал
        # когда не должен был».
        self._node.get_logger().warning(
            f"🛑 FLOOR LOST for client_id={client_id} — publishing zero Twist (AV-19 fail-safe)"
        )

    # --- internal --------------------------------------------------------

    def _publish_zero(self) -> None:
        """Один Twist(0,0) в cmd_vel_quest — разовый стоп: аварийный, при потере руля, на команду под блокировкой.

        Только пока есть активный сеанс: без клиента в cmd_vel_quest не пишется ничего. Таймер тика этот метод
        больше не зовёт (#5634): ноль на каждом тике держал вход quest в twist_mux живым и глушил Nav2 всё время,
        пока открыт сеанс. Хвост нулей после команд оператора — в tick_publish.
        """
        if self._ws_server.get_active_sessions() == 0:
            return
        msg = Twist()
        # zero linear/angular — twist_mux timeout'нет и emergency_stop (255)
        # остаётся приоритетом; cmd_vel_quest публикует нули.
        self._pub_quest.publish(msg)

    # --- AV-16/#1987: avatar_arbiter API (bridge реализация) -----------

    def supervisor_acquire_floor(self, client_id: str, floor: str) -> dict:
        """Sync-обёртка: ``execute(KIND_ACQUIRE_FLOOR)`` → ``/supervisor/execute``.

        Phase 2 (issue #2002): вместо прямого вызова
        ``/avatar_arbiter/acquire_floor`` (Trigger) клиент идёт через
        ``/supervisor/execute`` (ExecuteCommand), supervisor.execute()
        проксирует в arbiter (ADR-0051 §2.2). Если execute-клиент
        недоступен (dev-env без IDL, или supervisor не задеплоен) →
        возвращаем ``applied=False/reason=service_unavailable``.

        Контракт см. ws_server.Bridge.supervisor_acquire_floor (Protocol).
        Вызов ждёт ответ супервизора (``_run_supervisor_execute``), поэтому
        сервер WebSocket зовёт его из рабочего потока, а не из своего цикла.

        Арбитраж floor вынесен из супервизора в отдельную ноду
        ``avatar_arbiter`` (ADR-0051 §2.2, issue #1987). arbiter
        принимает ``client_id``/``floor`` через Command-fields (Phase 2),
        а не через Trigger ``request.data`` JSON (Phase 1). Если ROS-клиент
        недоступен (dev-env без rclpy, или арбитр ещё не задеплоен) →
        возвращаем ``applied=False/reason=service_unavailable``.
        """
        if self._srv_execute is None:
            return self._supervisor_unavailable("acquire_floor")
        return self._run_supervisor_execute(
            "acquire_floor",
            kind=_KIND_ACQUIRE_FLOOR,
            client_id=client_id,
            floor=floor,
        )

    def supervisor_release_floor(self, client_id: str, floor: str) -> dict:
        if self._srv_execute is None:
            return self._supervisor_unavailable("release_floor")
        return self._run_supervisor_execute(
            "release_floor",
            kind=_KIND_RELEASE_FLOOR,
            client_id=client_id,
            floor=floor,
        )

    def supervisor_set_mode(self, client_id: str, mode: str) -> dict:
        """``SET_MODE`` (0x30) → ``execute(KIND_SET_AVATAR_MODE)``.

        Phase 2 (issue #2002): клиент шлёт ExecuteCommand с
        ``Command(avatar_event=mode)`` на /supervisor/execute.
        Supervisor проксирует в avatar_arbiter.SetAvatarMode.

        Целевой режим уходит на провод КАК ЕСТЬ. Маппинг «режим → FSM-
        событие» живёт только в арбитре
        (``arbiter_node.MODE_TRANSITIONS``, AV-12): одно событие значит
        разные переходы из разных режимов, поэтому клиентская копия
        таблицы обязана разъехаться. Здесь она и была неверной —
        ``mixed`` жёстко маппился в ``quest_acquire_floor_teleop_only``,
        что верно только из ``telegram_active``, а неизвестный режим по
        умолчанию превращался в ``force_off``, то есть опечатка выключала
        аватар.
        """
        if self._srv_execute is None:
            return self._supervisor_unavailable("set_avatar_mode")
        return self._run_supervisor_execute(
            "set_avatar_mode",
            kind=_KIND_SET_AVATAR_MODE,
            client_id=client_id,
            avatar_event=mode,
        )

    @staticmethod
    def _supervisor_unavailable(name: str) -> dict:
        # «applied=False» + reason — клиент получит MODE_CONFLICT/FLOOR_HELD,
        # что совпадает с поведением supervisor в monitor-режиме. Если бы
        # возвращали INTERNAL, дев-сессии и монитор-развёртывания не смогли бы
        # тестировать WS-контракт без полного supervisor'а.
        return {
            "applied": False,
            "granted": False,
            "reason": f"supervisor_service_unavailable:{name}",
        }

    def _run_supervisor_execute(
        self,
        service_name: str,
        *,
        kind: int,
        client_id: Optional[str] = None,
        floor: Optional[str] = None,
        avatar_event: Optional[str] = None,
    ) -> dict:
        """Собрать ``ExecuteCommand.Request`` и дождаться ответа ``/supervisor/execute``.

        Ожидание и разбор ответа — ``supervisor_call.call_supervisor``; там же описано, почему прежний вызов
        не получал ответа никогда (#5594). Метод блокирует вызвавший поток до ответа или срока, поэтому сервер
        WebSocket зовёт его из рабочего потока (``ws_server._call_bridge``).
        """
        request_obj = self._srv_execute.srv_type.Request()
        command_obj = request_obj.command  # nested Command.msg
        command_obj.kind = kind
        if client_id is not None:
            command_obj.client_id = client_id
        if floor is not None:
            command_obj.floor = floor
        if avatar_event is not None:
            command_obj.avatar_event = avatar_event
        return call_supervisor(
            self._srv_execute,
            request_obj,
            service_name,
            warn=self._node.get_logger().warning,
        )

    def supervisor_state(self) -> Optional[bytes]:
        """Текущий ``/avatar/state`` снапшот (msgpack bytes) или None."""
        with self._avatar_state_lock:
            return self._avatar_state_cache

    def on_supervisor_state(self, cb) -> None:
        # Реализация по контракту: callback подписки на изменения /avatar/state.
        # В QuestNode уже есть ``self._on_avatar_state_msg`` (ниже), который
        # обновляет cache И дёргает внешний cb, зарегистрированный через
        # ``on_supervisor_state``. Сейчас WSSServer нами не пользуется через
        # этот hook (вместо него делает broadcast через ``broadcast_state_update``
        # из QuestNode ROS-callback-а), но сигнатура нужна для Protocol.
        # Здесь — простая внутренняя защёлка: тесты могут её переопределить.
        self._external_state_cb = cb

    # --- /avatar/state ROS subscription callback ---------------------------

    def on_avatar_state(self, msg) -> None:
        """ROS subscription /avatar/state (transient_local, depth 1).

        Payload — ``std_msgs/String``: ``b64:`` + base64 от msgpack-кадра
        (см. arbiter_node._publish_avatar_state; арбитраж floor вынесен из
        supervisor_node, issue #1987). Строку читает **только** кодек
        ``rob_box_supervisor.core.state`` (AV-14, #5559): сам узел байты из
        строки не достаёт. Кадр сохраняем в cache и пушим в WS через ws_server.

        issue #2190 (voice-vr 05): дополнительно обновляем
        ``AvatarStateFloorCache`` через
        :py:meth:`rob_box_quest.core.floor.AvatarStateFloorCache.update` —
        это даёт нам diff (``FloorViewUpdate``), на основании которого
        QuestBridge может отослать ``JSON_EVENT{floor_lost}`` бывшему
        держателю (avatar_supervisor перехватил или освободил floor).
        Сам update и notify делаются в aiohttp-loop через
        ``_dispatch_state_update``.
        """
        # None — другая версия схемы, старый издатель, мусор или в окружении нет кодека;
        # о каждом случае есть строка в журнале (avatar_state_codec).
        accepted = self._avatar_state_intake.accept(getattr(msg, "data", None))
        if accepted is None:
            return
        raw_bytes, decoded_state = accepted

        with self._avatar_state_lock:
            self._avatar_state_cache = raw_bytes

        # Парсим teleop_floor в AvatarFloorSnapshot и обновляем FloorCache.
        # Возвращает diff (FloorViewUpdate) — по нему решим, кому слать
        # JSON_EVENT{floor_lost} (issue #2190). Парсинг и обновление идём
        # в aiohttp-loop (там же broadcast_state_update), чтобы не было
        # гонок на FloorCache (он рассчитан на single-thread).
        snapshot = self._avatar_state_to_snapshot(decoded_state)
        if self._aio_send_loop is None:
            return
        loop = self._aio_send_loop
        try:
            asyncio.run_coroutine_threadsafe(
                self._dispatch_state_update(raw_bytes, snapshot), loop
            )
        except RuntimeError:
            pass  # loop уже закрыт

    @staticmethod
    def _avatar_state_to_snapshot(state: Any) -> "AvatarFloorSnapshot":
        """AvatarState (rob_box_supervisor) → AvatarFloorSnapshot.

        Контракт: ``state.teleop_floor.client_id`` — server_client_id
        (``"quest:<uuid>"``), см. issue #2190 §«единый client_id». Если
        avatar_arbiter пишет туда session_id или любой другой формат —
        это ошибка вызывающей стороны (исправится в Phase 2).
        """
        from rob_box_quest.core.floor import AvatarFloorSnapshot

        teleop = state.teleop_floor
        voice = state.voice_floor
        return AvatarFloorSnapshot(
            teleop_holder=(teleop.client_id if teleop is not None else None),
            voice_holder=(voice.client_id if voice is not None else None),
            avatar_mode=str(state.mode) if state.mode else "off",
            schema_version=int(state.version) if state.version else None,
        )

    async def _dispatch_state_update(
        self,
        raw_bytes: bytes,
        snapshot: "AvatarFloorSnapshot",
    ) -> None:
        """Передать снимок ``/avatar/state`` серверу WebSocket (выполняется в его цикле; rclpy внутри нет).

        Что сервер делает со снимком и в каком порядке шлёт кадры — ``ws_server.apply_arbiter_state``.
        """
        try:
            apply_arbiter_state(self._ws_server, raw_bytes, snapshot)
        except Exception as exc:  # noqa: BLE001 — состояние придёт следующим тиком арбитра
            self._node.get_logger().warning(f"/avatar/state не разослан клиентам: {type(exc).__name__}: {exc}")


def _trigger_response_to_dict(response: Any) -> dict:
    """std_srvs/Trigger response (success + message) → dict для ws_server.

    ``response.message`` несёт JSON с полями ``applied/granted/reason`` —
    см. arbiter_node._fill_floor_response (арбитр, #1987). Парсим без
    жёсткой зависимости от её содержимого: всё, что в response.success —
    флаг, остальное парсим.
    """
    import json as _json

    success = bool(getattr(response, "success", False))
    message_raw = getattr(response, "message", "")
    out: dict = {"success": success}
    if isinstance(message_raw, str) and message_raw:
        try:
            parsed = _json.loads(message_raw)
        except (TypeError, ValueError):
            parsed = {}
        if isinstance(parsed, dict):
            # НЕ пробрасываем False на «granted» если success=False но ключ
            # отсутствует — supervisor никогда не пишет «granted=True» если
            # сервис не сработал; фронт принимает ``applied/reason`` без
            # «granted» как «refused».
            for key, value in parsed.items():
                out[key] = value
    return out


def _on_client_silence(node: "QuestNode", now: float) -> None:
    """Клиенты консоли молчат дольше порога сторожа (ADR-0027 §3.3).

    Аварийный стоп — только если консоль роботом управляла (``client_silence.console_was_driving``, #5642). Сеанс,
    который только смотрел, робота не останавливает: иначе заминка связи у зрителя ставит автономную поездку.
    Молчащие сеансы закрываются в обоих случаях.
    """
    bridge = node.bridge
    driving = console_was_driving(
        command_age_s=bridge._teleop.command_age_s(now),
        arbiter_holder=node.ws_server._arbiter_floor.holder(),
        nav_goal_active=bridge._nav2 is not None and bridge._nav2.has_active_goal(),
        dock_active=bridge.goals.dock_active(),
    )
    if driving:
        node.get_logger().warning("🛑 Watchdog tripped — emergency stop (Quest client silent)")
        bridge.publish_emergency()
        bridge.emergency_stop()
    else:
        node.get_logger().info(
            "Quest client silent — консоль роботом не управляла (команд, руля и своей цели нет): робота не трогаю"
        )
    # Блокировку руля снимает только новый HELLO, поэтому сеанс молчащего
    # клиента закрываем тут же, не дожидаясь сторожа сеанса: тот проверяет
    # реже и короткую тишину пропускает (#5579).
    close_sessions_on_client_silence(node.ws_server)


class QuestNode(Node):
    """Главная ROS2-нода rob_box_quest.

    Параметры:
      ws_host (str, default "0.0.0.0")
      ws_port (int, default 8765) — внутри host-network,
                                    снаружи через Caddy (8443).
      pin     (str, optional) — если не задан, генерируется ACTIVE_PIN.
      log_pin (bool, default True) — логировать PIN в stdout (для docker logs).
    """

    def __init__(self) -> None:
        super().__init__("quest_node")
        self.declare_parameter("ws_host", "0.0.0.0")
        self.declare_parameter("ws_port", 8765)
        self.declare_parameter("log_pin", True)
        # Wave 3.A / R8 — live-телеметрия для HUD мостика.
        # Топик JSON-снапшота с батареей (std_msgs/String). Сегодня его никто
        # не публикует (ADR-0010 §4 — firmware сенсор-борда не готов), поэтому
        # имя вынесено в параметр: появится источник — хватит смены топика.
        self.declare_parameter("battery_json_topic", "/device/snapshot")
        # Границы пакета для перевода вольт → проценты. 0 = не переводить
        # (HUD покажет вольты). Угадывать химию/число банок нельзя.
        self.declare_parameter("battery_voltage_empty", 0.0)
        self.declare_parameter("battery_voltage_full", 0.0)
        # Wi-Fi RSSI читаем локально на Vision Pi — это тот же линк, по
        # которому идёт WSS до Quest. Пустое имя = первый интерфейс в таблице.
        self.declare_parameter("wifi_iface", "")
        # AV-19 (issue #1911, ADR-0028 §4.4): гейт teleop_floor.
        # issue #2190 (voice-vr 05): default=True — раньше был False
        # («не сломать текущий рабочий мостик»), теперь включаем по
        # умолчанию и считаем это прод-готовым поведением. Если кто-то
        # сознательно ставит False (отладка, e2e без второй сессии) —
        # WARNING на старте про «аварийный обход» (см. _require_teleop_floor
        # ниже).
        self.declare_parameter("require_teleop_floor", True)
        # issue #5788: качество JPEG кадра камеры, уменьшенного под размер экрана в шлеме
        # (SUBSCRIBE.max_width). Кадр, который уменьшать не просили, идёт как есть.
        self.declare_parameter("stream_resize_jpeg_quality", DEFAULT_RESIZE_JPEG_QUALITY)
        # AV-26 / R7: robot_alert пороги (см. streams/alerts.py). Дефолты
        # дублируют значения из webxr_client/src/scene/status_hud.ts — клиент
        # и сервер не должны разъезжаться на «свечке» (acceptance: «в PR
        # цитата обеих сторон рядом»).
        self.declare_parameter("alert_battery_low_pct", 20)
        self.declare_parameter("alert_battery_hysteresis_pct", 5)
        self.declare_parameter("alert_wifi_weak_dbm", -75)
        self.declare_parameter("alert_wifi_hysteresis_dbm", 5)
        self.declare_parameter("alert_stuck_timeout_s", 3.0)
        self.declare_parameter("alert_stuck_cmd_eps", 0.05)
        self.declare_parameter("alert_hold_ms", 10_000)

        # AV-27 / issue #1919 — срок годности локального кэша списка голосов ПОСЛЕ пропажи издателя темы
        # (issue #5831: пока издатель виден, список не стареет). По умолчанию 300 с; 0 — «никогда не
        # протухает, всегда отдавать последний latched-payload».
        self.declare_parameter("voices_cache_ttl_sec", 300)
        # Докстанция (#6302): имя станции в базе docking_server и её тип (сим Штурмана 20.12.2026 — эти же).
        self.declare_parameter("dock_id", DEFAULT_DOCK_ID)
        self.declare_parameter("dock_type", DEFAULT_DOCK_TYPE)

        log_pin = bool(self.get_parameter("log_pin").value)
        self._battery_v_empty = float(self.get_parameter("battery_voltage_empty").value)
        self._battery_v_full = float(self.get_parameter("battery_voltage_full").value)
        self._wifi_iface = str(self.get_parameter("wifi_iface").value) or None
        self._require_teleop_floor = bool(
            self.get_parameter("require_teleop_floor").value
        )
        if not self._require_teleop_floor:
            # issue #2190 (voice-vr 05): дефолт теперь True; explicit
            # False — аварийный обход гейта. Логируем на старте WARNING,
            # чтобы Шифу увидел в docker logs: «эта нода работает без
            # gate teleop_floor — кто угодно может уехать». Сам гейт
            # в ws_server тогда просто пропускает teleop_twist без
            # проверки holder-а (silent_gate в логах).
            self.get_logger().warning(
                "⚠️ require_teleop_floor=False — АВАРИЙНЫЙ ОБХОД гейта teleop_floor: "
                "любой Quest-клиент может публиковать cmd_vel_quest без floor-а. "
                "Рекомендуемый default=True (issue #2190). Проверьте launch-файл."
            )
        self._arbiter_state_max_age_s = _declare_arbiter_state_max_age_s(self)
        self._alert_thresholds = _read_alert_thresholds(self)

        # Publishers (docker/main/config/twist_mux/twist_mux.yaml: quest — приоритет 90, срок 0,5 с; emergency — 255).
        # Пока в cmd_vel_quest идут сообщения, twist_mux не слышит Nav2: узел пишет туда только команды оператора
        # и короткий хвост нулей после них (tick_publish, #5634).
        _RE = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self._pub_quest = self.create_publisher(Twist, "cmd_vel_quest", _RE)
        self._pub_emergency = self.create_publisher(Twist, "cmd_vel_emergency", _RE)
        # Рация (voice passthrough): голос оператора → /avatar/voice_in (best-effort)
        # + STOP-каналы для barge-in (TTS) и закрытия стрима (sound).
        _VOICE_QOS = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        # Камера: подписываемся на JPEG-compressed image_transport-топик
        # (лёгкий поток ~300 KB/s вместо raw ~13.5 MB/s). OAK-D публикует его
        # RELIABLE KEEP_LAST(10) — RELIABLE-подписка обязательна (проверено
        # `ros2 topic info -v` на Vision Pi 27.08.2026).
        _CAMERA_QOS = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._voice_in_pub = self.create_publisher(
            AudioData, "/avatar/voice_in", _VOICE_QOS
        )
        self._sound_stop_pub = self.create_publisher(String, "/voice/sound/stop", _RE)
        speech_client.prepare(self, "cancel")  # ADR-0150 PR-3: PTT -> SpeechCancel
        # Робот-голос (P7): буфер операторского PCM → STT через /audio/quest_in.
        self._stt_in_pub = self.create_publisher(
            AudioData, "/audio/quest_in", _VOICE_QOS
        )
        # issue #1992: wake-канал (stream_id=2, always-on, VAD-гейт на
        # клиенте) → /audio/quest_wake. QoS обязан совпадать с подпиской
        # stt_node (rob_box_voice/stt_node.py: audio_qos = BEST_EFFORT,
        # VOLATILE, depth=10) — переиспользуем _VOICE_QOS.
        self._quest_wake_pub = self.create_publisher(
            AudioData, "/audio/quest_wake", _VOICE_QOS
        )
        # ADR-0071 step 5a: wake-channel (stream_id=2) observability.
        # Latched-событие {state: active|paused} для дашборда и e2e-тестов.
        # Публикуется из set_wake_stream_state (JSON_CMD voice_listen_*).
        self._wake_stream_pub = self.create_publisher(
            String, "/avatar/wake_stream", _RE
        )
        # voice_mode → супервизор (ADR-0028 S5): /avatar/set_voice_mode.
        self._set_voice_mode_pub = self.create_publisher(
            String, "/avatar/set_voice_mode", _RE
        )
        # ADR-0087 (2026-09-09): AV-28 §P7 set_voice_preset/language
        # publishers удалены вместе с Bridge-методами — легаси style-путь,
        # заменён voice_pipeline (см. комментарий у методов ниже).
        # AV-27 / issue #1919 — TTS picker: set_voice / preview_voice →
        # супервизор (ADR-0028 S5/S12 — никаких прямых SetParameters из
        # quest_node на tts_node). Топики std_msgs/String (JSON payload),
        # симметрично /avatar/set_voice_mode.
        self._set_voice_pub = self.create_publisher(String, "/avatar/set_voice", _RE)
        self._preview_voice_pub = self.create_publisher(
            String, "/avatar/preview_voice", _RE
        )
        # Шаг 4б (issue #1989, t_80e7aa1e): конфиг пайплайна грипа →
        # супервизор. std_msgs/String с JSON {llm_enabled, preset, language}.
        # supervisor (_on_grip_voice_pipeline, supervisor_node.py:2634)
        # валидирует whitelist ещё раз и кладёт в self._pipeline_*.
        # Это ОТДЕЛЬНЫЙ топик от /avatar/set_voice_{preset,language} —
        # те меняют voice_preset на dialog_node (личность), этот —
        # _pipeline_* на супервизоре (грип-трансформация).
        self._voice_pipeline_pub = self.create_publisher(
            String, "/avatar/voice_pipeline", _RE
        )
        # Ответы preview_voice (String JSON):
        # /avatar/preview_voice/result — done/error с request_id;
        # /avatar/preview_voice/audio  — metaданные аудио (String JSON);
        # /avatar/preview_voice/error  — error напрямую.
        # payload для audio — JSON с audio_b64 (base64-encoded bytes);
        # BINARY-топик пока не используется (MVP — base64 внутри String).
        self._preview_result_sub = self.create_subscription(
            String, "/avatar/preview_voice/result", self._on_preview_result, 10
        )
        self._preview_audio_sub = self.create_subscription(
            String, "/avatar/preview_voice/audio", self._on_preview_audio, 10
        )
        self._preview_error_sub = self.create_subscription(
            String, "/avatar/preview_voice/error", self._on_preview_error, 10
        )
        # ADR-0055 / issue #1993 — обратный канал ТАРС в шлем (шаг 5б):
        # /avatar/tts/audio (AudioData int16 LE PCM) → ws_server.deliver_audio(
        # stream="operator_tts", ...) для воспроизведения в шлеме. Тот же
        # формат и QoS, что у /voice/audio/speech (см. tts_node audio_qos).
        # Side-channel SpeechRequest(sink=headset) (#4252; раньше String JSON
        # /avatar/tts/request) даёт ДЕТЕРМИНИРОВАННУЮ привязку speech_id → ws
        # ДО прихода первого аудио-чанка (без race «request ушёл, ws ещё не
        # зарегистрирован»).
        # Параметры вынесены: forward-compat тесты + override через launch.
        from rclpy.qos import (  # noqa: PLC0415
            DurabilityPolicy as _Durability,
            HistoryPolicy as _History,
            QoSProfile as _Qos,
            ReliabilityPolicy as _Reliability,
        )
        _avatar_audio_qos = _Qos(
            reliability=_Reliability.BEST_EFFORT,
            history=_History.KEEP_LAST,
            depth=10,
            durability=_Durability.VOLATILE,
        )
        # Параметры: ADR-0055 §quest_node.
        self.declare_parameter("avatar_tts_audio_topic", "/avatar/tts/audio")
        # ADR-0078 §4 follow-up (issue #2162) — side-channel sample_rate
        # (String JSON от tts_node). Параметризован для тестов.
        self.declare_parameter("avatar_tts_audio_meta_topic", "/avatar/tts/audio_meta")
        # ADR-0078 §3.6 / issue #2162 follow-up — wake-word «ТАРС» принят
        # (stt_node → /avatar/stt/result) → tars_state accepted в WS.
        self.declare_parameter("avatar_stt_result_topic", "/avatar/stt/result")
        self._avatar_tts_audio_topic = str(
            self.get_parameter("avatar_tts_audio_topic").value
        )
        self._avatar_tts_audio_meta_topic = str(
            self.get_parameter("avatar_tts_audio_meta_topic").value
        )
        self._avatar_stt_result_topic = str(
            self.get_parameter("avatar_stt_result_topic").value
        )
        # Текущий avatar-request-id и привязанный ws. Обновляются в
        # ``_on_headset_speech_request`` (side-channel). Используются в
        # ``_on_avatar_tts_audio`` для маршрутизации чанков в шлем.
        self._current_avatar_request_id: Optional[str] = None
        self._current_avatar_ws: Optional[Any] = None
        # ADR-0078 §4: кеш request_id → sample_rate. Заполняется в
        # ``_on_avatar_tts_audio_meta`` (side-channel) и используется в
        # ``_on_avatar_tts_audio`` для ``deliver_audio(sample_rate=...)``.
        self._avatar_request_sample_rate: dict[str, int] = {}
        self._avatar_audio_sub = self.create_subscription(
            AudioData, self._avatar_tts_audio_topic,
            self._on_avatar_tts_audio, _avatar_audio_qos,
        )
        # ADR-0078 §4 follow-up: side-channel sample_rate (String JSON
        # {request_id, sample_rate, ts_ms}) от tts_node. Публикуется ДО
        # каждого AudioData в /avatar/tts/audio. Кешируем request_id →
        # sample_rate для _on_avatar_tts_audio и одновременно шлём в WS
        # tars_state accepted.
        self._avatar_audio_meta_sub = self.create_subscription(
            String, self._avatar_tts_audio_meta_topic,
            self._on_avatar_tts_audio_meta, 10,
        )
        # ADR-0078 §3.6: stt_node публикует /avatar/stt/result когда
        # wake-слово «ТАРС» распознано (после фильтрации). Это самое
        # раннее «принято к обработке» в цикле ТАРС-в-шлем.
        self._avatar_stt_result_sub = self.create_subscription(
            String, self._avatar_stt_result_topic,
            self._on_avatar_stt_result, 10,
        )
        self._avatar_tts_request_sub = self.create_subscription(
            SpeechRequest, speech_client.SPEECH_REQUEST_TOPIC,
            self._on_headset_speech_request, 10,
        )
        # issue #3253 (Ш2) — сервер сам шлёт стадии ТАРС: thinking (старт
        # LLM, от supervisor'а), speaking (первый чанк в шлем), idle +
        # operator_tts_done (после конца звука / отмены / ошибки).
        # Путь реплики и логика — в tars_stage_relay.py (ADR-0145: QuestNode
        # не растим). ws_server — геттером: он создаётся ниже подписок.
        self._tars_relay = TarsStageRelay(lambda: self.ws_server, self.get_logger())
        # Экран «ЛИЦА» (ADR-0135, #6033): список и снимки у владельца лиц /perception/people; ws_server берёт
        # его как bridge.faces (server/faces_cmd.py). Отдельный класс — ADR-0145: QuestNode не растим.
        self.faces = FacesRelay(self)
        self._tars_stage_sub = self.create_subscription(
            String, AVATAR_TARS_STAGE_TOPIC, self._tars_relay.on_supervisor_stage, 10,
        )
        self._speech_event_sub = self.create_subscription(
            SpeechEvent, speech_client.SPEECH_EVENT_TOPIC, self._tars_relay.on_speech_event, 10,
        )
        self._tars_stage_timer = self.create_timer(
            TARS_STAGE_TICK_S, self._tars_relay.tick
        )
        # issue #1988 (шаг 4а) — consumer /avatar/command_result: ответ ТАРС
        # (summary) транслируется всем WS-сессиям JSON_EVENT-ом
        # (type="avatar_command_result"). Поверхность на клиенте (панель
        # Quest) — шаг 05b; здесь ROS→WS-relay.
        self._avatar_command_result_sub = self.create_subscription(
            String,
            AVATAR_COMMAND_RESULT_TOPIC,
            self._on_avatar_command_result,
            10,
        )
        # issue #2113 (quest #2112, Captain Bridge) — consumer /tars1/text:
        # tts_node зеркалит avatar_text сюда на каждую реплику в шлем
        # (см. tts_node._publish_tars1_text). Тот же relay-паттерн, что у
        # avatar_command_result чуть выше: String JSON → JSON_EVENT всем
        # WS-сессиям (type="tars1_text"). Поверхность на клиенте —
        # tars1Panel.append/setStreaming в main.ts.
        self._tars1_text_sub = self.create_subscription(
            String,
            "/tars1/text",
            self._on_tars1_text,
            10,
        )
        # issue #2113 — consumer /avatar/tars/panel_url: avatar_supervisor
        # (tars_panel.py) публикует URL Grafana-панели после LLM tool call
        # show_metrics(query). Relay в JSON_EVENT (type="tars_panel_url");
        # клиент — tars2Panel.setPanelUrl/setState в main.ts.
        # issue #3253 Ш3 — служебная информация экрана ТАРС 1: DJ-режим/тема
        # и узнанный по голосу собеседник сводятся в событие tars_status
        # (core/tars_status.py); клиент кладёт его в tars1Panel.setInfo.
        # «синтез» на ТАРС 1 — голос ТАРС: свой, если выбран, иначе голос личности (#5827).
        self._tars_status = TarsStatusRelay(
            lambda: (self.bridge._active_provider, tars_voice(self.bridge._active_voice, self.bridge._operator_voice)),
            lambda event: self.ws_server.broadcast_json_event(event),
            lambda text: self.get_logger().debug(text),
        )
        self._speaker_result_sub = self.create_subscription(
            SpeakerResult, "/voice/speaker/result", self._tars_status.on_speaker_result, 10
        )
        # #3253 Ш3б: llm/wake-слова — latched-топики dialog_node.
        _tars_latched = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        # DJ-режим и тема — из latched-снимка плеера (ADR-0149: писатель один, PlayerOwner).
        self._music_state_sub = self.create_subscription(
            String, "/voice/music/state", self._tars_status.on_music_state, _tars_latched
        )
        self._llm_status_sub = self.create_subscription(
            String, "/voice/llm_status", self._tars_status.on_llm_status, _tars_latched
        )
        self._wake_words_sub = self.create_subscription(
            String, "/voice/wake_words", self._tars_status.on_wake_words, _tars_latched
        )
        # #5972 — режим «наедине»: супервизор держит защёлкнутую тему {on, until, ts}; шлем пишет его в строке ТАРС 1.
        self._alone_mode_sub = self.create_subscription(
            String, "/avatar/alone_mode", self._tars_status.on_alone_mode, _tars_latched
        )
        # У Личности свой режим «наедине» (dialog_node, та же форма) — шлем пишет его в строке «рядом» на ТАРС 1.
        self._personality_alone_sub = self.create_subscription(
            String, "/dialog/alone_mode", self._tars_status.on_personality_alone, _tars_latched
        )
        self._tars_status_timer = self.create_timer(1.0, self._tars_status.on_timer)
        # issue #5698 — сохранённые точки навигации на карте мостика: реестр активной карты приходит
        # «защёлкнутой» темой (издатель повторяет её раз в 5 с) и уходит клиентам событием nav_waypoints.
        self._waypoints = WaypointsRelay(
            lambda event: self.ws_server.broadcast_json_event(event),
            lambda text: self.get_logger().warning(text),
        )
        self._waypoints_sub = self.create_subscription(
            String, "/navigation/waypoints", self._waypoints.on_message, _tars_latched
        )
        self._waypoints_timer = self.create_timer(1.0, self._waypoints.on_timer)
        # issue #5895 — экран «ГОЛОВА»: события хода робота (услышал, кому, решил, делает, сказал, итог) из
        # /dialog/mind — клиентам событием mind_event, вошедшему позже — снимком последних (core/mind_feed.py).
        # Доска задач /dialog/tasks («защёлкнутая»: маршрут и действия в работе) — событием mind_tasks (core/mind_tasks.py).
        # Сеансы и рассылка — лямбдами: сервер создаётся ниже подписок.
        self._mind = MindRelay(
            lambda event: self.ws_server.broadcast_json_event(event),
            lambda: tuple(self.ws_server._sessions),
            lambda text: self.get_logger().warning(text),
            tasks=MindTasks(),
        )
        self._mind_sub = self.create_subscription(String, "/dialog/mind", self._mind.on_message, 10)
        self._mind_tasks_sub = self.create_subscription(String, "/dialog/tasks", self._mind.on_tasks, _tars_latched)
        self._mind_timer = self.create_timer(1.0, self._mind.on_timer)
        # issue #5888 — метки потолка на плане этажа и на полу: раскладка («защёлкнутая», кадр map) и видимые сейчас
        # (core/ceiling_tags.py) — клиентам событием ceiling_tags. Нет источника — нет события.
        self._ceiling_tags = CeilingTagsRelay(
            lambda event: self.ws_server.broadcast_json_event(event),
            lambda text: self.get_logger().warning(text),
        )
        self._ceiling_layout_sub = self.create_subscription(
            String, "/ceiling_tags/layout", self._ceiling_tags.on_layout, _tars_latched
        )
        self._ceiling_seen_sub = self.create_subscription(String, "/ceiling_tags/seen", self._ceiling_tags.on_seen, 10)
        self._ceiling_tags_timer = self.create_timer(1.0, self._ceiling_tags.on_timer)
        # issue #5379 — «НЕТ КАРТЫ»: сторож локализации («защёлкнутая», при переходах) — клиентам событием
        # localization_guard, при перемене и раз в 5 с (core/localization_guard.py).
        self._localization_guard = LocalizationGuardRelay(
            lambda event: self.ws_server.broadcast_json_event(event),
            lambda text: self.get_logger().warning(text),
        )
        self._localization_guard_sub = self.create_subscription(
            String, "/navigation/localization_guard", self._localization_guard.on_message, _tars_latched
        )
        self._localization_guard_timer = self.create_timer(1.0, self._localization_guard.on_timer)
        # issue #6158 — панель «НАБЛЮДЕНИЕ»: итог «понаблюдай» (JSON) и решающая мозаика кадров (JPEG ≤150 КБ, frame_id —
        # id наблюдения) — клиентам событиями observe_result / observe_mosaic, вошедшему позже — снимком
        # (core/observe_feed.py). Наблюдений не было — событий нет.
        self._observe = ObserveRelay(
            lambda event: self.ws_server.broadcast_json_event(event),
            lambda: tuple(self.ws_server._sessions),
            lambda text: self.get_logger().warning(text),
        )
        self._observe_result_sub = self.create_subscription(
            String, "/perception/observe/result", self._observe.on_result, 10
        )
        self._observe_mosaic_sub = self.create_subscription(
            CompressedImage, "/perception/observe/mosaic", self._observe.on_mosaic, 2
        )
        self._observe_timer = self.create_timer(1.0, self._observe.on_timer)
        # ADR-0178 §4 (Э2) — «замок HIL»: робот на стенде, колёса стоят, руль и цели идут в симулятор. Узел сима шлёт
        # /hil/state раз в 2 с, пока стенд включён — клиентам событием hil_state (core/hil_state.py).
        self._hil_state = HilStateRelay(
            lambda event: self.ws_server.broadcast_json_event(event),
            lambda text: self.get_logger().warning(text),
        )
        self._hil_state_sub = self.create_subscription(String, "/hil/state", self._hil_state.on_message, 10)
        self._hil_state_timer = self.create_timer(1.0, self._hil_state.on_timer)
        # «ГОЛОВА»: куда робот едет на самом деле — цель Nav2 от любого источника (диалог, скрипт, тул, мостик), имя —
        # по точке реестра у конца пути; клиентам событием nav_activity (core/nav_activity.py, замечание владельца 18.12).
        self._nav_activity = NavActivityRelay(
            lambda event: self.ws_server.broadcast_json_event(event),
            lambda text: self.get_logger().warning(text),
            self._waypoints.points,
        )
        self._nav_activity_subs = subscribe_nav_activity(self, self._nav_activity)
        self._nav_activity_timer = self.create_timer(1.0, self._nav_activity.on_timer)
        self._tars_panel_url_sub = self.create_subscription(
            String,
            "/avatar/tars/panel_url",
            self._on_tars_panel_url,
            10,
        )
        # issue #2184 — consumer /avatar/tars/panel_data: те же tool call'ы,
        # но с РЯДАМИ ТОЧЕК из Prometheus/Loki, а не с одной ссылкой.
        # Relay в JSON_EVENT (type="tars_panel_data"); клиент рисует их на
        # canvas (tars2Panel.setPanelData). URL-канал выше остаётся ради
        # обратной совместимости со старыми сборками клиента.
        self._tars_panel_data_sub = self.create_subscription(
            String,
            "/avatar/tars/panel_data",
            self._on_tars_panel_data,
            10,
        )
        # Подписка на /voice/tts/voices (TRANSIENT_LOCAL depth=1) — это
        # первый TRANSIENT_LOCAL publisher tts_node (см. design t_5b9d5d0c
        # §47-49). RELIABLE обязательно — TRANSIENT_LOCAL «latched» semantics
        # работают только при совпадении durability обеих сторон.
        _LATCHED_VOICES_QOS = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._voices_sub = self.create_subscription(
            String,
            VOICES_TOPIC,
            self._on_tts_voices,
            _LATCHED_VOICES_QOS,
        )
        # /voice/tts/provider_state — SoT для active_provider/active_voice.
        self._provider_state_sub = self.create_subscription(
            String,
            "/voice/tts/provider_state",
            self._on_tts_provider_state,
            10,
        )
        # AV-19 (issue #1911, ADR-0028 §4.4 S10): relay teleop_heartbeat.
        # Сюда ws_server релеит клиентский teleop_heartbeat / teleop_twist
        # от имени client_id (см. WSSServer._on_json_cmd).
        #
        # Тип — IDL ``rob_box_supervisor_msgs/msg/TeleopHeartbeat``
        # (issue #2189): до #2189 здесь был ``std_msgs/String`` (JSON), и
        # супервизор-арбитр, подписанный на ``TeleopHeartbeat``, вообще не
        # получал ничего → LockManager.heartbeat() никогда не вызывался,
        # dead-man 500 мс (ADR-0028 §4.4 S10) был нерабочим. Тип паблишера
        # и подписчика должны совпадать — иначе ROS2 их не соединит.
        #
        # IDL может быть не собран (CI / fresh clone без ``colcon build``
        # пакета ``rob_box_supervisor_msgs``) → try/except ImportError и
        # relay no-op с WARN-логом, чтобы нода оставалась живой (monitor-safe,
        # ADR-0028 §4.5).
        try:
            from rob_box_supervisor_msgs.msg import (  # noqa: PLC0415
                TeleopHeartbeat as _TeleopHeartbeatMsg,
            )

            self._heartbeat_pub = self.create_publisher(
                _TeleopHeartbeatMsg, "/teleop_heartbeat", _RE
            )
        except ImportError:
            self._heartbeat_pub = None
            self.get_logger().warning(
                "rob_box_supervisor_msgs/msg/TeleopHeartbeat not built "
                "(colcon build пакета rob_box_supervisor_msgs?). /teleop_heartbeat "
                "publisher не создан — relay из ws_server будет no-op, "
                "dead-man enforcement недоступен (ADR-0028 §4.5 monitor-safe)."
            )

        # Phase 2 (issue #2002, ADR-0013): supervisor service-client —
        # ЕДИНЫЙ /supervisor/execute (ExecuteCommand.srv, ADR-0051 §2.1).
        # supervisor.execute(Command) реально проксирует в avatar_arbiter
        # (LockManager/FSM, ADR-0051 §2.2). Старые Trigger-клиенты
        # на /avatar_arbiter/{acquire_floor,release_floor,set_avatar_mode}
        # удалены в Phase 2 C3 — клиент ходит только через execute.
        from rob_box_supervisor_msgs.srv import ExecuteCommand as _Exc  # noqa: PLC0415
        from rob_box_supervisor_msgs.msg import Command as _Cmd  # noqa: PLC0415

        try:
            self._srv_execute = self.create_client(
                _Exc,
                "/supervisor/execute",
            )
        except Exception:  # pragma: no cover — rclpy без executor
            self._srv_execute = None

        # /avatar/state подписка для STATE_UPDATE broadcast (транзент_локал,
        # depth 1 = «latched» по ADR-0028 §4.3 + supervisor_node:153-162).
        # QoS — те же параметры, что и у publisher'а супервизора; иначе
        # подписка не увидит late-joining snapshot.
        from rclpy.qos import (
            DurabilityPolicy as _DPolicy,
            ReliabilityPolicy as _RPolicy,
        )  # noqa: PLC0415

        _STATE_QOS = QoSProfile(
            depth=1,
            durability=_DPolicy.TRANSIENT_LOCAL,
            reliability=_RPolicy.RELIABLE,
        )
        try:
            self._avatar_state_sub = self.create_subscription(
                String,
                "/avatar/state",
                self._on_avatar_state_msg,
                _STATE_QOS,
            )
        except Exception:  # pragma: no cover
            self._avatar_state_sub = None
        # Разборщик проверяем на старте, а не на первом сообщении: если пакета в образе нет,
        # ошибка стоит в начале журнала узла (#5559).
        report_missing_avatar_state_decoder(self.get_logger())
        # Подписки для стримов (Phase 1.4 v2: lidar + camera_rear-фолбэк через
        # ROS; остальные камеры — мимо ROS через CameraProvider).
        self._odom_sub = self.create_subscription(Odometry, "/odom", self._on_odom, _RE)
        self._scan_sub = self.create_subscription(
            LaserScan, "/scan", self._on_scan, _RE
        )
        # Камеры подписываются только пока шлем смотрит соответствующий
        # стрим (см. streams/ros_demand.py): постоянная подписка держала
        # OAK-D и потолочную камеру включёнными (lazy publisher) — ~90% CPU
        # в oak-d и ~10 МБ/с zenoh без подключённого шлема.
        #
        # camera_rear (0x1001): OAK-D color JPEG (image_transport compressed) →
        # форвардим bytes as-is в WS. Лёгкий путь: без cv2/numpy/перекодирования,
        # сеть грузится ~300 KB/s вместо raw ~13.5 MB/s.
        def _camera_rear_sub():
            return self.create_subscription(
                CompressedImage,
                "/camera/camera/color/image_raw/compressed",
                self._on_camera_image,
                _CAMERA_QOS,
            )

        # camera_ceiling (0x1005): usb_cam публикует потолочную камеру в
        # /ceiling_camera/image_raw/compressed. Форвардим JPEG as-is — тот
        # же лёгкий путь, что у camera_rear.
        def _camera_ceiling_sub():
            return self.create_subscription(
                CompressedImage,
                "/ceiling_camera/image_raw/compressed",
                self._on_ceiling_image,
                _CAMERA_QOS,
            )

        # camera_oak_depth (0x1004): OAK-D depth из oak-d ROS-контейнера.
        # Тот же паттерн, что у camera_ceiling: capture-поток через depthai
        # в образе rob-box-quest не работает (depthai отсутствует → поток
        # завершается с «thread exits», панель глубины в шлеме остаётся
        # пустой при живом потоке кадров от oak-d). Берём готовые кадры
        # из ROS-топика compressedDepth (PNG-кодированный mono16 depth,
        # формат тот же, что в telegram_node:101). Клиент Quest рендерит
        # их как есть (см. docs/architecture/meta-quest-api.md §4.4).
        def _camera_oak_depth_sub():
            return self.create_subscription(
                CompressedImage,
                "/camera/camera/depth/image_rect_raw/compressedDepth",
                self._on_depth_image,
                _CAMERA_QOS,
            )

        # nav_path (0x1104, issue #3151): глобальный план Nav2. planner_server
        # публикует ``plan`` (reliable, volatile, depth 1) — подписываемся
        # только пока шлем смотрит путь, тем же demand-механизмом, что камеры.
        def _nav_path_sub():
            return self.create_subscription(Path, "/plan", self._on_nav_plan, _RE)

        # Слои местной навигации (issue #5660): локальный костмап и траектория
        # контроллера. Кадры собирает LocalNavStreams; подписки — тем же
        # demand-механизмом: слой никто не смотрит — тему робота не слушаем,
        # и через шлюз площадки она не идёт. Мост создаётся ниже, поэтому
        # отправка связана поздно — лямбдой: с ``self.bridge.publish_frame``
        # напрямую узел падал на старте (выкатка 13.12.2026; порядок в
        # ``__init__`` сторожит test_quest_node_init_order.py).
        self._local_nav = LocalNavStreams(
            lambda ui_name, payload: self.bridge.publish_frame(ui_name, payload),
            lambda: self._latest_odom,
        )
        # Рамки детекций на главном экране (#6037): события детектора → кадры рамок, 5 Гц; подписка — пока смотрят.
        self._detections = DetectionFrames(lambda payload: self.bridge.publish_frame("person_detections", payload))
        self._detections_timer = self.create_timer(DETECTIONS_TICK_S, self._detections.tick)
        self._camera_factories = {
            "camera_rear": _camera_rear_sub,
            "camera_ceiling": _camera_ceiling_sub,
            "camera_oak_depth": _camera_oak_depth_sub,
            "nav_path": _nav_path_sub,
            "person_detections": lambda: subscribe_vision_events(self, self._detections.on_event),
            # Служебная: «в кадре никого» детектора — рамки гаснут сразу; держится, пока смотрят рамки.
            FRAME_CLEAR_DEMAND: lambda: subscribe_frame_clear(self, self._detections.on_clear),
            "costmap_local": lambda: self.create_subscription(
                OccupancyGrid, "/local_costmap/costmap", self._local_nav.on_costmap, _RE
            ),
            "nav_local_path": lambda: self.create_subscription(
                Path, "/local_plan", self._local_nav.on_local_plan, _RE
            ),
            # Служебная: поза робота в кадре костмапа — из контура корпуса,
            # который костмап публикует сам. Держится, пока смотрят хоть один
            # из двух слоёв выше (local_layers_demand).
            LOCAL_POSE_DEMAND: lambda: self.create_subscription(
                PolygonStamped,
                "/local_costmap/published_footprint",
                self._local_nav.on_footprint,
                _RE,
            ),
        }
        # map_2d (0x1103): SLAM-карта rtabmap. Публикуется TRANSIENT_LOCAL
        # (latched) — подписка обязана совпадать, иначе уже опубликованная
        # карта не придёт до следующего обновления, а оно может быть через
        # минуты.
        _MAP_QOS = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        # #5657: консоль площадки историю /rtabmap/map не получает (шлюз её не отдаёт), а rtabmap на стоящем роботе
        # карту заново не издаёт — после перезапуска консоли пол оставался пустым. Пока карты нет, консоль сама
        # просит её вызовом get_map (map_start_fetch.py). Создаётся до подписки: _on_map отмечает в нём карту.
        self._map_fetcher = MapStartFetcher(self, self._on_map)
        self._map_sub = self.create_subscription(
            OccupancyGrid, "/rtabmap/map", self._on_map, _MAP_QOS
        )
        # voice_state (0x1202): состояние голоса → нормализованный msgpack-фрейм → WS-подписчикам. Источник
        # одной таблицей — rob_box_core.voice_state (issue #3911): TurnEvent/SpeechEvent/SessionState (watch).
        self._voice = voice_state.VoiceStateTracker()
        voice_state.watch(self, self._voice, lambda state: send_voice_state(self, state))
        # Эх последнего state — для тестов моста без полного ROS-стека.
        self._last_voice_state: dict[str, Any] = {
            "state": "idle",
            "detail": None,
        }
        # Батарея, запасные источники (Wave 3.A): JSON-снапшот сенсор-борда + VESC-напряжение.
        # На роботе оба молчат; основной источник — /battery_state, подписка ниже, у агрегатора статуса.
        # vesc_msgs есть не в каждом образе (пакет собирается на Main Pi),
        # поэтому подписка опциональная — без него остаётся JSON-путь.
        battery_topic = str(self.get_parameter("battery_json_topic").value)
        self._battery_json_sub = self.create_subscription(
            String, battery_topic, self._on_battery_json, _RE
        )
        self._vesc_state_sub = None
        try:
            from vesc_msgs.msg import VescStateStamped  # noqa: WPS433

            self._vesc_state_sub = self.create_subscription(
                VescStateStamped,
                "/sensors/motor_state/front_left",
                self._on_vesc_state,
                _RE,
            )
        except ImportError:
            self.get_logger().info(
                "vesc_msgs unavailable — battery voltage from JSON snapshot only"
            )
        self._latest_odom: Optional[Odometry] = None
        self._status = StatusAggregator()
        self._service_watch = ServiceWatch()
        # Сверка типов тем с графом ROS (#6302): на Lyrical узлы с разными версиями одного сообщения молча не
        # слышат друг друга. Темы с расхождением — в /healthz консоли и в журнале.
        self._type_watcher = TypeWatcher(self, self._status.set_type_mismatch)
        # Заряд робота — /battery_state (battery_state_publisher, #5558). Разбор живёт в агрегаторе
        # статуса (streams/status.py); когда этот источник дал заряд, запасные его не перебивают.
        self._battery_state_sub = self.create_subscription(
            BatteryState, "/battery_state", self._status.on_battery_state, _RE
        )
        # AV-26: state для evaluate_alerts() — список Alert'ов, активных
        # на прошлом тике. Храним тут, не в Bridge, потому что Bridge живёт
        # без ROS и не должен зависеть от WS-сессии.
        self._active_alerts: list[Alert] = []
        self._odom_motion_tracker = OdomMotionTracker()

        # WS server (инициализируем первым чтобы передать в Bridge).
        from .server.ws_server import ACTIVE_PIN

        self.ws_server = WSSServer(
            bridge=NoOpBridge(),
            pin=ACTIVE_PIN,
            require_teleop_floor=self._require_teleop_floor,
            arbiter_state_max_age_s=self._arbiter_state_max_age_s,
            static_build=_read_static_build(self),
            resize_jpeg_quality=int(self.get_parameter("stream_resize_jpeg_quality").value),
        )
        self.bridge = QuestBridge(
            node=self,
            cmd_vel_quest_pub=self._pub_quest,
            cmd_vel_emergency_pub=self._pub_emergency,
            ws_server=self.ws_server,
            voice_in_pub=self._voice_in_pub,
            stop_speech=lambda: speech_client.cancel(
                self, agent=speech_client.ANY_AGENT, reason="ptt"
            ),
            sound_stop_pub=self._sound_stop_pub,
            stt_in_pub=self._stt_in_pub,
            quest_wake_pub=self._quest_wake_pub,
            wake_stream_pub=self._wake_stream_pub,
            set_voice_mode_pub=self._set_voice_mode_pub,
            set_voice_pub=self._set_voice_pub,
            preview_voice_pub=self._preview_voice_pub,
            voice_pipeline_pub=self._voice_pipeline_pub,
            voices_cache_ttl_sec=float(
                self.get_parameter("voices_cache_ttl_sec").value
            ),
            voices_source_alive=lambda: self.count_publishers(VOICES_TOPIC) > 0,
            heartbeat_pub=self._heartbeat_pub,
            # Phase 2 (issue #2002): QuestBridge теперь ходит через
            # ЕДИНЫЙ /supervisor/execute (ExecuteCommand.srv). Legacy
            # Trigger-клиенты на /avatar_arbiter/* удалены (ADR-0013).
            supervisor_execute_client=self._srv_execute,
            avatar_state_subscription=self._avatar_state_sub,
        )
        # Replace NoOpBridge на реальный (после создания обоих).
        self.ws_server.bridge = self.bridge
        # Экран «ЛИЦА» (#6033): команды face_* берут FacesRelay как bridge.faces (server/faces_cmd.py). Мост сервера —
        # QuestBridge, не узел: без этой строки консоль отвечала шлему «unavailable» (консоль площадки 16.12 18:41Z).
        self.bridge.faces = self.faces
        # issue #3151: nav-цели из VR → Nav2 NavigateToPose; nav_status —
        # broadcast всем сессиям, по завершении цели гасим путь на полу.
        nav2 = create_nav2_goal_bridge(
            self,
            emit=self.ws_server.broadcast_json_event,
            on_terminal=self.bridge.publish_nav_path_clear,
            # #5741: ответ Nav2 «доехал» сверяется с тем, где робот на самом деле. Поле с позой
            # узел заводит ниже, поэтому getattr: до первой локализации позы нет.
            robot_pose=lambda: pose_with_age(getattr(self, "_latest_map_pose", None), time.monotonic()),
        )
        self.bridge.attach_nav2(nav2)
        # Плитка «СТАНЦИЯ» (#6302): opennav_docking DockRobot/UndockRobot; станция одна — имя и тип из параметров.
        self.bridge.goals.dock = create_dock_bridge(
            self,
            emit=self.ws_server.broadcast_json_event,
            dock_id=str(self.get_parameter("dock_id").value),
            dock_type=str(self.get_parameter("dock_type").value),
        )
        # «ГОЛОВА»: цель консоли в nav_activity — «с пульта» (core/nav_activity.py). Без nav2_msgs моста нет — и своих
        # целей нет.
        self._nav_activity.own_goal = getattr(nav2, "active_goal_key", None)
        # Подъезд к станции при стыковке с мостика (#6302) — тоже «с пульта».
        self._nav_activity.console_docking = self.bridge.goals.dock_active
        self._camera_subs = DemandDrivenSubscriptions(
            self, self._camera_factories, detections_demand(local_layers_demand(self.ws_server.has_subscribers))
        )
        self._camera_demand_timer = self.create_timer(1.0, self._camera_subs.tick)
        if log_pin:
            self.get_logger().warning(
                f"🔑 Quest PIN: {ACTIVE_PIN} "
                "(show this to operator — required to start a session)"
            )

        # CameraProvider — capture-loop в отдельных потоках (depthai/OpenCV).
        # Пока не доступны в dev-env, на роботе (Phase 1.6) добавятся.
        # camera_ceiling здесь больше нет: /dev/video0 держит контейнер
        # `ceiling-camera` (usb_cam) и в этот контейнер устройство не
        # прокинуто вовсе — capture-поток только писал в лог «cannot open
        # /dev/video0» и умирал. Потолочная камера теперь ROS-стрим, см.
        # `_on_ceiling_image` и streams/registry.py.
        #
        # camera_oak_depth тоже больше НЕ запускается здесь (issue #2138.B):
        # depthai в образе ``rob-box-quest`` нет → capture-поток завершается
        # с «camera camera_oak_depth unavailable — thread exits» на каждом
        # старте, и панель глубины в шлеме остаётся пустой при живом потоке
        # кадров от ``oak-d``. Глубина теперь ROS-стрим (compressedDepth),
        # см. `_on_depth_image` и streams/registry.py.
        #
        # camera_oak_color остаётся как depthai-stub (отдельная карточка,
        # правило маленьких PR — ADR-0013): capture-поток стартует,
        # ``OakDepthaiSource.open()`` возвращает False на образе без
        # depthai → поток тихо завершается. Цвет на роботе уже приходит
        # через ROS-топик camera_rear (0x1001), см. `_on_camera_image`.
        cameras = [
            ("camera_oak_color", "oak:color", 15.0),
        ]
        self._camera_provider = CameraProvider(cameras=cameras)
        for ui_name, source_id, _fps in cameras:
            self.bridge._camera_id_to_ui[source_id] = ui_name
        self._camera_provider.set_callback(self.bridge.on_camera_frame)
        # issue #5752: какие потоки каталога консоль может отдать — из ROS (подписки и фабрики по требованию) и камеры
        # в процессе узла, пока их открытие не провалилось. На остальные — subscribe_nack{reason:"no_source"}.
        self.ws_server.stream_sources = StreamSources(
            served=(*self._camera_factories, *ROS_STREAMS_ALWAYS),
            direct=self._camera_provider.ui_names,
            direct_failed=self._camera_provider.failed,
        )

        # Запускаем aiohttp в отдельном thread (rclpy и aiohttp —
        # оба event-loop; запускать aiohttp в rclpy callback'е нельзя).
        self._aio_thread: Optional[threading.Thread] = None
        self._aio_loop: Optional[asyncio.AbstractEventLoop] = None
        self._stop_event = threading.Event()

        # Периодический tick 30 Гц (publish cmd_vel_quest пока свежо).
        self._tick_timer = self.create_timer(PUBLISH_PERIOD_S, self._on_tick_timer)
        # Watchdog check (раз в 100 мс).
        self._watchdog_timer = self.create_timer(0.1, self._on_watchdog_timer)
        # issue #3151: честный обрыв зависшей nav-цели, если Nav2 умер
        # между accept и result (см. nav2_goal.NAV2_RESULT_TIMEOUT_S=15с).
        self._nav2_timeout_timer = self.create_timer(1.0, self.bridge.nav2_check_timeout)
        # robot_status (1 Hz).
        self._status_timer = self.create_timer(1.0, self._on_status_timer)
        # AV-26 / R7: robot_alert evaluation — 1 Hz, чтобы не было мигающего
        # тоста на границе порога. Минимум, который нужен чтобы hold_ms=10 с
        # отрабатывал с точностью до 1 с (10..11 с).
        self._alert_timer = self.create_timer(1.0, self._on_alert_timer)
        # map_2d: поза робота на карте (5 Гц). Сама решётка приходит редко и
        # едет в PNG (см. Bridge.on_map), а вот пол под оператором обязан
        # ехать вместе с роботом — поэтому лёгкий кадр «только поза» шлём
        # чаще карты. Он ~130 байт, это дешевле, чем гонять PNG.
        self._map_pose_timer = self.create_timer(0.2, self._on_map_pose_timer)

        # quest_node #2618: убрали tf2_ros.Buffer + TransformListener.
        # Раньше ``Buffer()`` подписывался на ``/tf`` + ``/tf_static`` (15–100 Гц
        # на роботе — base_controller, IMU, camera_link), и каждый tf-кадр
        # пробуждал rclpy executor на этой ноде + пересобирал WaitSet на
        # rmw_zenoh. Получался busy-loop в покое: ~62% одного ядра (см. py-spy
        # top из issue #2618). Теперь лёгкая подписка только на
        # ``/rtabmap/localization_pose`` (PoseWithCovarianceStamped, ~1 Гц при стоящем
        # роботе, эпизодически чаще при SLAM-локализации). Подход зеркалит
        # fix в rob_box_mcp_tools/mcp_server.py e90f8a4ff (там — /odom;
        # здесь — /rtabmap/localization_pose, потому что quest нужен
        # поза в ``map`` frame для наложения на PNG-карту, а не в ``odom``).
        self._tf_buffer = None
        self._tf_listener = None
        self._latest_map_pose: Optional[tuple[float, float, float, float]] = (
            None
        )  # (x, y, yaw, ts_monotonic); ``None`` пока rtabmap не прислал ни одной локализации.
        # Тип — PoseWithCovarianceStamped: именно им публикует rtabmap
        # (замер на роботе 16.09). ``ros2 topic info`` показывает на топике
        # ещё и PoseStamped, но это лишь подписка context_aggregator, а не
        # второй издатель. Подписка PoseStamped на rmw_zenoh не получит ни
        # одного сообщения, и карта в Quest останется без позы.
        self._localization_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            "/rtabmap/localization_pose",
            self._on_localization_pose,
            _RE,
        )
        self.get_logger().info(
            "📍 map_2d поза → лёгкая подписка на /rtabmap/localization_pose (без tf2)"
        )

        # Запуск aiohttp отложен до first timer callback (rclpy init
        # уже произошёл к этому моменту).
        self._aio_started = False
        self._camera_started = False

    # --- ROS callbacks ----------------------------------------------------

    def _on_odom(self, msg: Odometry) -> None:
        self._latest_odom = msg
        # Phase 1.4: подпитка StatusAggregator для robot_status payload.
        try:
            self._status.update_velocity(
                float(msg.twist.twist.linear.x),
                float(msg.twist.twist.angular.z),
            )
        except Exception as e:  # noqa: BLE001
            self.get_logger().debug(f"status update failed: {e}")
        # AV-26: обновить счётчик «сколько секунд робот не двигался»
        # для ROBOT_STUCK detector.
        try:
            self._odom_motion_tracker.update(
                float(msg.pose.pose.position.x),
                float(msg.pose.pose.position.y),
                time.monotonic(),
            )
        except Exception as e:  # noqa: BLE001
            self.get_logger().debug(f"odom motion tracker update failed: {e}")

    def _on_scan(self, msg: LaserScan) -> None:
        """ROS subscription /scan → WS-подписчикам (Phase 1.4 v2)."""
        self.bridge.on_lidar_scan(msg)

    def _on_camera_image(self, msg: CompressedImage) -> None:
        """ROS /camera/camera/color/image_raw/compressed → WS (camera_rear).

        image_transport уже отдаёт JPEG-байты (format="bgr8; jpeg compressed"),
        поэтому перекодирование не нужно — форвардим msg.data как есть. Кадры
        шлются только сессиям, подписанным на camera_rear.
        """
        if not msg.data:
            return
        # #5785: время съёмки — комментарием в JPEG (наложение глубины берёт пару «цвет + глубина» по нему).
        self.bridge.publish_frame("camera_rear", stamp_jpeg(bytes(msg.data), stamp_seconds(msg.header.stamp)))

    def _on_ceiling_image(self, msg: CompressedImage) -> None:
        """ROS /ceiling_camera/image_raw/compressed → WS (camera_ceiling)."""
        if not msg.data:
            return
        self.bridge.publish_frame("camera_ceiling", bytes(msg.data))

    def _on_depth_image(self, msg: CompressedImage) -> None:
        """ROS /camera/camera/depth/image_rect_raw/compressedDepth → WS (camera_oak_depth).

        НЕ зеркало ``_on_ceiling_image`` — в отличие от обычного JPEG,
        ``compressedDepth`` несёт 12-байтный бинарный ``ConfigHeader``
        ПЕРЕД PNG-данными (см. ``_strip_compressed_depth_header`` докстринг
        и raw-доказательство там же). Раньше этот заголовок форвардился
        клиенту как есть → ``createImageBitmap()`` не находил PNG-сигнатуру
        в начале потока и тихо ронял промис — панель глубины оставалась
        пустой при живом топике. Отрезаем заголовок здесь.

        Второй шаг (продолжение #2138.B, 2026-09-08): голый PNG после
        отрезания заголовка — это 16-битный grayscale (миллиметры), а не
        обычная картинка. ``createImageBitmap()`` не умеет 16 бит на
        канал и молча схлопывает до 8, беря старший байт — комната
        500–5000 мм превращается в почти чёрный кадр (0x1388 → старший
        байт 0x13 = 19/255). Формально «не пустая», но для оператора та
        же жалоба. Поэтому вместо форварда голого PNG кодируем его в
        цветной JPEG (см. ``streams.depth.depth_compressed_to_jpeg`` —
        нормализация по 2/98 перцентилям + JET colormap, синий=близко/
        красный=далеко; та же логика, что уже проверена в
        ``rob_box_telegram/handlers/commands.py:_depth_compressed_to_jpeg``
        для ``/photo_depth``). Клиент не меняется: ``ingestJpeg`` уже
        декодирует по сигнатуре байт, а не по заявленному типу канала.
        """
        if not msg.data:
            return
        png = _strip_compressed_depth_header(bytes(msg.data))
        if png is None:
            self.get_logger().warning(
                "camera_oak_depth: PNG signature not found in compressedDepth "
                "payload (format=%r, len=%d) — не PNG-сжатие (RVL?), кадр пропущен",
                msg.format,
                len(msg.data),
            )
            return
        try:
            jpeg = depth_compressed_to_jpeg(png)
        except Exception as exc:  # noqa: BLE001 — best-effort, как on_map/grid_to_png
            self.get_logger().warning(
                "camera_oak_depth: depth→JPEG encode failed (%s) — кадр пропущен", exc
            )
            return
        self.bridge.publish_frame("camera_oak_depth", stamp_jpeg(jpeg, stamp_seconds(msg.header.stamp)))

    def _on_map(self, msg: OccupancyGrid) -> None:
        """ROS /rtabmap/map (или ответ get_map, #5657) → map_2d (0x1103): PNG решётки + поза робота."""
        self._map_fetcher.note_map()
        self.bridge.on_map(msg, self._map_pose())

    def _on_nav_plan(self, msg: Path) -> None:
        """ROS /plan → nav_path (0x1104), issue #3151."""
        self.bridge.on_nav_path(msg)

    def _on_localization_pose(self, msg: PoseWithCovarianceStamped) -> None:
        """Лёгкий callback /rtabmap/localization_pose (issue #2618).

        Сохраняем последний снимок ``(x, y, yaw, ts_monotonic)`` для ``_map_pose``.
        Никаких tf lookup'ов, никакого Buffer — это убивает busy-loop в покое.
        Callback дёргается только когда rtabmap реально обновляет локализацию
        (≈1 Гц на стоящем роботе; эпизодически чаще при движении/SLAM).
        """
        try:
            pose = msg.pose.pose
            pos = pose.position
            q = pose.orientation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z),
            )
            self._latest_map_pose = (
                float(pos.x),
                float(pos.y),
                float(yaw),
                time.monotonic(),
            )
        except Exception as exc:  # noqa: BLE001 — best-effort, не валим ROS-callback
            self.get_logger().debug(
                f"_on_localization_pose: malformed msg ({exc}); keep previous snapshot"
            )

    def _map_pose(self) -> Optional[tuple[float, float, float]]:
        """Поза робота на карте из последнего /rtabmap/localization_pose: (x, y, yaw).

        ``None``, если rtabmap ещё не прислал ни одной локализации (карта тогда
        не показывается — класть её «куда-нибудь» хуже, чем не класть вовсе).
        """
        snap = self._latest_map_pose
        if snap is None:
            return None
        return (snap[0], snap[1], snap[2])

    def _on_map_pose_timer(self) -> None:
        """5 Гц: лёгкий map_2d-кадр «только поза» (без PNG)."""
        self.bridge.publish_map_pose(self._map_pose())

    def _on_tts_voices(self, msg: String) -> None:
        """ROS /voice/tts/voices (TRANSIENT_LOCAL, latched) → bridge кэш.

        Источник истины для voice_list payload. Приходит ОДИН раз на старте
        (latched от tts_node) + на каждое переключение provider.
        """
        self.bridge.on_voices_message(msg)

    def _on_tts_provider_state(self, msg: String) -> None:
        """ROS /voice/tts/provider_state → bridge.active_provider/active_voice.

        SoT для активного провайдера и голоса; инвалидирует voices-кэш
        если провайдер сменился (см. design t_5b9d5d0c §128-150).
        """
        self.bridge.on_provider_state_message(msg)

    def _on_preview_result(self, msg: String) -> None:
        """ROS /avatar/preview_voice/result (String JSON) → ws_server.deliver_preview_done.

        ``done`` — финальный preview_voice_done для клиента. Чистим
        pending и шлём JSON_EVENT. В MVP supervisor никогда не публикует
        done (только error) — но контракт есть, и через этот канал
        будущие карточки добавят success-путь.
        """
        try:
            data = json.loads(msg.data) if msg.data else None
        except (TypeError, ValueError):
            return
        if not isinstance(data, dict):
            return
        request_id = data.get("request_id")
        if not isinstance(request_id, str):
            return
        # WS-серверный поток: ws_server уже зарегистрировал request_id в
        # start_preview_session → здесь просто достаём и шлём done.
        try:
            self.ws_server.deliver_preview_done(request_id)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f"preview_result deliver failed: {exc}")

    def _on_preview_audio(self, msg: String) -> None:
        """ROS /avatar/preview_voice/audio (String JSON, audio_b64) → WS audio.

        payload: ``{request_id, format, content_type, audio_b64, seq, total}``.
        audio_b64 декодируется в raw bytes и отправляется отдельным
        BINARY_FRAME после JSON_EVENT-метаданных. В MVP не используется
        (supervisor отвечает только error) — канал готов для followup.
        """
        try:
            data = json.loads(msg.data) if msg.data else None
        except (TypeError, ValueError):
            return
        if not isinstance(data, dict):
            return
        request_id = data.get("request_id")
        if not isinstance(request_id, str):
            return
        audio_format = data.get("format") or "mp3"
        content_type = data.get("content_type") or f"audio/{audio_format}"
        seq = int(data.get("seq") or 0)
        total = int(data.get("total") or 1)
        b64 = data.get("audio_b64") or ""
        try:
            import base64

            audio_bytes = base64.b64decode(b64) if b64 else b""
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f"preview_audio decode failed: {exc}")
            audio_bytes = b""
        try:
            self.ws_server.deliver_preview_audio(
                request_id=request_id,
                audio_bytes=audio_bytes,
                audio_format=str(audio_format),
                content_type=str(content_type),
                seq=seq,
                total=total,
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f"preview_audio deliver failed: {exc}")

    def _on_preview_error(self, msg: String) -> None:
        """ROS /avatar/preview_voice/error → ws_server.deliver_preview_error."""
        try:
            data = json.loads(msg.data) if msg.data else None
        except (TypeError, ValueError):
            return
        if not isinstance(data, dict):
            return
        request_id = data.get("request_id")
        reason = data.get("reason") or "preview_error"
        if not isinstance(request_id, str):
            return
        try:
            self.ws_server.deliver_preview_error(request_id, str(reason))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f"preview_error deliver failed: {exc}")

    # ── ADR-0055 / issue #1993 — обратный канал ТАРС в шлем ────────────

    def _on_headset_speech_request(self, msg: SpeechRequest) -> None:
        """Side-channel: ``SpeechRequest(sink=headset)`` → register ws (#4252).

        Владелец речи (tts_node) и quest_node оба подписаны на один и тот же
        ``/voice/speech/request``. На стороне quest_node мы берём ``speech_id``
        (он же ключ реплики в ``/avatar/tts/audio_meta`` — tts_node кладёт его
        в ``request_id``) и СРАЗУ регистрируем его → ws через
        ``ws_server.register_audio_session`` ДО прихода первого AudioData-чанка.
        Устраняет race «request ушёл, ws ещё не зарегистрирован».

        sink != "headset" → игнор (это реплика в динамики робота).
        """
        if msg.sink != HEADSET_SINK:
            return
        request_id = msg.speech_id
        if not request_id:
            self.get_logger().warning("🎧 [#4252] SpeechRequest в шлем без speech_id — звук не связать, DROP")
            return

        # Определяем целевой ws (детерминированная привязка).
        # ADR-0055 §quest_node: на Quest один оператор → активная WS-сессия
        # единственная; выбираем её (или самую свежую при >1).
        ws = self._pick_active_operator_ws()
        if ws is None:
            self.get_logger().warning(
                "🎧 [ADR-0055] avatar TTS request, но нет активной WS-сессии — "
                f"DROP (request_id={request_id[:8]})"
            )
            return

        # Регистрируем request_id → ws в ws_server (per-stream, ADR-0055 C1).
        ok = self.ws_server.register_audio_session(
            "operator_tts", request_id, ws,
        )
        if not ok:
            self.get_logger().warning(
                "🎧 [ADR-0055] register_audio_session(operator_tts) вернул False "
                f"(лимит/UNKNOWN_STREAM), request_id={request_id[:8]} — "
                "реплика ТАРС потеряется"
            )
            return

        self._current_avatar_request_id = request_id
        self._current_avatar_ws = ws
        # issue #3253 (Ш2), #4252: speech_id связывает реплику с её SpeechEvent.
        self._tars_relay.on_request(request_id, request_id)
        self.get_logger().debug(
            f"🎧 [ADR-0055] avatar TTS request зарегистрирован: "
            f"request_id={request_id[:8]}, ws={id(ws)}"
        )

    def _on_avatar_tts_audio(self, msg: AudioData) -> None:
        """ROS /avatar/tts/audio (AudioData int16 LE PCM) → ws_server.deliver_audio.

        Маршрут в шлем оператора через ``ws_server.deliver_audio(
        stream="operator_tts", request_id=current, ws=current, ...)``.
        ``ws`` достаётся из side-channel registry (см.
        ``_on_headset_speech_request``).

        ADR-0078 §4 (issue #2162 follow-up): ``sample_rate`` берётся из
        кеша ``self._avatar_request_sample_rate[request_id]`` (заполняется
        в ``_on_avatar_tts_audio_meta``). Fallback — 16000, как в ws_server
        (для обратной совместимости со старыми клиентами, которые
        sample_rate не передают).
        """
        request_id = self._current_avatar_request_id
        ws = self._current_avatar_ws
        if request_id is None or ws is None:
            # Race: первый аудио-чанк пришёл ДО side-channel сообщения.
            # В норме этого не бывает (tts_node публикует request синхронно
            # ПЕРЕД стартом синтеза, а ws-сторона подписана на оба канала
            # через один и тот же rclpy-экзекутор). На этот случай — DROP
            # + warning; supervisor увидит finished(Fail) и не будет
            # переспрашивать.
            self.get_logger().warning(
                "🎧 [ADR-0055] /avatar/tts/audio без предрегистрации "
                "(request_id/ws None) — DROP"
            )
            return
        # ADR-0078 §4: sample_rate из side-channel кеша, fallback 16000.
        cached_sample_rate = self._avatar_request_sample_rate.get(request_id, 16000)
        try:
            # ROS2 audio_common_msgs/AudioData.data — это uint8[]; rclpy при
            # маршалинге через Cyclone DDS/Zenoh отдаёт его как ``array.array``
            # (НЕ ``bytes``/``bytearray``). Прежний isinstance-guard
            # ``isinstance(msg.data, (bytes, bytearray))`` ловил ТОЛЬКО эти
            # типы, а ``array.array`` пропускал → audio_bytes = b"" → оператор
            # слышал тишину (issue #2136, ADR-0055 §quest_node).
            #
            # ``bytes(msg.data)`` корректно работает для ``array.array``,
            # ``bytes``, ``bytearray`` и любой iterable-of-int (см. образец
            # в rob_box_voice/stt_node.py:556). Fallback ``b""`` — только
            # если msg.data пустой/None (защитный default, в норме не срабатывает).
            raw_data = msg.data if msg.data is not None else b""
            audio_bytes = bytes(raw_data) if raw_data else b""
            delivered = self.ws_server.deliver_audio(
                stream="operator_tts",
                request_id=request_id,
                audio_bytes=audio_bytes,
                audio_format="pcm_s16le",
                content_type="audio/pcm",
                seq=0,
                total=0,
                sample_rate=cached_sample_rate,  # ADR-0078 §4
                ws=ws,
            )
            # issue #3253 (Ш2): первый доставленный чанк → tars_state speaking;
            # каждый чанк двигает оценку конца звука в шлеме.
            self._tars_relay.on_chunk(
                delivered, request_id, len(audio_bytes), cached_sample_rate,
            )
            # Факт доставки в WS — оставляем info-лог, чтобы было видно
            # прохождение чанка до оператора (issue #2136 DoD).
            self.get_logger().info(
                f"🎧 [ADR-0055] deliver_audio(operator_tts) ok: "
                f"{len(audio_bytes)}B, sample_rate={cached_sample_rate}, "
                f"request_id={request_id[:8]}"
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                f"🎧 [ADR-0055] deliver_audio(operator_tts) failed: {exc}"
            )

    def _pick_active_operator_ws(self) -> Optional[Any]:
        """Возвращает ws текущей активной операторской WS-сессии.

        ADR-0055 §quest_node: на Quest один оператор → активная WS-сессия
        единственная. ``ws_server.get_active_sessions() == 1`` → этот ws.
        Иначе (теоретический случай: >1 сессии) — самая свежая
        (последняя в ``ws_server._sessions`` по insertion order).
        """
        try:
            active = self.ws_server.get_active_sessions()
        except AttributeError:
            return None
        if active == 0:
            return None
        try:
            sessions = list(self.ws_server._sessions.keys())
        except AttributeError:
            return None
        if not sessions:
            return None
        if active == 1:
            # Единственная активная — берём первый ключ (insertion order).
            return self.ws_server._ws_by_session.get(sessions[0])
        # >1 активных — берём самую свежую (последнюю).
        return self.ws_server._ws_by_session.get(sessions[-1])

    def _on_tick_timer(self) -> None:
        if not self._aio_started:
            self._start_aiohttp()
            self._aio_started = True
        if not self._camera_started:
            try:
                self._camera_provider.start()
                self._camera_started = True
            except Exception as e:  # noqa: BLE001
                self.get_logger().warning(f"camera provider start failed: {e}")
        now = time.monotonic()
        self.bridge.tick_publish(now)
        # issue #2135: wake-фраза закрывается по паузе в потоке кадров, а
        # «пауза» — это отсутствие вызовов publish_quest_wake_audio. Заметить
        # её может только таймер.
        self.bridge.tick_wake_audio(now)
        # issue #2199: то же для robot_voice — без таймера паузу в потоке
        # кадров PTT никто не заметит.
        self.bridge.tick_voice_audio(now)

    def _on_watchdog_timer(self) -> None:
        # Edge-triggered: один раз на trip. Повторные тики до feed()/reset() —
        # no-op (анти-спам). Что делать с тишиной — в _on_client_silence.
        now = time.monotonic()
        if self.bridge.watchdog_consume_trip(now):
            _on_client_silence(self, now)

    def _on_battery_json(self, msg: String) -> None:
        """JSON-снапшот сенсор-борда (std_msgs/String) → battery_pct / battery_v."""
        import json as _json

        try:
            data = _json.loads(msg.data)
        except (TypeError, ValueError):
            return
        if not isinstance(data, dict):
            return
        pct, volts = parse_battery_json(data)
        if pct is None:
            pct = voltage_to_pct(volts, self._battery_v_empty, self._battery_v_full)
        self._status.update_battery(pct=pct, volts=volts)

    def _on_vesc_state(self, msg: Any) -> None:
        """VESC state → напряжение пакета (единственный живой источник)."""
        volts = getattr(getattr(msg, "state", None), "voltage_input", None)
        if volts is None:
            return
        pct = voltage_to_pct(float(volts), self._battery_v_empty, self._battery_v_full)
        self._status.update_battery(pct=pct, volts=float(volts))

    def _on_avatar_state_msg(self, msg: String) -> None:
        """ROS subscription /avatar/state → Bridge.on_avatar_state.

        Делегируем в Bridge, который:
        1) Читает строку темы кодеком rob_box_supervisor.core.state (AV-14, #5559).
        2) Обновляет cache для ``Bridge.supervisor_state()``.
        3) Broadcast STATE_UPDATE в v2-сессии (через run_coroutine_threadsafe).
        """
        self.bridge.on_avatar_state(msg)

    def _on_status_timer(self) -> None:
        """1 Hz robot_status broadcast."""
        self._status.update_wifi(read_wifi_rssi(iface=self._wifi_iface))
        self._status.set_mode(self.bridge.current_mode(time.monotonic()))
        # Видна ли служба руля и режимов (#5817): итог — в robot_status, перемена — в журнал.
        report_service_visibility(
            self._service_watch,
            self._srv_execute,
            not self.ws_server._arbiter_floor.is_silent(),
            self._status,
            self.get_logger(),
            time.monotonic(),
        )
        # Виден ли сервер стыковки (#6302): плитка «СТАНЦИЯ» по robot_status.dock_service, то же правило.
        report_dock_service(
            self.bridge.goals,
            not self.ws_server._arbiter_floor.is_silent(),
            self._status,
            self.get_logger(),
            time.monotonic(),
        )
        try:
            payload = self._status.payload()
            self.bridge.publish_frame("robot_status", payload)
        except Exception as e:  # noqa: BLE001
            self.get_logger().debug(f"status publish failed: {e}")

    def _on_alert_timer(self) -> None:
        """1 Hz robot_alert evaluation → broadcast только на изменении
        (acceptance: «60 одинаковых тиков → 1 событие»).

        Контракт (meta-quest-api.md §6 + AV-26 acceptance):
          - поднятие алёрта → ``JSON_EVENT{type:"robot_alert", active:true,
            level, code, args, ts_ms}``;
          - снятие → ``JSON_EVENT{type:"robot_alert", active:false,
            level:"info", code, args:{...}, ts_ms}`` (тот же код, чтобы
            клиент мог матчить без хранения prev state).

        ``ts_ms`` в payload — wall-clock из ROS-таймера; ``since_ms``
        у Alert'а (от evaluate_alerts) — внутреннее, для hold/hysteresis,
        в payload не идёт (приватная деталь реализации).
        """
        now_monotonic = time.monotonic()
        now_ms = int(now_monotonic * 1000)
        cmd_linear, cmd_angular = self.bridge.last_cmd_twist()
        odom_motion_value = self._odom_motion_tracker.seconds_since_last_motion(
            now_monotonic
        )

        new_alerts = evaluate_alerts(
            now_ms=now_ms,
            thresholds=self._alert_thresholds,
            battery_pct=(
                self._status.battery_pct
                if self._status.battery_pct is not None
                and self._status.battery_pct >= 0
                else None
            ),
            wifi_rssi=(
                self._status.wifi_rssi
                if self._status.wifi_rssi is not None and self._status.wifi_rssi != 0
                else None
            ),
            cmd_vel_linear=cmd_linear,
            cmd_vel_angular=cmd_angular,
            odom_motion_s=odom_motion_value,
            prev_alerts=self._active_alerts,
        )

        # Diff new_alerts vs self._active_alerts: для поднятия — broadcast
        # с active=True; для снятия — broadcast с active=False для тех, что
        # были в prev но не попали в new. Симметричный контракт упрощает
        # клиент (не нужен set-tracking).
        prev_codes = {a.code for a in self._active_alerts}
        new_codes = {a.code for a in new_alerts}
        # Поднятия.
        for alert in new_alerts:
            self._send_alert_event(alert, active=True)
        # Снятия.
        prev_by_code = {a.code: a for a in self._active_alerts}
        for code in prev_codes - new_codes:
            cleared = prev_by_code[code]
            self._send_alert_event(cleared, active=False)
        self._active_alerts = new_alerts

    def _on_avatar_command_result(self, msg: String) -> None:
        """ROS /avatar/command_result → JSON_EVENT всем WS-сессиям.

        issue #1988: супервизор (ТАРС) отвечает оператору текстом в
        /avatar/command_result (String JSON: request_id/ok/summary/tool_calls).
        Роут до конкретного шлема по request_id ("quest:<sid>:<ts>") —
        поверхность шага 05b; здесь broadcast всем активным сессиям,
        зеркало ``_send_alert_event``.
        """
        try:
            payload = json.loads(msg.data or "")
        except (json.JSONDecodeError, TypeError):
            return
        if not isinstance(payload, dict):
            return
        event = {
            "type": "avatar_command_result",
            "request_id": str(payload.get("request_id", "") or ""),
            "ok": bool(payload.get("ok")),
            "summary": str(payload.get("summary", "") or ""),
            "tool_calls": list(payload.get("tool_calls", []) or []),
            "ts_ms": int(time.time() * 1000),
        }
        try:
            self.ws_server.broadcast_json_event(event)
        except Exception as e:  # noqa: BLE001
            self.get_logger().debug(f"avatar_command_result broadcast failed: {e}")
        # issue #3253 (Ш4): имена тулов и ошибка хода -> консоль ТАРС 1.
        tars_console.relay_events(
            tars_console.turn_events(payload),
            self.ws_server.broadcast_json_event,
            self.get_logger().debug,
        )

    def _on_tars1_text(self, msg: String) -> None:
        """ROS /tars1/text → JSON_EVENT (type=tars1_text) всем WS-сессиям.

        issue #2113 (quest #2112, Captain Bridge): tts_node зеркалит
        avatar_text сюда на каждую реплику в шлем (см.
        ``tts_node._publish_tars1_text``). Контракт входа — String JSON
        ``{request_id, text, streaming, done}``. Битый JSON молча дропаем:
        это зеркало best-effort для UI-панели, не должно ронять ноду.
        Зеркало ``_on_avatar_command_result`` — тот же relay-паттерн
        (parse → broadcast_json_event).
        """
        try:
            payload = json.loads(msg.data or "")
        except (json.JSONDecodeError, TypeError):
            return
        if not isinstance(payload, dict):
            return
        event = {
            "type": "tars1_text",
            "request_id": str(payload.get("request_id", "") or ""),
            "text": str(payload.get("text", "") or ""),
            "streaming": bool(payload.get("streaming", False)),
            "done": bool(payload.get("done", False)),
            "ts_ms": int(time.time() * 1000),
        }
        try:
            self.ws_server.broadcast_json_event(event)
        except Exception as e:  # noqa: BLE001
            self.get_logger().debug(f"tars1_text broadcast failed: {e}")

    def _on_avatar_tts_audio_meta(self, msg: String) -> None:
        """ADR-0078 §4 follow-up (issue #2162): side-channel sample_rate.

        ROS /avatar/tts/audio_meta (String JSON) от tts_node. Контракт:
        ``{"request_id": str, "sample_rate": int, "ts_ms": int}``.
        Side-channel публикуется ДО каждого /avatar/tts/audio AudioData.
        Здесь кешируем ``request_id → sample_rate`` для последующего
        ``_on_avatar_tts_audio``. WS-событий не шлёт (issue #3253: раньше
        слал ``tars_state accepted`` на каждый чанк, см. комментарий ниже).
        """
        try:
            payload = json.loads(msg.data or "")
        except (json.JSONDecodeError, TypeError):
            self.get_logger().warning(
                "🎧 [ADR-0078] /avatar/tts/audio_meta: битый JSON, drop"
            )
            return
        if not isinstance(payload, dict):
            return
        request_id = str(payload.get("request_id", "") or "")
        sample_rate = payload.get("sample_rate")
        if not request_id or not isinstance(sample_rate, int):
            self.get_logger().warning(
                f"🎧 [ADR-0078] /avatar/tts/audio_meta: неполный payload "
                f"request_id={request_id!r} sample_rate={sample_rate!r}"
            )
            return
        # Кешируем sample_rate для следующего AudioData-чанка.
        self._avatar_request_sample_rate[request_id] = int(sample_rate)
        # Очистка старых записей (LRU-обрезка, чтобы не утекала память).
        if len(self._avatar_request_sample_rate) > 16:
            # Оставляем только последние 8 по insertion order (Python 3.7+).
            self._avatar_request_sample_rate = dict(
                list(self._avatar_request_sample_rate.items())[-8:]
            )
        # issue #3253 (Ш2): tars_state accepted отсюда больше НЕ шлём.
        # audio_meta публикуется ПЕРЕД КАЖДЫМ чанком, и accepted приходил
        # клиенту на каждый кусок речи: перебивал speaking (экран мигал в
        # THINKING) и щёлкал акцепт-тоном посреди фразы. accepted — только
        # от /avatar/stt/result; речь — speaking на первом чанке.

    def _on_avatar_stt_result(self, msg: String) -> None:
        """ADR-0078 §3.6 follow-up (issue #2162): stt_node wake «ТАРС».

        ROS /avatar/stt/result (String JSON) от stt_node. Контракт:
        ``{"source": str, "client_id": str, "text": str, "ts_ms": int}``.
        Это самое раннее «принято» в цикле ТАРС-в-шлем — wake-фраза
        распознана (после фильтрации wake-слов) и сейчас уйдёт в
        avatar_supervisor → AgentCore. Здесь рассылаем в WS
        ``tars_state accepted`` с текстом — клиент показывает оператору
        «ACCEPTED» и играет акцепт-тон.
        """
        try:
            payload = json.loads(msg.data or "")
        except (json.JSONDecodeError, TypeError):
            self.get_logger().warning(
                "🎧 [ADR-0078] /avatar/stt/result: битый JSON, drop"
            )
            return
        if not isinstance(payload, dict):
            return
        text = str(payload.get("text", "") or "").strip()
        if not text:
            return
        client_id = str(payload.get("client_id", "") or "")
        ts_ms_raw = payload.get("ts_ms")
        ts_ms = int(ts_ms_raw) if isinstance(ts_ms_raw, (int, float)) else int(
            time.time() * 1000
        )
        # request_id зеркалит supervisor'овский генератор: f"{client_id}:{ts_ms}"
        request_id = f"{client_id}:{ts_ms}" if client_id else ""
        event = {
            "type": "tars_state",
            "stage": "accepted",
            "request_id": request_id,
            "text": text,
            "ts_ms": ts_ms,
        }
        try:
            self.ws_server.broadcast_json_event(event)
        except Exception as e:  # noqa: BLE001
            self.get_logger().debug(f"tars_state stt accepted broadcast failed: {e}")
        # issue #3253 (Ш4): фраза оператора -> консоль ТАРС 1 (до ответа ТАРС).
        tars_console.relay_events(
            tars_console.operator_events(payload),
            self.ws_server.broadcast_json_event,
            self.get_logger().debug,
        )

    def _on_tars_panel_url(self, msg: String) -> None:
        """ROS /avatar/tars/panel_url → JSON_EVENT (type=tars_panel_url).

        issue #2113: ``tars_panel.py`` (avatar_supervisor) публикует URL
        Grafana-панели после LLM tool call ``show_metrics(query)``.
        Контракт входа — String JSON
        ``{request_id, url, status, error}``. ``status="error"`` → ``url``
        пуст — клиент обязан показать честное состояние (см.
        ``tars2_metrics_panel.ts`` ``setState("error")``), а не пустую
        панель. Битый JSON молча дропаем (тот же best-effort relay, что у
        ``_on_avatar_command_result``/``_on_tars1_text``).
        """
        try:
            payload = json.loads(msg.data or "")
        except (json.JSONDecodeError, TypeError):
            return
        if not isinstance(payload, dict):
            return
        event = {
            "type": "tars_panel_url",
            "request_id": str(payload.get("request_id", "") or ""),
            "url": str(payload.get("url", "") or ""),
            "status": str(payload.get("status", "") or ""),
            "error": str(payload.get("error", "") or ""),
            "ts_ms": int(time.time() * 1000),
        }
        try:
            self.ws_server.broadcast_json_event(event)
        except Exception as e:  # noqa: BLE001
            self.get_logger().debug(f"tars_panel_url broadcast failed: {e}")

    def _on_tars_panel_data(self, msg: String) -> None:
        """ROS /avatar/tars/panel_data → JSON_EVENT (type=tars_panel_data).

        issue #2184: ``tars_panel.py`` публикует сюда результат запроса в
        Prometheus/Loki — ряды точек, которые клиент рисует сам. Контракт
        входа — String JSON ``{request_id, status, datasource, query, note,
        summary, series, lines, available, url, error}``.

        Полезная нагрузка режется по размеру перед broadcast'ом: PromQL с
        широким селектором способен вернуть десятки рядов, а WebSocket-канал
        Quest'а общий с телеметрией (ADR-0060). Супервизор уже ограничивает
        ряды (MAX_SERIES=6), здесь — страховка от «чужого» publisher'а.
        """
        try:
            payload = json.loads(msg.data or "")
        except (json.JSONDecodeError, TypeError):
            return
        if not isinstance(payload, dict):
            return
        series = payload.get("series")
        lines = payload.get("lines")
        event = {
            "type": "tars_panel_data",
            "request_id": str(payload.get("request_id", "") or ""),
            "status": str(payload.get("status", "") or ""),
            "datasource": str(payload.get("datasource", "") or ""),
            "query": str(payload.get("query", "") or ""),
            "note": str(payload.get("note", "") or ""),
            "summary": str(payload.get("summary", "") or ""),
            "series": series[:8] if isinstance(series, list) else [],
            "lines": lines[:40] if isinstance(lines, list) else [],
            "url": str(payload.get("url", "") or ""),
            "error": str(payload.get("error", "") or ""),
            "ts_ms": int(time.time() * 1000),
        }
        try:
            self.ws_server.broadcast_json_event(event)
        except Exception as e:  # noqa: BLE001
            self.get_logger().debug(f"tars_panel_data broadcast failed: {e}")

    def _send_alert_event(self, alert: Alert, *, active: bool) -> None:
        """Сформировать JSON_EVENT для robot_alert и разослать всем сессиям."""
        payload = {
            "type": "robot_alert",
            "code": alert.code,
            "active": bool(active),
            # При снятии шлём level="info" (мета-quest-api.md §6 — явный
            # формат снятия через level). Поднятия — warn/error.
            "level": alert.level if active else "info",
            "args": dict(alert.args),
            "ts_ms": int(time.time() * 1000),
        }
        try:
            self.ws_server.broadcast_json_event(payload)
        except Exception as e:  # noqa: BLE001
            self.get_logger().debug(f"robot_alert broadcast failed: {e}")

    # --- aiohttp lifecycle ------------------------------------------------

    def _start_aiohttp(self) -> None:
        if self._aio_thread is not None:
            return

        from aiohttp import web as _aiohttp_web

        # /healthz отдаёт и связь с роботом, и стенд HIL: их читает сторож площадки (#5847, #6565).
        app = build_app(self.ws_server, robot_health=self._status.link_health, hil_health=self._hil_state.health)

        def _runner() -> None:
            self._aio_loop = asyncio.new_event_loop()
            asyncio.set_event_loop(self._aio_loop)
            # Потокобезопасная отправка BINARY_FRAME: ROS-поток шлёт кадры
            # через этот loop (иначе _schedule_send молча теряет их).
            self.ws_server.set_send_loop(self._aio_loop)
            # AV-16: тот же loop для STATE_UPDATE broadcast из
            # Bridge.on_avatar_state (см. supervisor-N-callback → ws).
            self.bridge.set_aio_send_loop(self._aio_loop)
            runner = _aiohttp_web.AppRunner(app)
            self._aio_loop.run_until_complete(runner.setup())
            # reuse_port=True — устойчивость к stale-процессам в host-network
            # (Vision Pi: при не-чистом redeploy предыдущий процесс может
            # удерживать сокет в TIME_WAIT; SO_REUSEPORT позволяет новому
            # bind'у пройти и сразу же отвечать на healthcheck. Без этого
            # рискуем повторить OSError [Errno 98] EADDRINUSE из
            # test-round-232 (см. issue #1650, t_4d530162).
            site = _aiohttp_web.TCPSite(
                runner,
                str(self.get_parameter("ws_host").value),
                int(self.get_parameter("ws_port").value),
                reuse_port=True,
            )
            self._aio_loop.run_until_complete(site.start())
            self.get_logger().info(
                f"🌐 Quest WSS server listening on "
                f"{self.get_parameter('ws_host').value}:"
                f"{self.get_parameter('ws_port').value}/quest"
            )
            try:
                self._aio_loop.run_forever()
            finally:
                self._aio_loop.run_until_complete(runner.cleanup())

        self._aio_thread = threading.Thread(
            target=_runner, name="quest-aiohttp", daemon=True
        )
        self._aio_thread.start()

    def shutdown(self) -> None:
        self._stop_event.set()
        try:
            self._camera_provider.stop()
        except Exception as e:  # noqa: BLE001
            log.debug("camera provider stop: %s", e)
        if self._aio_loop is not None and self._aio_loop.is_running():
            self._aio_loop.call_soon_threadsafe(self._aio_loop.stop)
        if self._aio_thread is not None:
            self._aio_thread.join(timeout=2.0)


def main(args: Optional[list[str]] = None) -> None:
    import rclpy

    # Строки logging сервера консоли (вход, закрытие сеанса, подписки) — в
    # журнал контейнера; без этого INFO пакета никуда не выводится (#5579).
    configure_package_logging()
    rclpy.init(args=args)
    node = QuestNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
