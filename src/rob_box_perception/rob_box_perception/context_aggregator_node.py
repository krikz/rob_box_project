#!/usr/bin/env python3
"""
Perception Context Aggregator node.

Легковесный агрегатор данных восприятия.
Собирает данные со всех источников → публикует unified события.

Архитектура:
  [Sensors] → Context Aggregator → [PerceptionEvent] → dialog_node

НЕ думает, НЕ принимает решений - только сбор и публикация.

Подписывается на:
- /vision/hailo/events (лица и люди в кадре от vision-face/vision-hailo, VisionEvent)
- /rtabmap/localization_pose (позиция)
- /odom (одометрия; is_moving - motion_state.MotionEstimator)
- /detections (AprilTags, apriltag_msgs/AprilTagDetectionArray)
- /rtabmap/rtabmap/get_parameters (режим rtabmap; mapping_mode - rtabmap_mode)
- /rosout (system logs)
- /voice/stt/utterance (входящая речь, rob_box_dialog_msgs/Utterance)
- /voice/speech/request (ответы робота: реплики агента personality, dialog v2)
- /voice/command/intent (intent команд)
- /voice/command/feedback (feedback команд)
- /battery_state (напряжение батареи, 2 Гц; публикует battery_state_publisher того же контейнера)

Публикует:
- /perception/context_update (PerceptionEvent) - агрегированный контекст

"""

import json
import time
from typing import Dict, List, Optional

from geometry_msgs.msg import Pose, PoseWithCovarianceStamped

from nav_msgs.msg import Odometry

from rcl_interfaces.msg import Log

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from rob_box_perception.battery_state import voltage_from_battery_state
from rob_box_perception.ros_exit import shutdown_rclpy
from rob_box_perception.apriltag_view import VisibleTags
from rob_box_perception.core.robot_speech import SPEECH_REQUEST_TOPIC, robot_said
from rob_box_perception.motion_state import MotionEstimator
from rob_box_perception.rtabmap_mode import RtabmapModeProbe
from rob_box_perception.rtabmap_pose_covariance import (
    covariance_unavailable_reason,
    health_line,
)
from rob_box_perception.utils.internet_monitor import (
    InternetConnectivityMonitor,
)
from rob_box_perception.utils.node_monitor import NodeAvailabilityMonitor
from rob_box_perception.utils.time_provider import TimeAwarenessProvider
from rob_box_perception.vision_hailo_loader import (
    VISION_EVENT_FIELDS,
    is_stub_event,
)
from rob_box_perception.vision_window import first_and_freshest_per_object

from rob_box_dialog_msgs.msg import SpeechRequest, Utterance
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

# Custom messages
try:
    from rob_box_perception_msgs.msg import PerceptionEvent
except ImportError:
    PerceptionEvent = None  # Fallback if not built yet

# ADR-0089 Phase 1: VisionEvent msg is optional — node stays buildable
# without it (mirrors the PerceptionEvent fallback above). When missing,
# we skip subscribing to /vision/hailo/events and the structured
# vision_events_json stays empty.
try:
    from rob_box_perception_msgs.msg import VisionEvent
except ImportError:
    VisionEvent = None  # Fallback if not built yet

# Issue #4352: теги публикует apriltag_node (контейнер oak-d) в /detections. Без apriltag_msgs в образе
# подписки нет, и это честно уходит в health_issues, а не тихо становится «тегов нет».
try:
    from apriltag_msgs.msg import AprilTagDetectionArray
except ImportError:
    AprilTagDetectionArray = None

try:
    from rcl_interfaces.srv import GetParameters
except ImportError:
    GetParameters = None

#: Топик тегов: apriltag_node remap ('detections', '/detections') в oakd_with_apriltag.launch.py.
APRILTAG_TOPIC = '/detections'
#: Сервис параметров ноды rtabmap.
RTABMAP_PARAMS_SERVICE = '/rtabmap/rtabmap/get_parameters'
#: Как часто спрашивать режим rtabmap, секунды.
RTABMAP_MODE_POLL_S = 5.0


class ContextAggregatorNode(Node):
    """Агрегатор контекста восприятия (MPC lite)."""

    def __init__(self):
        """Инициализировать агрегатор контекста восприятия."""
        super().__init__('context_aggregator')

        # ============ Параметры ============
        # Hz - частота публикации событий
        self.declare_parameter('publish_rate', 2.0)
        self.declare_parameter('memory_window', 60)  # секунды
        # Часовой пояс для времени
        self.declare_parameter('timezone', 'Europe/Moscow')

        self.publish_rate = self.get_parameter('publish_rate').value
        self.memory_window = self.get_parameter('memory_window').value
        self.timezone = self.get_parameter('timezone').value

        # ============ Текущее состояние (кэш) ============
        # Issue #2826: rtabmap публикует PoseWithCovarianceStamped;
        # current_pose хранит нормализованный geometry_msgs/Pose
        # (берётся из msg.pose.pose в on_robot_pose), чтобы PerceptionEvent.pose
        # оставался типом Pose.
        self.current_pose: Optional[Pose] = None
        # #5161: вердикт ковариации последней позы. None - позы ещё не было,
        # строка health не пишется (нет позы - не «ковариация недоступна»).
        self._pose_covariance_reason: Optional[str] = None
        self.current_odom: Optional[Odometry] = None
        self.motion = MotionEstimator()
        self.current_sensors: Dict = {}
        self.tags = VisibleTags()

        # ============ ADR-0089 Phase 1: AI HAT+ events ============
        # Кольцевой буфер последних VisionEvent. Окна = memory_window (сек).
        # Публикуется как vision_events_json в PerceptionEvent.
        # При отсутствии VisionEvent.msg — буфер остаётся пустым (fallback).
        self._hailo_events: List[Dict] = []

        # Здоровье системы
        self.recent_errors: List[Dict] = []
        self.recent_warnings: List[Dict] = []

        # Короткая память (для memory_summary) - РАЗДЕЛЕНО ПО ТИПАМ
        self.recent_events: List[Dict] = []  # Все события (для совместимости)
        self.speech_events: List[Dict] = []  # Речь пользователя
        self.robot_response_events: List[Dict] = []  # Ответы робота
        self.robot_thought_events: List[Dict] = []  # Внутренние мысли робота
        self.vision_events: List[Dict] = []  # Визуальные события
        self.system_events: List[Dict] = []  # Ошибки, battery, warnings

        # ============ Мониторинг компоненты ============

        # Node availability monitor
        self.node_monitor = NodeAvailabilityMonitor(self)

        # Internet connectivity monitor
        self.internet_monitor = InternetConnectivityMonitor(
            self, check_interval=30.0
        )

        # Time awareness provider (using timezone parameter)
        self.time_provider = TimeAwarenessProvider(timezone=self.timezone)

        self.get_logger().info('✅ Monitoring components initialized')
        self.get_logger().info(f'   Timezone: {self.timezone}')

        # ============ Подписки ============

        # Issue #4352: /perception/vision_context больше не слушаем - издателя у него нет (замер
        # 04.11.2026: Publisher count 0). Что в кадре, говорит /vision/hailo/events ниже.

        # Pose
        # Issue #2826: rtabmap публикует ``/rtabmap/localization_pose`` как
        # ``geometry_msgs/PoseWithCovarianceStamped``. До фикса подписка была
        # на ``PoseStamped`` — DDS не сматчивал publisher/subscriber, и
        # ``/perception/context_update`` оставался без позы. Внутри callback
        # нормализуем до ``geometry_msgs/Pose`` (``msg.pose.pose``).
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/rtabmap/localization_pose',
            self.on_robot_pose,
            10
        )

        # Odometry
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.on_odometry,
            10
        )

        # Sensors (ESP32)
        # self.sensor_hub_sub = self.create_subscription(
        #     DeviceSnapshot,
        #     '/device/snapshot',
        #     self.on_device_snapshot,
        #     10
        # )

        # Батарея - из /battery_state (2 Гц), а не из потока ros2_control
        # /dynamic_joint_states: там 50 сообщений в секунду, и их разбор в Python
        # стоил узлу около 9 % ядра Main Pi ради одного числа (#5301).
        self.battery_sub = self.create_subscription(
            BatteryState,
            '/battery_state',
            self.on_battery_state,
            10
        )

        # AprilTags (issue #4352: подписка была закомментирована, apriltag_ids всегда []).
        self.apriltag_sub = None
        if AprilTagDetectionArray is not None:
            self.apriltag_sub = self.create_subscription(
                AprilTagDetectionArray, APRILTAG_TOPIC, self.on_apriltags, 10
            )

        # Режим rtabmap (issue #4352): спрашиваем параметр Mem/IncrementalMemory у самой ноды.
        client, make_request = None, None
        if GetParameters is not None:
            client = self.create_client(GetParameters, RTABMAP_PARAMS_SERVICE)
            make_request = GetParameters.Request
        self.rtabmap = RtabmapModeProbe(
            client, make_request, time.time, self.get_logger()
        )
        self._rtabmap_timer = self.create_timer(
            RTABMAP_MODE_POLL_S, self.rtabmap.poll
        )

        # System logs (/rosout)
        self.rosout_sub = self.create_subscription(
            Log,
            '/rosout',
            self.on_rosout,
            10
        )

        # STT (входящая речь пользователя)
        self.stt_sub = self.create_subscription(
            Utterance,
            '/voice/stt/utterance',
            self.on_user_speech,
            10
        )

        # Ответы робота (issue #3911). dialog_engine=v2: реплика агента personality = SpeechRequest в
        # /voice/speech/request (у v2 нет топика «ответа», только запрос речи и события её жизни).
        self.speech_request_sub = self.create_subscription(
            SpeechRequest,
            SPEECH_REQUEST_TOPIC,
            self.on_robot_response,
            10
        )

        # Command intents (от CommandNode - распознанные команды)
        self.command_intent_sub = self.create_subscription(
            String,
            '/voice/command/intent',
            self.on_command_intent,
            10
        )

        # Command feedback (от CommandNode - результаты выполнения)
        self.command_feedback_sub = self.create_subscription(
            String,
            '/voice/command/feedback',
            self.on_command_feedback,
            10
        )

        # ============ ADR-0089 Phase 1: AI HAT+ VisionEvent ============
        # Подписка на структурированные события лиц/объектов от
        # vision_hailo_node. Подаёт vision_events_json в PerceptionEvent.
        if VisionEvent is not None:
            self._hailo_events_sub = self.create_subscription(
                VisionEvent,
                '/vision/hailo/events',
                self.on_hailo_vision_event,
                10
            )
            self.get_logger().info(
                '👁️  Hailo VisionEvent subscribed (/vision/hailo/events)'
            )
        else:
            self._hailo_events_sub = None
            self.get_logger().warning(
                '⚠️  VisionEvent msg не найден — /vision/hailo/events '
                'подписка отключена (ADR-0089 Phase 1 deferred)'
            )

        # ============ Публикации ============

        if PerceptionEvent:
            self.event_pub = self.create_publisher(
                PerceptionEvent,
                '/perception/context_update',
                10
            )
        else:
            self.get_logger().warning(
                '⚠️  PerceptionEvent message не найден! Соберите пакет.'
            )
            self.event_pub = None

        # ============ Таймер публикации событий ============
        timer_period = 1.0 / self.publish_rate
        self.publish_timer = self.create_timer(
            timer_period, self.publish_event
        )

        self.get_logger().info('📊 Context Aggregator запущен')
        self.get_logger().info(f'   Частота событий: {self.publish_rate} Hz')
        self.get_logger().info(f'   Окно памяти: {self.memory_window} сек')

    # ============================================================
    # Callbacks - Сбор данных
    # ============================================================

    def on_hailo_vision_event(self, msg) -> None:
        """Callback VisionEvent от vision_hailo_node (ADR-0089 Phase 1).

        Сериализует ROS-msg в dict и кладёт в кольцевой буфер
        `_hailo_events` (окно = `memory_window` секунд), БЕЗ фильтрации —
        буфер хранит всё, что реально пришло с `/vision/hailo/events`,
        включая stub-события (полезно для отладки самого топика). Фильтр
        `is_stub_event` применяется позже, в `publish_event()`, ровно в
        точке, где буфер превращается в `PerceptionEvent.vision_events_json`
        — то есть в контекст Личности.

        Контракт полей — VisionEvent.msg (см. rob_box_perception_msgs).
        `stamp` обрабатывается отдельно от цикла по VISION_EVENT_FIELDS
        (он не входит в tuple — это вложенная sub-msg-структура).
        """
        event_dict = {
            'stamp': {
                'sec': int(msg.stamp.sec),
                'nanosec': int(msg.stamp.nanosec),
            },
            **{
                field: getattr(msg, field)
                for field in VISION_EVENT_FIELDS
            },
        }
        self._hailo_events.append({'time': time.time(), 'event': event_dict})
        self._prune_hailo_events()

    def _prune_hailo_events(self) -> None:
        """Выбросить VisionEvent старше memory_window секунд.

        Зовётся и при приходе события, и при публикации: когда объект уходит
        из кадра, новых событий нет, и без чистки в publish_event() старые
        детекции жили бы в контексте Личности вечно.
        """
        cutoff = time.time() - self.memory_window
        self._hailo_events = [
            e for e in self._hailo_events if e['time'] > cutoff
        ]

    def on_robot_pose(self, msg: PoseWithCovarianceStamped):
        """Обновление позиции (issue #2826).

        rtabmap публикует ``/rtabmap/localization_pose`` как
        ``PoseWithCovarianceStamped``. До фикса подписка была на
        ``PoseStamped``, DDS не сматчивал publisher/subscriber, и
        ``/perception/context_update`` оставался без позы. Берём
        ``msg.pose.pose`` (``geometry_msgs/Pose``), а не всю обёртку —
        так ``current_pose`` остаётся совместимым с ``PerceptionEvent.pose``
        (``geometry_msgs/Pose`` в rob_box_perception_msgs/msg/PerceptionEvent.msg).
        """
        self.current_pose = msg.pose.pose
        # #5161: единица и 9999 - не измеренная дисперсия. Вердикт, не лог:
        # лог на каждый колбэк повторил бы спам rtabmap (~1 Гц).
        self._pose_covariance_reason = covariance_unavailable_reason(
            msg.pose.covariance
        )
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self.get_logger().debug(f'📍 Pose: ({x:.2f}, {y:.2f})')

    def on_odometry(self, msg: Odometry):
        """Обновление одометрии: скорость идёт в окно MotionEstimator (issue #4352)."""
        self.current_odom = msg
        twist = msg.twist.twist
        self.motion.add(
            time.time(), twist.linear.x, twist.linear.y, twist.angular.z
        )

    def on_device_snapshot(self, msg):
        """Обновление сенсоров ESP32."""
        self.current_sensors = {
            'battery': msg.battery_voltage,
            'temperature': msg.temperature
        }

    def on_apriltags(self, msg):
        """Кадр детектора AprilTag; в память - только при смене набора видимых меток."""
        ids = [det.id for det in msg.detections]
        if self.tags.see(ids, time.time()):
            self.add_to_memory(
                'apriltag', f'Обнаружены маркеры: {sorted(set(ids))}'
            )

    def on_rosout(self, msg: Log):
        """Мониторинг системных логов."""
        # Собираем ERROR и WARN
        if msg.level >= 40:  # ERROR или FATAL
            error_info = {
                'time': time.time(),
                'node': msg.name,
                'message': msg.msg
            }
            self.recent_errors.append(error_info)
            if len(self.recent_errors) > 10:
                self.recent_errors.pop(0)
            self.get_logger().debug(
                f'⚠️  [{msg.name}] ERROR: {msg.msg[:50]}...'
            )

        elif msg.level == 30:  # WARN
            warn_info = {
                'time': time.time(),
                'node': msg.name,
                'message': msg.msg
            }
            self.recent_warnings.append(warn_info)
            if len(self.recent_warnings) > 5:
                self.recent_warnings.pop(0)

    def on_battery_state(self, msg: BatteryState):
        """Напряжение батареи из ``/battery_state`` (#4001, #5301); «нет данных» прошлое не стирает."""
        volts = voltage_from_battery_state(msg.present, msg.voltage)
        if volts is not None:
            self.current_sensors['battery'] = volts

    def on_user_speech(self, msg: Utterance):
        """Получена речь пользователя (STT, ``Utterance`` - ADR-0150 PR-2)."""
        text = msg.text.strip()
        if text:
            # Команды движения (вперед, назад, налево, направо, стой)
            # НЕ добавляем в память. Они обрабатываются CommandNode и не
            # нужны для диалога.
            movement_keywords = [
                'вперед', 'вперёд', 'назад', 'влево', 'вправо',
                'налево', 'направо', 'поверни', 'повернись',
                'разверн', 'двигайся', 'иди', 'поезжай', 'езжай',
                'стой', 'стоп', 'остановись', 'останови',
            ]

            lowered = text.lower()
            is_movement_command = any(
                keyword in lowered for keyword in movement_keywords
            )

            if is_movement_command:
                self.get_logger().debug(
                    f'🎮 Команда движения (пропускаем): "{text}"'
                )
                # НЕ добавляем в память, НЕ транслируем в рефлексию
                return

            self.get_logger().info(f'👤 Пользователь: "{text}"')
            self.add_to_memory('user_speech', text, important=True)

    def on_robot_response(self, msg):
        """Ответ робота: ``SpeechRequest`` агента personality (dialog v2)."""
        text = robot_said(msg)
        if text:
            self.get_logger().info(f'🤖 Робот: "{text[:50]}..."')
            self.add_to_memory('robot_response', text, important=True)

    def on_command_intent(self, msg: String):
        """Получен intent команды (от CommandNode)."""
        # Формат: "navigate:0.85" или "stop:1.0"
        parts = msg.data.split(':')
        if len(parts) == 2:
            intent, confidence = parts
            self.get_logger().debug(f'🎮 Команда: {intent} (conf={confidence})')
            # Добавляем в системные события (не важные для диалога)
            self.add_to_memory(
                'command', f'Команда: {intent}', important=False
            )

    def on_command_feedback(self, msg: String):
        """Получен feedback от команды (от CommandNode)."""
        feedback = msg.data.strip()
        if feedback:
            self.get_logger().debug(f'✅ Feedback: "{feedback}"')
            # Добавляем как robot_response для истории диалога
            self.add_to_memory('robot_response', feedback, important=False)

    # ============================================================
    # Память событий
    # ============================================================

    def add_to_memory(
        self, event_type: str, content: str, important: bool = False
    ):
        """Добавить событие в память (с разделением по типам)."""
        event = {
            'time': time.time(),
            'type': event_type,
            'content': content,
            'important': important
        }

        # Добавляем в общую память
        self.recent_events.append(event)

        # Добавляем в типизированные очереди
        if event_type == 'user_speech':
            self.speech_events.append(event)
        elif event_type == 'robot_response':
            self.robot_response_events.append(event)
        elif event_type == 'robot_thought':
            self.robot_thought_events.append(event)
        elif event_type in ['vision', 'apriltag']:
            self.vision_events.append(event)
        elif event_type in ['error', 'warning', 'battery', 'system']:
            self.system_events.append(event)

        # Очистка старых событий
        cutoff = time.time() - self.memory_window
        self.recent_events = [
            e for e in self.recent_events if e['time'] > cutoff
        ]
        self.speech_events = [
            e for e in self.speech_events if e['time'] > cutoff
        ]
        self.robot_response_events = [
            e for e in self.robot_response_events if e['time'] > cutoff
        ]
        self.robot_thought_events = [
            e for e in self.robot_thought_events if e['time'] > cutoff
        ]
        self.vision_events = [
            e for e in self.vision_events if e['time'] > cutoff
        ]
        self.system_events = [
            e for e in self.system_events if e['time'] > cutoff
        ]

    def get_memory_summary(self) -> str:
        """Получить краткое резюме памяти."""
        if not self.recent_events:
            return 'Недавних событий нет'

        # Последние 5 событий
        recent = self.recent_events[-5:]
        lines = []
        for event in recent:
            age = time.time() - event['time']
            emoji = '❗' if event.get('important') else '•'
            lines.append(
                f"{emoji} [{age:.0f}s] {event['type']}: {event['content']}"
            )

        return '\n'.join(lines)

    # ============================================================
    # Публикация агрегированного события
    # ============================================================

    def publish_event(self):
        """Публикация PerceptionEvent с агрегированным контекстом."""
        if not self.event_pub:
            return

        # Проверка здоровья
        health_status, health_issues = self.check_system_health()

        # Создаём событие
        event = PerceptionEvent()
        event.stamp = self.get_clock().now().to_msg()

        now = time.time()
        # vision_context не заполняется (issue #4352): его источник /perception/vision_context мёртв.
        # Что в кадре, строит из vision_events_json perception_projection в rob_box_mcp_tools.

        # ============ ADR-0089 Phase 1: AI HAT+ structured events ============
        # Публикуем VisionEvent окна в JSON - первое и самое свежее событие
        # каждого объекта (см. ниже, issue #5727). vision_event_count - длина этого списка:
        # cache hint для downstream-консьюмеров (mcp_server.py), которые
        # могут пропустить парсинг если ничего не изменилось.
        #
        # Приватность (ADR-0089 §2.2, issue #2532): PerceptionEvent — это
        # граница, за которой начинается контекст Личности. StubHEFLoader
        # публикует выдуманное "person, conf 0.92, 1 м" в /vision/hailo/events
        # (см. vision_hailo_loader.StubHEFLoader) — этот сырой топик им и
        # остаётся для отладки пайплайна. Но в PerceptionEvent, откуда
        # perception_projection читает vision_event_count/vision_events_json
        # для LLM-контекста, выдумка попадать не должна вообще — иначе
        # Личность расскажет про несуществующего человека рядом. Отсекаем
        # здесь, единственным способом — is_stub_event (маркер из #2583),
        # НЕ самодельным сравнением строк (см. docstring is_stub_event).
        self._prune_hailo_events()
        # В сообщение идёт не всё окно, а первое и самое свежее событие каждого объекта
        # (issue #5727): 367 детекций одного человека за минуту - это 161 КБ дважды в секунду
        # каждому подписчику, а проекция Личности по такому списку та же (vision_window).
        hailo_payload = first_and_freshest_per_object([
            item['event'] for item in self._hailo_events
            if not is_stub_event(item['event'])
        ])
        event.vision_event_count = len(hailo_payload)
        event.vision_events_json = json.dumps(
            hailo_payload, ensure_ascii=False
        )

        # Pose
        # Issue #2826: current_pose хранит нормализованный geometry_msgs/Pose
        # (берём ``msg.pose.pose`` в on_robot_pose). До фикса тут было
        # ``event.pose = self.current_pose.pose``, потому что current_pose
        # был PoseStamped; теперь current_pose сразу Pose, и лишний .pose не нужен.
        if self.current_pose:
            event.pose = self.current_pose

        # Velocity & Moving (issue #4352): среднее окна скорости, а не последний шумный сэмпл.
        if self.current_odom:
            event.velocity = self.current_odom.twist.twist
        # None (одометрии за окно нет) уходит в health_issues, см. check_system_health.
        event.is_moving = bool(self.motion.is_moving(now))

        # Sensors
        event.battery_voltage = self.current_sensors.get('battery', 0.0)
        event.temperature = self.current_sensors.get('temperature', 0.0)

        # AprilTags
        event.apriltag_ids = self.tags.visible(now)

        # System health
        event.system_health_status = health_status
        event.health_issues = health_issues

        # ============ НОВЫЕ ПОЛЯ: Мониторинг ============

        # Time context
        time_context = self.time_provider.get_current_time_context()
        event.current_time_human = time_context['human_readable']
        event.time_period = time_context['period']
        event.time_context_json = json.dumps(time_context, ensure_ascii=False)

        # Internet connectivity
        event.internet_available = (
            self.internet_monitor.get_status()['is_online']
        )

        # Node availability
        node_summary = self.node_monitor.get_status_summary()
        event.active_nodes = node_summary['active_list']
        event.failed_nodes = node_summary['failed_list']
        event.missing_nodes = node_summary['missing_list']

        # Equipment summary (placeholder for Stage 2)
        event.equipment_summary_json = '{}'

        # Mapping mode (issue #4352): последний свежий ответ rtabmap, иначе честное 'unknown'.
        event.mapping_mode = self.rtabmap.mode(now)

        # Memory
        event.memory_summary = self.get_memory_summary()

        # Публикуем
        self.event_pub.publish(event)
        self.get_logger().debug(
            f'📤 Event: health={health_status}, moving={event.is_moving}'
        )

    def check_system_health(self) -> tuple[str, List[str]]:
        """Проверка здоровья системы."""
        issues = []

        # Проверка ошибок
        recent_error_count = sum(
            1 for e in self.recent_errors if time.time() - e['time'] < 30
        )
        if recent_error_count >= 5:
            issues.append(f'Много ошибок: {recent_error_count} за 30 сек')

        # Проверка батареи
        battery = self.current_sensors.get('battery', 100.0)
        if battery > 0 and battery < 32.0:  # CRITICAL for 36V 10S
            issues.append(
                f'КРИТИЧЕСКАЯ БАТАРЕЯ: {battery:.1f}V - СРОЧНО НА ЗАРЯДКУ!'
            )
        elif battery > 0 and battery < 34.0:  # LOW for 36V 10S
            issues.append(f'Низкая батарея: {battery:.1f}V')

        # Проверка нод (добавлено)
        node_summary = self.node_monitor.get_status_summary()
        if node_summary['failed']:
            failed_nodes = ', '.join(node_summary['failed_list'])
            issues.append(f'Упавшие ноды: {failed_nodes}')
        if node_summary['missing'] > 2:
            issues.append(f"Отсутствуют {node_summary['missing']} нод")

        # Issue #4352: нет данных - это проблема, а не «стоим» и не «тегов нет».
        if self.motion.is_moving(time.time()) is None:
            issues.append('Одометрия: нет данных, движение неизвестно')
        if self.apriltag_sub is None:
            issues.append('AprilTag: нет apriltag_msgs, метки не видны')
        # #5161: None не добавляется. Ветки нет: CC check_system_health уже на пределе.
        issues.extend(health_line(self._pose_covariance_reason))

        # Проверка интернета (добавлено)
        if not self.internet_monitor.get_status()['is_online']:
            issues.append('Нет интернета')

        # Определяем статус
        if len(issues) == 0:
            status = 'HEALTHY'
        elif len(issues) <= 2:
            status = 'DEGRADED'
        else:
            status = 'UNHEALTHY'

        return status, issues


def main(args=None):
    """Запустить ноду агрегатора контекста."""
    rclpy.init(args=args)
    node = ContextAggregatorNode()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)


if __name__ == '__main__':
    main()
