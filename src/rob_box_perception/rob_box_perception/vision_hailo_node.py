#!/usr/bin/env python3
"""vision_hailo_node — AI HAT+ 26 TOPS (Hailo-8) inference node (ADR-0089).

Подписывается на ROS-топики с изображениями через шов «Взгляд» (gaze.py,
ADR-0104, issue #2531), прогоняет их через pre-compiled HEF (Hailo
Executable Format) модели на NPU, публикует результат как `VisionEvent`
массив на `/vision/hailo/events`.

Архитектура (ADR-0104):
  [Camera topic] --(Gaze source)--> [Frame rgb+letterbox-info]
                                     --> [HEF loader]
                                     --> [post-process with unproject]
                                     --> /vision/hailo/events
                                     --> /perception/observations (ADR-0138)
                                     --> /perception/frames (ADR-0169 §2.1)
                                     --> /map_layer/portraits (ADR-0169 §3)
                                                       |
                                                       v
                                          [context_aggregator_node]
                                          -> PerceptionEvent.vision_events_json
                                          -> [mcp_server.py] -> LLM

Два режима работы (выбирается через launch-параметры):
  1. **real** (`hailo_enabled=True` + HEF file present): загружает HEF
     через `hailort` Python binding (требует hardware + driver + TAPPAS).
  2. **stub** (`hailo_enabled=False` или HEF missing): детерминированный
     цикл публикации с тестовыми `VisionEvent` сообщениями. Используется
     в CI (нет железа) и для smoke-теста на production до установки HEF.

Важно: stub **не претендует** на то, что он детектирует что-то реальное.
Он публикует сценарий "person detected at 1m" каждые `stub_period_sec`
секунд для тестирования downstream-pipeline.

Шов «Взгляд» (gaze.py) скрывает: выбор ROS-топика и типа сообщения,
JPEG/PNG decode, BGR→RGB. Нода НЕ подписывается на ROS-топики напрямую —
это ADR-0104 acceptance #1: единый шов источника кадра.

HEFLoader / Stub / Real / make_loader / normalize_event_dict /
filter_by_confidence — в отдельном модуле `vision_hailo_loader.py`
(без rclpy зависимости, тестируется в CI без colcon-build).

Touchpoints:
- ADR-0089 §3 (touchpoint #3) — этот файл.
- ADR-0104 (gaze.py, единый шов источника кадра).
- ADR-0110 (launch-файл vision_hailo.launch.py — выбор gaze_source).
- ROS msg: rob_box_perception_msgs/VisionEvent (deprecated, ADR-0130)
- ROS msg: rob_box_perception_msgs/Observation (ADR-0138: bbox + depth → 3D
  в optical frame камеры, честный статус глубины, без имени)
- Aggregator: context_aggregator_node.py (подписка на /vision/hailo/events)

Hardware reference: https://www.raspberrypi.com/documentation/accessories/ai-hat-plus.html
Hailo model zoo:    https://github.com/hailo-ai/hailo_model_zoo
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from rob_box_perception import camera_frame, item_portrait, night_sight, person_look_stage
from rob_box_perception.gaze import (
    DEFAULT_DEPTH_SYNC_TOLERANCE_SEC,
    GazeSourceUnavailable,
    make_source,
)
from rob_box_perception.observation_frames import (
    DEFAULT_TF_TIMEOUT_SEC,
    FrameResolver,
    Tf2Lookup,
)
from rob_box_perception.observation_geometry import (
    OBSERVATION_FIELDS,
    build_observation,
)
from rob_box_perception.ros_exit import shutdown_rclpy
from rob_box_perception.utils.heartbeat import (
    FileHeartbeat,
    default_heartbeat_path,
)
from rob_box_perception.vision_hailo_loader import (
    HEFLoader,
    VISION_EVENT_FIELDS,
    empty_frame_event,
    frame_clear,
    is_stub_event,
    make_loader,
    normalize_event_dict,
)

try:
    from rob_box_perception_msgs.msg import VisionEvent as VisionEventMsg
except ImportError:
    # Fallback для случая когда пакет ещё не собран через colcon —
    # позволяет импортировать модуль без workspace build (для тестов).
    VisionEventMsg = None

try:
    from rob_box_perception_msgs.msg import Observation as ObservationMsg
except ImportError:
    # Тот же fallback, что у VisionEvent: без colcon-сборки msg-пакета
    # публикация Observation отключается с WARN, нода не падает.
    ObservationMsg = None


# Сколько секунд ждать первый кадр от gaze source (ADR-0104, capability-
# honest). Если источник недоступен — нода либо fail-fast (когда
# hailo_enabled=True), либо деградирует с WARN и переходит в stub.
DEFAULT_FIRST_FRAME_TIMEOUT_SEC = 10.0

# Порог confidence ниже которого события НЕ публикуются.
# Этот параметр общий для всех event_type — HEF-specific tuning
# делается через `hailo_models.yaml` в Phase 2/3.
DEFAULT_CONFIDENCE_THRESHOLD = 0.5

# Сколько секунд подряд инференс, который уже работал, может не проходить,
# прежде чем процесс выйдет (issue #5365). Замер 10.12.2026: служба
# hailort_service перезапустилась под работающими узлами, оба узла звали
# мёртвый конвейер дважды в секунду, набирали 2-4 МБ/с и через 4 и 8 минут
# были убиты по OOM. Сами они вернуться не могли: HailoRT называет ошибку
# невосстановимой, а сокет службы в контейнере остаётся от прошлого её
# запуска. Новый процесс в новом контейнере подключается с нуля.
DEFAULT_INFER_FAILURE_EXIT_SEC = 20.0
#: Факт «кадр пуст» (#3780 C). Не `/vision/hailo/events`: тот идёт в контекст Личности.
FRAME_CLEAR_TOPIC = '/vision/frame_clear'

# Допустимые имена gaze source (ADR-0104, см. gaze.make_source).
KNOWN_GAZE_SOURCES = ('oak_d', 'ceiling_camera', 'stub')

#: Поля Observation.msg типа geometry_msgs/Point.
_POINT_FIELDS = ('position', 'position_base_link', 'position_map')


class VisionHailoNode(Node):
    """AI HAT+ inference node (ADR-0089 Phase 1 + ADR-0104).

    Параметры:
        hailo_enabled (bool, default False): включить реальный HEF loader.
            В CI/стенде без железа оставляем False — узел работает как
            stub и публикует детерминированные VisionEvent для
            проверки downstream-pipeline.
        hef_path (str, default ""): путь к .hef файлу. Пустой = stub.
        stub_period_sec (float, default 2.0): период stub-событий.
        confidence_threshold (float, default 0.5): фильтр confidence.
        gaze_source (str, default "oak_d"): какой адаптер «Взгляд»
            использовать (см. gaze.py — OakDSource, CeilingCameraSource,
            StubSource). ADR-0104 acceptance #1: единственный шов выбора
            источника кадра.
        output_topic (str, default "/vision/hailo/events"): куда слать.
        observation_topic (str, default "/perception/observations"): куда
            слать ``Observation`` (ADR-0138) — детекции person/face из
            реального кадра с 3D-положением по глубине OAK-D.
        depth_enabled (bool, default True): подписываться ли источнику
            ``oak_d`` на выровненную глубину + camera_info. False —
            наблюдения публикуются с ``position_status=no_depth_stream``.
        depth_sync_tolerance_sec (float, default 0.15): допуск
            |stamp_rgb − stamp_depth| при связывании кадров.
        first_frame_timeout_sec (float, default 10.0): сколько ждать
            первый кадр от real-источника перед fail-fast (capability-honest).
        publish_when_no_input (bool, default True): в stub-режиме публиковать
            stub-события, даже когда нет входящих кадров (важно для
            smoke-теста CI). В real-режиме не действует: без нового кадра
            узел не считает и не публикует ничего (ADR-0104 acceptance #5,
            #6955).
        heartbeat_path (str, default ""): путь к файлу-heartbeat живости
            (issue #2703, #2704). Пустая строка = авто
            (``/tmp/{NODE_NAME}_heartbeat``, см.
            ``utils.heartbeat.default_heartbeat_path``). Обновляется ПОСЛЕ
            каждого успешного ``infer()`` — НЕ по факту публикации события,
            иначе пустая сцена (0 детекций, infer успешен) снова читается
            healthcheck'ом как смерть ноды. В real-режиме ``infer()`` идёт
            только на новом кадре, поэтому heartbeat стареет и тогда, когда
            встала камера (#6955). Docker healthcheck
            (``healthcheck_frame.sh`` / ``healthcheck_face_frame.sh``)
            проверяет возраст этого файла вместо ``ros2 topic echo``.
        person_look_hef_path (str, default ""): модель вида людей (#7610) —
            во что каждый одет, числами, в ``/perception/people_looks``, пока
            тему слушают (``person_look_stage``). Пусто — выключено.
        infer_failure_exit_sec (float, default 20.0): инференс на реальном
            кадре уже проходил и не проходит столько секунд подряд —
            процесс выходит с кодом 1, docker поднимает контейнер заново
            (issue #5365). 0 и меньше — не выходить. Узел, у которого
            инференс не прошёл ни разу (нет HEF, устройство занято),
            не выходит: он остаётся в degraded, как и раньше.
    """

    #: Имя ROS-ноды. Переопределяется сабклассом ``vision_face_node``
    #: (ADR-0089 Phase 2, issue #2599) без дублирования __init__.
    NODE_NAME: str = 'vision_hailo'

    #: Дефолтный confidence threshold (переопределяется сабклассом).
    DEFAULT_CONFIDENCE_THRESHOLD: float = 0.5

    #: Кого ищет узел, то есть кого нет в его пустом кадре: поле ``absent``
    #: факта ``/vision/frame_clear``. Тему пишут два узла, и «нет лиц» не
    #: значит «нет людей»: человек может стоять спиной (#6955).
    ABSENT_CLASS: str = 'person'

    #: Тема, куда узел кладёт каждый обработанный кадр целиком: по ней слой
    #: карты видит, что предмета на месте нет (ADR-0169 §2.1). Пусто — не кладёт.
    FRAMES_TOPIC: str = camera_frame.TOPIC

    # Выход при потере инференса (issue #5365). Значения заданы и на уровне
    # класса: тесты собирают ноду через __new__, минуя __init__.
    infer_failure_exit_sec: float = DEFAULT_INFER_FAILURE_EXIT_SEC
    #: Инференс на реальном кадре прошёл хотя бы раз в этом процессе.
    _had_real_infer: bool = False
    #: Момент первого отказа в текущей серии (monotonic), None — серии нет.
    _failing_since: Optional[float] = None
    #: Часы и выход — подменяются в тестах.
    _monotonic = staticmethod(time.monotonic)
    _exit_process = staticmethod(os._exit)
    #: stamp кадра, на котором узел уже считал. None — кадров ещё не было.
    _last_frame_stamp: Optional[float] = None
    #: Средняя яркость этого кадра, доля белого, и действуют ли правила темноты (``night_sight``).
    _light: float = 1.0
    _night_sight: bool = False
    #: Вид людей (#7610), None — выключен.
    _looks: Optional[person_look_stage.PersonLookStage] = None

    def __init__(self) -> None:
        super().__init__(self.NODE_NAME)

        # ============ Параметры ============
        self.declare_parameter('hailo_enabled', False)
        self.declare_parameter('hef_path', '')
        self.declare_parameter('stub_period_sec', 2.0)
        self.declare_parameter('confidence_threshold', self.DEFAULT_CONFIDENCE_THRESHOLD)
        self.declare_parameter('gaze_source', 'oak_d')
        self.declare_parameter('output_topic', '/vision/hailo/events')
        # ADR-0138 (этап 1 ADR-0130): наблюдения с 3D-положением.
        self.declare_parameter('observation_topic', '/perception/observations')
        self.declare_parameter('depth_enabled', True)
        # Точка наблюдения в base_link / map через tf2 (ADR-0130 §7 этап 1).
        self.declare_parameter('tf_enabled', True)
        self.declare_parameter('tf_timeout_sec', DEFAULT_TF_TIMEOUT_SEC)
        self.declare_parameter(
            'depth_sync_tolerance_sec', DEFAULT_DEPTH_SYNC_TOLERANCE_SEC
        )
        self.declare_parameter('first_frame_timeout_sec', DEFAULT_FIRST_FRAME_TIMEOUT_SEC)
        self.declare_parameter('publish_when_no_input', True)
        # NMS IoU. Базовый YOLOv8n-нода не меняет дефолт; сабкласс
        # vision_face_node прокидывает его в make_face_loader.
        self.declare_parameter('nms_iou_threshold', 0.45)
        self.declare_parameter('person_look_hef_path', '')
        # Heartbeat живости (issue #2703, #2704). Пустая строка = авто
        # (/tmp/{NODE_NAME}_heartbeat).
        self.declare_parameter('heartbeat_path', '')
        # Выход при потере инференса (issue #5365), см. константу.
        self.declare_parameter(
            'infer_failure_exit_sec', DEFAULT_INFER_FAILURE_EXIT_SEC
        )

        self.hailo_enabled = bool(self.get_parameter('hailo_enabled').value)
        hef_path_param = str(self.get_parameter('hef_path').value).strip()
        self.hef_path = hef_path_param or None
        self.stub_period_sec = float(self.get_parameter('stub_period_sec').value)
        self.confidence_threshold = float(
            self.get_parameter('confidence_threshold').value
        )
        self.nms_iou_threshold = float(
            self.get_parameter('nms_iou_threshold').value
        )
        self.gaze_source_name = str(self.get_parameter('gaze_source').value)
        self.output_topic = str(self.get_parameter('output_topic').value)
        self.observation_topic = str(
            self.get_parameter('observation_topic').value
        )
        self.depth_enabled = bool(self.get_parameter('depth_enabled').value)
        self.tf_enabled = bool(self.get_parameter('tf_enabled').value)
        self.tf_timeout_sec = float(self.get_parameter('tf_timeout_sec').value)
        self.depth_sync_tolerance_sec = float(
            self.get_parameter('depth_sync_tolerance_sec').value
        )
        self.first_frame_timeout_sec = float(
            self.get_parameter('first_frame_timeout_sec').value
        )
        self.publish_when_no_input = bool(
            self.get_parameter('publish_when_no_input').value
        )
        heartbeat_path_param = str(
            self.get_parameter('heartbeat_path').value
        ).strip()
        self.heartbeat_path = heartbeat_path_param or default_heartbeat_path(
            self.NODE_NAME
        )
        # issue #2703/#2704: heartbeat живости, независимый от детекций.
        # Обновляется в _tick() ПОСЛЕ успешного infer() (см. beat() ниже).
        self._heartbeat = FileHeartbeat(self.heartbeat_path)
        self.infer_failure_exit_sec = float(
            self.get_parameter('infer_failure_exit_sec').value
        )

        if self.gaze_source_name not in KNOWN_GAZE_SOURCES:
            raise ValueError(
                f'gaze_source={self.gaze_source_name!r} не из списка '
                f'{KNOWN_GAZE_SOURCES!r}. '
                f'Проверьте vision_hailo.launch.py и hailo_models.yaml.'
            )

        # ============ Режим: один расчёт, не два ============
        # ADR-0104 (issue #2531 acceptance #7): _is_real_mode — единственное
        # определение реального режима. Лог и фактическое поведение должны
        # использовать одну и ту же переменную. Старый код считал mode
        # двумя разными способами и мог лгать ("mode=real" при _is_real_mode=False).
        self._is_real_mode = bool(self.hailo_enabled and self.hef_path)

        self._night_sight = night_sight.enabled(os.environ)

        # ============ HEF loader ============
        # Phase 1.5: stub vs real через make_loader (не зависит от gaze).
        # _make_loader() — точка расширения: сабкласс vision_face_node
        # переопределяет её под свой RetinaFaceLoader (ADR-0089 Phase 2).
        self._loader = self._make_loader()

        # ============ Шов «Взгляд» (ADR-0104) ============
        # Это ЕДИНСТВЕННОЕ место, где нода знает про ROS-топики и cv2-decode.
        # Все адаптеры скрыты за gaze.make_source().
        #
        # ADR-0104 acceptance #5: если real-источник не отдал кадр за
        # first_frame_timeout_sec, нода либо fail-fast (hailo_enabled=true),
        # либо явно логирует degraded-mode и переходит в stub.
        try:
            self._gaze = make_source(
                name=self.gaze_source_name,
                node=self,
                timeout_sec=self.first_frame_timeout_sec,
                depth_enabled=self.depth_enabled,
                depth_sync_tolerance_sec=self.depth_sync_tolerance_sec,
            )
        except GazeSourceUnavailable as exc:
            if self._is_real_mode:
                # В real-режиме источник обязан быть живым (ADR-0018
                # capability-honest) — fail-fast с понятным сообщением.
                self.get_logger().error(
                    f'vision_hailo: {exc}. fail-fast (real-mode обязателен, '
                    f'gaze_source={self.gaze_source_name!r}).'
                )
                raise
            # В stub-режиме — degradation с WARN, нода продолжит работу.
            self.get_logger().warning(
                f'vision_hailo: {exc}. Источник недоступен, нода продолжит '
                f'работу в stub-режиме (hailo_enabled=False).'
            )
            self._gaze = make_source(
                name='stub',
                node=self,
                timeout_sec=0.0,
            )

        # ============ Состояние кадров ============
        self._has_received_frame = False
        self._last_frame_id: Optional[str] = None

        # ============ Publishers ============
        if VisionEventMsg is not None:
            self._publisher = self.create_publisher(
                VisionEventMsg, self.output_topic, 10
            )
            # Пустой кадр — не детекция: свой топик, агрегатор не отдаст его Личности.
            self._frame_clear_pub = self.create_publisher(String, FRAME_CLEAR_TOPIC, 10)
        else:
            # Сборка пакета не завершена — не падаем, просто логируем
            # warning. Узел всё равно полезен: можно дёргать public API
            # для тестов без rclpy-serialization.
            self.get_logger().warning(
                'VisionEvent msg не найден — публикация отключена до '
                'сборки rob_box_perception_msgs через colcon.'
            )
            self._publisher = None
            self._frame_clear_pub = None

        if ObservationMsg is not None:
            self._observation_publisher = self.create_publisher(
                ObservationMsg, self.observation_topic, 10
            )
        else:
            self.get_logger().warning(
                'Observation msg не найден — публикация наблюдений '
                'отключена до сборки rob_box_perception_msgs через colcon.'
            )
            self._observation_publisher = None

        self._frame_pub = (
            self.create_publisher(String, self.FRAMES_TOPIC, 10) if self.FRAMES_TOPIC else None
        )
        #: Кто рассматривает Предметы карты и просит у модели приметы и клички (ADR-0169 §3).
        self._portraits = item_portrait.attach(self, os.environ) if self.FRAMES_TOPIC else None
        if self._is_real_mode:
            look_hef = str(self.get_parameter('person_look_hef_path').value).strip()
            self._looks = person_look_stage.attach(self, look_hef)

        # ============ base_link / map для наблюдений ============
        self._frames = self._make_frame_resolver()

        # ============ Таймер детектора ============
        # Он один: _tick сам берёт у источника самый свежий кадр и на нём
        # считает. Кадры, глубина и /tf executor не будят - ждут вопроса в
        # очередях подписок (#6925).
        timer_period = max(0.1, self.stub_period_sec / 4.0)
        self._tick_timer = self.create_timer(timer_period, self._tick)

        # ============ Degraded state (issue #2538 п.6) ============
        # Если HailoRT init падает (AttributeError / RuntimeError), нода
        # НЕ должна спамить ERROR каждые stub_period_sec/4 секунды.
        # Логируем один раз, дальше — degraded + rate-limited.
        self._degraded_logged: bool = False
        self._consecutive_failures: int = 0
        self._max_logged_failures: int = 3  # потом молчим до восстановления

        # ============ Один и тот же mode в логах и в коде ============
        # ADR-0104 acceptance #7: лог НЕ может утверждать mode=real,
        # если _is_real_mode=False. Один расчёт, одна строка.
        mode = 'real' if self._is_real_mode else 'stub'
        self.get_logger().info(
            f'Vision Hailo node started '
            f'(mode={mode}, '
            f'loader={type(self._loader).__name__}, '
            f'gaze_source={self.gaze_source_name!r} → '
            f'topic={self._gaze.topic!r}, '
            f'output_topic={self.output_topic}, '
            f'observation_topic={self.observation_topic}, '
            f'depth_enabled={self.depth_enabled}, '
            f'tf_enabled={self._frames.enabled}, '
            f'confidence_threshold={self.confidence_threshold}, '
            f'publish_when_no_input={self.publish_when_no_input}, '
            f'heartbeat_path={self.heartbeat_path!r})'
        )

    # ----------------------------------------------------------------
    # Extension point
    # ----------------------------------------------------------------

    def _make_loader(self) -> HEFLoader:
        """Создать HEF loader по параметрам ноды (точка расширения).

        Сабкласс ``vision_face_node`` переопределяет под ``make_face_loader``
        (ADR-0089 Phase 2, issue #2599).
        """
        return make_loader(
            hailo_enabled=self.hailo_enabled,
            hef_path=self.hef_path,
            stub_period_sec=self.stub_period_sec,
            nms_iou_threshold=self.nms_iou_threshold,
        )

    # ----------------------------------------------------------------
    # Lifecycle hooks
    # ----------------------------------------------------------------

    def _make_frame_resolver(self) -> FrameResolver:
        """FrameResolver на tf2 или выключенный (``tf_disabled``) — с WARN.

        ``/tf`` разбирается, только когда у буфера спрашивают позу (#6925):
        наблюдений единицы в секунду, а сообщений ``/tf`` на роботе 125.
        Спрашивать с таймаутом можно и из колбэка таймера: то, что пришло за
        время ожидания, буфер забирает из очереди сам, без executor'а.
        """
        if not self.tf_enabled:
            return FrameResolver(None)
        try:
            from rob_box_perception.utils.pull_tf import PullTfBuffer  # noqa: PLC0415

            lookup = Tf2Lookup(PullTfBuffer(self))
            return FrameResolver(lookup, timeout_sec=self.tf_timeout_sec)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                f'tf2 недоступен ({exc!r}) — наблюдения без base_link/map, '
                f'статус tf_disabled.'
            )
            return FrameResolver(None)

    def _poll_gaze(self) -> Optional[Any]:
        """Новый кадр (``gaze.Frame``) от gaze source или None — нового нет.

        Каждый кадр узел считает один раз. При пустой очереди подписки
        ``poll_latest()`` отдаёт прежний кадр, поэтому новый узнаём по stamp.
        Иначе при вставшей камере узел без конца публиковал бы человека с
        последнего кадра и оставался «живым» для healthcheck'а (#6955).

        В stub-mode кадра нет: StubSource сам не публикует события, его
        выдачу обрабатывает _tick через _loader.infer(image=None).

        Non-blocking (issue #2602): ``poll_latest()`` берёт сообщение, уже
        лежащее в очереди подписки, и ничего не ждёт. Старый вызов
        блокирующего ``frames()`` крутил ``rclpy.spin_once`` из колбэка
        таймера — это рекурсивный spin, который блокировал executor и не
        давал ``_tick`` публиковать события.
        """
        if self.gaze_source_name == 'stub':
            # StubSource отдаёт один синтетический кадр; считаем, что
            # "кадр пришёл" — для downstream-агрегатора это сигнал, что
            # узел жив (но детектор не настоящий, см. ADR-0018).
            self._has_received_frame = True
            self._last_frame_id = 'stub_frame'
            return None

        frame = self._gaze.poll_latest()
        if frame is None or frame.stamp == self._last_frame_stamp:
            return None
        self._has_received_frame = True
        self._last_frame_id = frame.frame_id
        self._last_frame_stamp = frame.stamp
        self._light = night_sight.brightness(frame.rgb)
        return frame

    def _tick(self) -> None:
        """Периодический тик: публикация VisionEvent от loader'а.

        В stub-режиме `_loader.infer(...)` сам решает, когда emit'ить
        (через `stub_period_sec`).
        В real-режиме `infer` вызывается один раз на каждый новый кадр; нет
        нового кадра — тик ничего не делает.

        Degraded-state policy (issue #2538 п.6): если `infer` падает
        каждый тик (init-failure или per-frame-failure), логируем
        первые `_max_logged_failures` ошибок и дальше — пропускаем
        молча. Сбрасываем счётчик после успешного `infer`.

        ADR-0104 (issue #2531 acceptance #5): в проде
        `publish_when_no_input=False` обязателен, иначе маскируем
        реальный источник кадра.
        """
        if self._publisher is None:
            return
        frame = self._poll_gaze()
        if self._is_real_mode:
            # Нет нового кадра — нет ни инференса, ни событий, ни heartbeat:
            # при вставшей камере контейнер станет unhealthy, а не продолжит
            # «видеть» ушедшего человека (#6955).
            if frame is None:
                return
        else:
            # Stub-mode: image=None → _loader.infer сам знает, что делать
            # (события по stub_period_sec). Кадра нет — наблюдений тоже.
            if not self.publish_when_no_input and not self._has_received_frame:
                return
            frame = None

        frame_id = self._last_frame_id or 'unknown'

        # Кадр фиксируется ОДИН раз: на нём инференс, с его stamp/глубиной
        # публикуется Observation (ADR-0130 §2.5 — время наблюдения, а не
        # публикации).
        image_for_infer = frame.rgb if frame is not None else None

        try:
            raw_events = self._loader.infer(
                frame_id=frame_id,
                image=image_for_infer,
            )
        except Exception as exc:  # noqa: BLE001
            # Real-mode failure (capability-honest, ADR-0018).
            # НЕ silent fallback на stub: нода остаётся в degraded,
            # но НЕ спамит ERROR каждую ~0.5 c (см. issue #2538 п.6).
            self._consecutive_failures += 1
            if not self._degraded_logged:
                # Первый фейл — самый информативный (traceback виден).
                self.get_logger().error(
                    f'HEF loader failed: {exc!r}. '
                    f'Кадр пропущен. Нода переходит в degraded state '
                    f'(лог повторится до {self._max_logged_failures} раз).'
                )
                self._degraded_logged = True
            elif self._consecutive_failures <= self._max_logged_failures:
                # Следующие 2 фейла — короткий лог (без traceback).
                self.get_logger().warning(
                    f'HEF loader всё ещё failing '
                    f'({self._consecutive_failures}/{self._max_logged_failures}). '
                    f'Кадр пропущен.'
                )
            # Дальше — тишина до первого успеха (см. ниже). Если инференс
            # уже работал и не возвращается — выход (issue #5365).
            self._exit_if_inference_is_lost(exc)
            return

        # Успех — сброс счётчика и degraded-флага.
        if self._consecutive_failures > 0 or self._degraded_logged:
            self.get_logger().info(
                f'HEF loader восстановился после '
                f'{self._consecutive_failures} подряд фейлов.'
            )
        self._consecutive_failures = 0
        self._degraded_logged = False
        self._failing_since = None
        # Инференс «работал» — только если через лоадер прошёл реальный
        # кадр. Успех заглушки о службе HailoRT ничего не говорит (issue #5365).
        if image_for_infer is not None:
            self._had_real_infer = True

        # issue #2703/#2704: heartbeat — ПО ФАКТУ успешного infer(), а НЕ
        # по факту публикации события. Пустая сцена (raw_events == [] или
        # все ниже confidence_threshold) — это ЗДОРОВАЯ нода, а не мёртвая.
        # Если бы heartbeat стоял ниже (после filter_by_confidence + publish
        # loop), пустая комната снова красила бы контейнер unhealthy — ровно
        # регресс issue #2703.
        self._heartbeat.beat()
        self._publish_results(raw_events, frame)

    def _publish_results(
        self, raw_events: List[Dict[str, Any]], frame: Optional[Any],
    ) -> None:
        """Всё, что узел говорит об одном кадре.

        Один stamp на кадр: по нему получатели собирают детекции кадра
        вместе — рамки в шлеме, счёт людей у лица робота (#6955).
        """
        stamp = self.get_clock().now().to_msg()
        self._publish_frame_clear(raw_events, frame, stamp)
        observations = []
        light = self._light if self._night_sight else 1.0
        for event_dict in night_sight.believed(raw_events, self.confidence_threshold, light):
            observation = self._publish_event(event_dict, frame, stamp)
            if observation is not None:
                observations.append(observation)
        camera = self._publish_frame(frame, observations)
        if frame is not None and self._looks is not None:
            self._looks.look(frame, observations)
        portraits = getattr(self, '_portraits', None)
        if frame is not None and portraits is not None:
            portraits.look(frame, observations, raw_events, camera)

    def _exit_if_inference_is_lost(self, exc: BaseException) -> None:
        """Инференс работал и не возвращается — выйти из процесса (issue #5365).

        Выход нужен, когда под работающим узлом перезапустилась служба
        ``hailort_service``: конвейер HailoRT после этого не восстановить,
        а сокет службы в контейнере остаётся от прошлого её запуска. Docker
        (``restart: unless-stopped``) поднимает контейнер заново, новый
        процесс подключается к службе с нуля.

        Узел не выходит, если инференс на реальном кадре не прошёл ни разу:
        отказ инициализации (нет HEF, устройство занято) перезапуск не
        лечит, а контейнер перезапускался бы по кругу.

        Выход — ``os._exit``, без деструкторов: штатное освобождение
        конвейера роняет службу HailoRT 4.24 (SIGSEGV), а оборванного
        клиента она переживает («Client disconnected»).
        """
        now = self._monotonic()
        if self._failing_since is None:
            self._failing_since = now
        limit = float(self.infer_failure_exit_sec)
        if limit <= 0.0 or not self._had_real_infer:
            return
        failing_for = now - self._failing_since
        if failing_for < limit:
            return
        self.get_logger().fatal(
            f'Инференс работал и не проходит уже {failing_for:.0f} с '
            f'({self._consecutive_failures} отказов подряд, последний: '
            f'{exc!r}). Выхожу с кодом 1: docker поднимет контейнер заново, '
            f'новый процесс подключится к hailort_service с нуля '
            f'(issue #5365).'
        )
        sys.stdout.flush()
        sys.stderr.flush()
        self._exit_process(1)

    def _publish_frame_clear(
        self, raw_events: List[Dict[str, Any]], frame: Optional[Any], stamp: Any,
    ) -> None:
        """Реальный пустой кадр — факт «никого нет» (#3780 C). Заглушка кадр не очищает.

        Кого именно нет, говорит ``ABSENT_CLASS``; ``stamp`` — тот же, что у
        событий этого кадра.
        """
        pub = getattr(self, '_frame_clear_pub', None)
        if frame is None or pub is None or not frame_clear(raw_events):
            return
        msg = String()
        msg.data = json.dumps(empty_frame_event(
            frame.source_name,
            absent=self.ABSENT_CLASS,
            sec=stamp.sec,
            nanosec=stamp.nanosec,
        ))
        pub.publish(msg)

    def _publish_frame(
        self, frame: Optional[Any], observations: List[Dict[str, Any]],
    ) -> Optional[Tuple[float, float, float]]:
        """Кадр целиком, и пустой тоже, — слою карты (``FRAMES_TOPIC``).

        Возвращает место камеры на карте: x, y, курс. None — неизвестно.
        """
        pub = getattr(self, '_frame_pub', None)
        if frame is None or pub is None:
            return None
        camera, camera_status = self._frames.camera_in_map(frame.frame_id, frame.stamp)
        msg = String()
        msg.data = camera_frame.payload(camera_frame.CameraFrame(
            stamp=frame.stamp,
            image_width=frame.original_w,
            camera=camera,
            camera_status=camera_status,
            detections=tuple(map(camera_frame.detection, observations)),
        ))
        pub.publish(msg)
        return camera

    # ----------------------------------------------------------------
    # Helpers
    # ----------------------------------------------------------------

    def _publish_event(
        self, event_dict: Dict[str, Any], frame: Optional[Any], stamp: Any,
    ) -> Optional[Dict[str, Any]]:
        """Опубликовать VisionEvent и, если есть кадр, Observation (ADR-0138).

        Возвращает наблюдение с точками в base_link / map (поля Observation.msg)
        или None: событие выдумано или класс не из ``OBSERVATION_CLASSES``.

        ``frame`` — ``gaze.Frame``, на котором сделана детекция. Для
        детекций из реального кадра ``VisionEvent.distance_m`` берётся из
        той же оценки, что и ``Observation`` (−1 при невалидной глубине).
        Выдуманные stub-события (ADR-0089 §2.2) не трогаются и в
        наблюдения не попадают: кадра за ними нет.

        ``stamp`` — время публикации кадра, одно на все его события.
        """
        if self._publisher is None or VisionEventMsg is None:
            return None
        observation = None
        if frame is not None and not is_stub_event(event_dict):
            observation = build_observation(
                event_dict,
                source=frame.source_name,
                image_width=frame.original_w,
                image_height=frame.original_h,
                depth_mm=frame.depth_mm,
                intrinsics=frame.intrinsics,
                depth_status=frame.depth_status,
            )
        if observation is not None:
            event_dict = dict(event_dict, distance_m=observation['distance_m'])

        msg = VisionEventMsg()
        msg.stamp = stamp
        norm = normalize_event_dict(event_dict)
        for field in VISION_EVENT_FIELDS:
            setattr(msg, field, norm[field])
        self._publisher.publish(msg)

        if observation is None:
            return None
        observation.update(self._frames.resolve(
            frame.frame_id, frame.stamp,
            observation['position'], observation['position_valid'],
        ))
        self._publish_observation(observation, frame)
        return observation

    def _publish_observation(self, observation: Dict[str, Any], frame: Any) -> None:
        """Observation-dict → msg; header = stamp и frame_id КАДРА."""
        if self._observation_publisher is None or ObservationMsg is None:
            return
        msg = ObservationMsg()
        sec = int(math.floor(frame.stamp))
        nanosec = int(round((frame.stamp - sec) * 1e9))
        if nanosec >= 1_000_000_000:
            sec, nanosec = sec + 1, nanosec - 1_000_000_000
        msg.header.stamp.sec = sec
        msg.header.stamp.nanosec = nanosec
        msg.header.frame_id = frame.frame_id
        for field in OBSERVATION_FIELDS:
            if field in _POINT_FIELDS:
                point = getattr(msg, field)
                point.x, point.y, point.z = (float(v) for v in observation[field])
            else:
                setattr(msg, field, observation[field])
        self._observation_publisher.publish(msg)

    def destroy_node(self) -> bool:
        """Остановить gaze source при destroy (важно для тестов)."""
        try:
            if self._gaze is not None:
                self._gaze.stop()
        except Exception:  # noqa: BLE001
            pass
        return super().destroy_node()


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        # Конструктор ждёт первый кадр (first_frame_timeout_sec, до 120 с): сигнал остановки в это время -
        # ExternalShutdownException из spin_once, штатный выход, а не трасса и код 1.
        node = VisionHailoNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        shutdown_rclpy(rclpy)


if __name__ == '__main__':
    main()
