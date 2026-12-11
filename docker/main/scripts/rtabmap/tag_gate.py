#!/usr/bin/env python3
"""tag_gate — метка в кадре не плодит узлы карты, пока робот стоит (#5404).

В режиме съёмки rtabmap выбрасывает узел, если робот с прошлого узла сдвинулся меньше порога
(``RGBD/LinearUpdate``, ``RGBD/AngularUpdate``), — но только когда в кадре не было метки: узел с меткой остаётся
всегда (``corelib/src/Rtabmap.cpp``, условие ``landmarksDetected.empty()``; параметра на это нет). Робот, стоящий
в виду метки AprilTag, добавлял в карту узел каждую секунду. Живой робот 10.12.2026: 223 узла за 243 с, шаг между
соседними 2 мм; боевая карта от 04.11 — 773 узла из одной точки. Карта пухнет от стоянок (19 КБ на узел), а
оптимизация графа дорожает.

Заслонка стоит между детектором меток и rtabmap. В режиме съёмки она пропускает обнаружения метки окнами: окно
открывается, когда метку видно впервые за съёмку и когда робот ушёл от места прошлого окна на порог узла. Стоящий
робот получает одно окно — один-два узла с меткой, — дальше rtabmap выбрасывает узлы стоянки сам. На ходу окна
идут подряд, и метка ложится в узлы так же часто, как сами узлы.

В localization заслонка пропускает всё: узлы в базу там не пишутся, а метка правит позу и стоя.

Чего заслонка не знает — пропускает, как до неё: режим узла неизвестен, одометрия не приходит. Без одометрии
узел rtabmap кадры не обрабатывает вовсе, так что узлов от этого не прибавится.

Почему окно, а не одно сообщение. rtabmap держит последнее обнаружение каждой метки до ближайшего обновления
(``CoreWrapper::apriltagAsyncCallback``), одного сообщения хватило бы. Но для каждого он ищет кадр метки в TF на
момент снимка, и одно сообщение с неудачным поиском оставило бы узел без метки. Окно короче периода обновления
узла (1 с): за стоянку — один узел с меткой, редко два.

``TagGate`` — расчёт без ROS, его проверяет pytest. ``Relay`` — обвязка в узле сторожа позы
(``pose_keeper.py``, контейнер rtabmap): своего узла и своей сессии zenoh заслонке не нужно (#5301, #5242).
Режим и пороги узла rtabmap она спрашивает у него самого раз в две секунды (``get_parameters``): сервис
``set_mode_mapping`` выставляет ``Mem/IncrementalMemory``, и другого признака съёмки снаружи нет. Одометрию
слушает только во время съёмки — в localization подписки нет вовсе.
"""

from __future__ import annotations

import math
import time
from typing import Callable, Dict, List, Optional, Sequence, Tuple

#: Сколько секунд после открытия окна обнаружения метки идут в rtabmap. Меньше периода обновления узла
#: (``Rtabmap/DetectionRate`` = 1 Гц): окно почти всегда попадает в одно обновление. На роботе детектор даёт
#: 4.5 сообщения в секунду (замер 11.12.2026) — в окне два-три.
WINDOW_S = 0.5
#: Одометрия старше этого — её нет, и заслонка пропускает всё: без одометрии узел rtabmap кадры не обрабатывает,
#: узлов от этого не прибавится. Узел одометрии шлёт позу 10 раз в секунду, но срок — не «чуть больше периода»:
#: цикл узла сторожа изредка пропускает пробуждение и стоит до конца шага ожидания, а после него обнаружение
#: метки обрабатывается раньше накопившейся одометрии. Со сроком в одну секунду такое обнаружение уходило в
#: rtabmap и давало лишний узел (песочница, 11.12.2026: два узла за 100 с стоянки).
POSE_FRESH_S = 5.0
#: Пороги узла, пока сам узел их не назвал: умолчания rtabmap для RGBD/LinearUpdate и RGBD/AngularUpdate.
DEFAULT_LINEAR_M = 0.1
DEFAULT_ANGULAR_RAD = 0.1

#: Параметры узла rtabmap, которые читает обвязка: режим и два порога узла.
MODE_PARAMETER = "Mem/IncrementalMemory"
LINEAR_PARAMETER = "RGBD/LinearUpdate"
ANGULAR_PARAMETER = "RGBD/AngularUpdate"
#: Как часто спрашивать узел о режиме. Пока ответ не пришёл, после включения съёмки метки идут как раньше:
#: две секунды — один-два лишних узла на всю съёмку.
MODE_POLL_S = 2.0
#: Сколько ждать ответа узла, прежде чем считать режим неизвестным.
MODE_ANSWER_S = 5.0
#: Раз в столько секунд съёмки — строка в журнал: сколько обнаружений пришло и сколько ушло в rtabmap.
REPORT_S = 60.0

Pose = Tuple[float, float, float]


def mode_from_parameter(text: Optional[str]) -> Optional[bool]:
    """``Mem/IncrementalMemory`` узла rtabmap: ``true`` — съёмка. Что-то иное — режим неизвестен."""
    value = (text or "").strip().lower()
    if value == "true":
        return True
    if value == "false":
        return False
    return None


def step_from_parameter(text: Optional[str], default: float) -> float:
    """Порог узла из параметра-строки. Не число или меньше нуля — умолчание rtabmap.

    Ноль — законное значение: узел тогда не выбрасывает ничего, и заслонка пропускает всё.
    """
    try:
        value = float((text or "").strip())
    except ValueError:
        return default
    if not math.isfinite(value) or value < 0.0:
        return default
    return value


def turn_between(first_rad: float, second_rad: float) -> float:
    """Кратчайший угол между курсами, рад, без знака."""
    delta = second_rad - first_rad
    return abs(math.atan2(math.sin(delta), math.cos(delta)))


class TagGate:
    """Пускать ли обнаружение метки в rtabmap. Один объект на узел сторожа."""

    def __init__(self, window_s: float = WINDOW_S, pose_fresh_s: float = POSE_FRESH_S) -> None:
        self._window_s = window_s
        self._pose_fresh_s = pose_fresh_s
        self._mapping: Optional[bool] = None
        self._linear_m = DEFAULT_LINEAR_M
        self._angular_rad = DEFAULT_ANGULAR_RAD
        self._pose: Optional[Pose] = None
        self._pose_at = 0.0
        #: Метка → где и когда открылось её последнее окно.
        self._opened: Dict[int, Tuple[Pose, float]] = {}
        #: Счётчики для журнала: обнаружений пришло, пропущено, окон открыто.
        self.seen = 0
        self.passed = 0
        self.windows = 0

    @property
    def mapping(self) -> Optional[bool]:
        return self._mapping

    def set_mode(self, mapping: Optional[bool]) -> bool:
        """Режим узла rtabmap. ``True`` — узел его сменил: об этом стоит сказать в журнале.

        Вне съёмки окна забываются: следующая съёмка начинается с чистого листа, и метка, у которой робот
        простоял прошлую, снова даст узел.
        """
        changed = mapping is not self._mapping
        self._mapping = mapping
        if mapping is not True:
            self._opened.clear()
        return changed

    @property
    def linear_m(self) -> float:
        return self._linear_m

    @property
    def angular_rad(self) -> float:
        return self._angular_rad

    def set_steps(self, linear_m: float, angular_rad: float) -> None:
        """Пороги узла: насколько робот должен уйти или повернуться, чтобы rtabmap оставил новый узел."""
        self._linear_m = linear_m
        self._angular_rad = angular_rad

    def on_pose(self, x: float, y: float, yaw_rad: float, now: float) -> None:
        """Поза робота по одометрии — той же, по которой узел меряет сдвиг между узлами карты."""
        if not all(math.isfinite(value) for value in (x, y, yaw_rad)):
            return
        self._pose = (x, y, yaw_rad)
        self._pose_at = now

    def forget_pose(self) -> None:
        """Одометрию перестали слушать: прежняя поза ничего не говорит о нынешней."""
        self._pose = None

    def _moved(self, spot: Pose, pose: Pose) -> bool:
        return (
            math.hypot(pose[0] - spot[0], pose[1] - spot[1]) >= self._linear_m
            or turn_between(spot[2], pose[2]) >= self._angular_rad
        )

    def allow(self, tag_id: int, now: float) -> bool:
        """Пропустить ли это обнаружение метки ``tag_id`` в rtabmap."""
        self.seen += 1
        if self._decide(tag_id, now):
            self.passed += 1
            return True
        return False

    def _decide(self, tag_id: int, now: float) -> bool:
        if self._mapping is not True:
            return True
        if self._pose is None or now - self._pose_at > self._pose_fresh_s:
            return True
        opened = self._opened.get(tag_id)
        if opened is None or self._moved(opened[0], self._pose):
            self._opened[tag_id] = (self._pose, now)
            self.windows += 1
            return True
        return now - opened[1] <= self._window_s

    def take_counts(self) -> Tuple[int, int, int]:
        """Счётчики с прошлого вызова: (пришло, пропущено, окон) — и обнулить."""
        counts = (self.seen, self.passed, self.windows)
        self.seen = self.passed = self.windows = 0
        return counts


def parameter_text(value: object) -> str:
    """Значение параметра ROS строкой. Параметры rtabmap — строки; bool и число приняты на случай другой сборки."""
    kind = getattr(value, "type", 0)
    if kind == 1:
        return "true" if getattr(value, "bool_value", False) else "false"
    if kind == 2:
        return str(getattr(value, "integer_value", ""))
    if kind == 3:
        return str(getattr(value, "double_value", ""))
    return str(getattr(value, "string_value", ""))


def yaw_of(orientation: object) -> float:
    """Курс из кватерниона сообщения, рад."""
    x, y, z, w = (float(getattr(orientation, name)) for name in ("x", "y", "z", "w"))
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def ros_types() -> Tuple[type, type, type]:
    """Типы сообщений обвязки: (обнаружения меток, одометрия, запрос параметров). Нет в образе — ImportError."""
    from apriltag_msgs.msg import AprilTagDetectionArray
    from nav_msgs.msg import Odometry
    from rcl_interfaces.srv import GetParameters

    return AprilTagDetectionArray, Odometry, GetParameters


class Relay:
    """Обвязка заслонки в узле сторожа: метки → заслонка → rtabmap, режим и пороги — опросом узла rtabmap.

    ``tick`` зовёт цикл узла между шагами ожидания: опрос режима, срок ответа и строка в журнал живут там,
    таймеров ROS нет (в симе таймер срабатывает сразу, когда часы узла прыгают на время ``/clock``).
    """

    def __init__(
        self,
        node: object,
        tags_in: str,
        tags_out: str,
        odom_topic: str,
        rtabmap_node: str,
        log: Callable[[str], None],
        types: Optional[Tuple[type, type, type]] = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._node = node
        self._log = log
        self._clock = clock
        self._array_type, self._odometry_type, parameters_type = types or ros_types()
        self._request_type = parameters_type.Request
        self._odom_topic = odom_topic
        self._odom_subscription: Optional[object] = None
        self.gate = TagGate()
        self._publisher = node.create_publisher(self._array_type, tags_out, 5)
        node.create_subscription(self._array_type, tags_in, self._on_tags, 10)
        self._client = node.create_client(parameters_type, rtabmap_node.rstrip("/") + "/get_parameters")
        self._pending: Optional[object] = None
        self._asked_at = 0.0
        self._next_poll = 0.0
        self._next_report: Optional[float] = None
        log(
            f"заслонка меток: {tags_in} → {tags_out}; режим узла {rtabmap_node} спрашиваю раз в {MODE_POLL_S:.0f} с, "
            f"окно {WINDOW_S} с"
        )

    def _on_tags(self, message: object) -> None:
        now = self._clock()
        detections: Sequence[object] = message.detections
        kept: List[object] = [detection for detection in detections if self.gate.allow(int(detection.id), now)]
        if not kept:
            return
        if len(kept) == len(detections):
            self._publisher.publish(message)
            return
        partial = self._array_type()
        partial.header = message.header
        partial.detections = kept
        self._publisher.publish(partial)

    def _on_odom(self, message: object) -> None:
        pose = message.pose.pose
        self.gate.on_pose(float(pose.position.x), float(pose.position.y), yaw_of(pose.orientation), self._clock())

    def _set_mode(self, mapping: Optional[bool], now: float) -> None:
        if not self.gate.set_mode(mapping):
            return
        if mapping is True:
            # Одометрию слушаем только во время съёмки: в localization заслонка её не читает.
            self._odom_subscription = self._node.create_subscription(
                self._odometry_type, self._odom_topic, self._on_odom, 5
            )
            self._next_report = now + REPORT_S
            self.gate.take_counts()
            self._log(
                f"заслонка меток: узел снимает карту — метка идёт в rtabmap окнами по {WINDOW_S} с, "
                f"новое окно через {self.gate.linear_m:.2f} м или {self.gate.angular_rad:.2f} рад пути"
            )
            return
        if self._odom_subscription is not None:
            self._report(now)
            self._node.destroy_subscription(self._odom_subscription)
            self._odom_subscription = None
            self.gate.forget_pose()
        self._next_report = None
        self._log(
            "заслонка меток: узел в localization — метки идут в rtabmap все"
            if mapping is False
            else "заслонка меток: режим узла неизвестен — метки идут в rtabmap все"
        )

    def _report(self, now: float) -> None:
        seen, passed, windows = self.gate.take_counts()
        self._next_report = now + REPORT_S
        if seen:
            self._log(
                f"заслонка меток: за съёмку с прошлой строки пришло {seen} обнаружений, в rtabmap ушло {passed}, окон {windows}"
            )

    def _take_answer(self, future: object, now: float) -> None:
        try:
            values = list(future.result().values)
        except Exception as error:  # noqa: BLE001 — узел мог исчезнуть посреди вызова: режим неизвестен
            self._log(f"заслонка меток: узел не ответил на запрос параметров ({error})")
            self._set_mode(None, now)
            return
        if len(values) != 3:
            self._set_mode(None, now)
            return
        self.gate.set_steps(
            step_from_parameter(parameter_text(values[1]), DEFAULT_LINEAR_M),
            step_from_parameter(parameter_text(values[2]), DEFAULT_ANGULAR_RAD),
        )
        self._set_mode(mode_from_parameter(parameter_text(values[0])), now)

    def tick(self, now: Optional[float] = None) -> None:
        """Шаг обвязки: забрать ответ узла, спросить снова, написать строку съёмки."""
        now = self._clock() if now is None else now
        if self._pending is not None:
            if self._pending.done():
                future, self._pending = self._pending, None
                self._take_answer(future, now)
            elif now - self._asked_at > MODE_ANSWER_S:
                self._client.remove_pending_request(self._pending)
                self._pending = None
                self._set_mode(None, now)
        if self._pending is None and now >= self._next_poll:
            self._next_poll = now + MODE_POLL_S
            if self._client.service_is_ready():
                request = self._request_type()
                request.names = [MODE_PARAMETER, LINEAR_PARAMETER, ANGULAR_PARAMETER]
                self._pending = self._client.call_async(request)
                self._asked_at = now
            else:
                self._set_mode(None, now)
        if self._next_report is not None and now >= self._next_report:
            self._report(now)
