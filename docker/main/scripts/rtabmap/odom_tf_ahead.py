#!/usr/bin/env python3
"""odom_tf_ahead — поправка лидарной одометрии ``icp_odom → odom`` со штампом «сейчас + δ» (#6302, Lyrical).

Цепочка TF робота: ``map →(rtabmap) icp_odom →(поправка) odom →(колёса) base_footprint``. Поправку считает
``icp_odometry`` (rtabmap_ros, режим ``guess_frame_id``) и сам шлёт её со штампом скана: 10 раз в секунду и с
отставанием одометрии — на роботе 0,07–0,64 с (#5315). Nav2 1.1 (Humble) при экстраполяции брал последнюю известную
поправку. Nav2 1.5 (Lyrical) переводит путь и цель из ``map`` в ``odom`` на штамп позы робота и **ждёт** звено до
``transform_tolerance``: в симе Lyrical контур управления шёл 4,7 Гц вместо 20 (ожидание TF 60–121 мс на запрос,
медиана 81; доска KEK, Штурман 22:42Z/23:10Z 19.12.2026). Параметра «штамп вперёд» у одометрии rtabmap нет
(``OdometryROS``, rtabmap_ros 0a9e48f5e), поэтому поправку шлёт этот узел:

* ``icp_odometry`` своё звено не шлёт (``publish_tf_odom:=false`` в команде сервиса): издатель звена один,
  выборки в буфере TF не смешиваются;
* поправка считается как в ``OdometryROS``: ``поза base в icp_odom`` (сообщение ``/odom``) × обратная
  ``odom → base_footprint`` (поза колёс) на штамп того же сообщения. Позу колёс узел берёт из
  ``/diff_drive_controller/odom`` — та же поза, что звено в ``/tf``, но без разбора всего дерева (≈120 сообщений
  в секунду на роботе); между выборками — как ``tf2``: перенос линейно, поворот по дуге, без экстраполяции.
  Темы колёс и ``/odom`` читаются отводом (``OdometryTap``): сообщения не будят исполнитель, такт забирает накопленное;
* последняя поправка уходит ``--rate`` раз в секунду со штампом ``now + --ahead`` по часам узла (в симе — время
  ``/clock``). Возраст значения — отставание одометрии + δ, как «последняя известная» у Humble, и Nav2 не ждёт;
* мёртвую одометрию узел не маскирует: ``/odom`` старше ``--stale`` или пустая поза (одометрия потерялась,
  ``publish_null_when_lost``) — узел молчит, звено стареет, Nav2 видит отказ, как и без узла;
* скачок часов назад (сброс сима) — состояние и буфер TF сбрасываются.

Обязательный процесс контейнера ``rtabmap``: имя процесса (``comm``) — ``odom_tf_ahead``, его ждут
``process_guard`` в ``start_rtabmap.sh`` и healthcheck сервиса (#5255): без узла нет звена, без звена нет навигации.

Использование::

    odom_tf_ahead.py run [--odom-topic /odom] [--guess-frame odom] [--wheel-odom-topic /diff_drive_controller/odom] \
                         [--ahead 0.1] [--rate 20] [--stale 1.0] \
                         [--ros-args ...]
    odom_tf_ahead.py selftest     # код 0, если узел может стартовать (rclpy, tf2_ros, nav_msgs есть)
    odom_tf_ahead.py probe [--seconds 10]   # проба на плате (только чтение): частота и штамп звена, отставание /odom

На плате проба идёт через ``ros_tool.sh`` (клиент роутера, без следа в узлах платы)::

    docker exec rtabmap /ros_scripts/ros_tool.sh -t 25 python3 /scripts/odom_tf_ahead.py probe --seconds 15
"""

from __future__ import annotations

import argparse
import bisect
import math
import signal
import sys
import time
from dataclasses import dataclass
from typing import Callable, List, Optional, Sequence, Tuple

#: Имя процесса для ``process_guard`` и ``pgrep -x``: ``comm`` ядро обрезает до 15 символов.
PROCESS_NAME = "odom_tf_ahead"

DEFAULT_ODOM_TOPIC = "/odom"
DEFAULT_GUESS_FRAME = "odom"
#: Колёсная одометрия diff_drive: та же поза, что звено ``odom → base_footprint`` в ``/tf`` (как у ``pose_keeper``).
DEFAULT_WHEEL_ODOM_TOPIC = "/diff_drive_controller/odom"
DEFAULT_AHEAD_S = 0.10
DEFAULT_RATE_HZ = 20.0
DEFAULT_STALE_S = 1.0
#: Очередь отвода колёсной одометрии: 50 Гц × 1 с — запас на паузу процесса; такт забирает её каждые 50 мс.
WHEEL_TAP_DEPTH = 50
#: Пороги доли старых сообщений /odom в пробе, мс: 300 — признак «упёрся» контроллера (#6411), 1000 — ``--stale``.
ODOMETRY_LAG_THRESHOLDS_MS = (300, 1000)
#: Ковариация, которой ``OdometryROS`` помечает пустую позу потерявшейся одометрии (``BAD_COVARIANCE``).
LOST_COVARIANCE = 9999.0
#: Скачок часов узла назад больше этого — сброс состояния (сброс сима). Меньший — дрожание часов, не сброс.
CLOCK_JUMP_BACK_S = 0.5

NANO = 1_000_000_000


def say(text: str) -> None:
    print(f"[{PROCESS_NAME}] {text}", file=sys.stderr, flush=True)


@dataclass(frozen=True)
class Transform:
    """Жёсткое преобразование: перенос и единичный кватернион (x, y, z, w)."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0
    qw: float = 1.0

    def quaternion_norm(self) -> float:
        return math.sqrt(self.qx * self.qx + self.qy * self.qy + self.qz * self.qz + self.qw * self.qw)


def _rotate(t: Transform, vx: float, vy: float, vz: float) -> Tuple[float, float, float]:
    """Повернуть вектор кватернионом ``t`` (v' = q v q*)."""
    # t = 2 q_vec × v; v' = v + w t + q_vec × t
    tx = 2.0 * (t.qy * vz - t.qz * vy)
    ty = 2.0 * (t.qz * vx - t.qx * vz)
    tz = 2.0 * (t.qx * vy - t.qy * vx)
    return (
        vx + t.qw * tx + (t.qy * tz - t.qz * ty),
        vy + t.qw * ty + (t.qz * tx - t.qx * tz),
        vz + t.qw * tz + (t.qx * ty - t.qy * tx),
    )


def compose(outer: Transform, inner: Transform) -> Transform:
    """``outer * inner``: сначала ``inner``, потом ``outer`` (как ``tf2::Transform``)."""
    rx, ry, rz = _rotate(outer, inner.x, inner.y, inner.z)
    return Transform(
        outer.x + rx,
        outer.y + ry,
        outer.z + rz,
        outer.qw * inner.qx + outer.qx * inner.qw + outer.qy * inner.qz - outer.qz * inner.qy,
        outer.qw * inner.qy - outer.qx * inner.qz + outer.qy * inner.qw + outer.qz * inner.qx,
        outer.qw * inner.qz + outer.qx * inner.qy - outer.qy * inner.qx + outer.qz * inner.qw,
        outer.qw * inner.qw - outer.qx * inner.qx - outer.qy * inner.qy - outer.qz * inner.qz,
    )


def inverse(t: Transform) -> Transform:
    conjugate = Transform(0.0, 0.0, 0.0, -t.qx, -t.qy, -t.qz, t.qw)
    rx, ry, rz = _rotate(conjugate, t.x, t.y, t.z)
    return Transform(-rx, -ry, -rz, -t.qx, -t.qy, -t.qz, t.qw)


def normalized(t: Transform) -> Transform:
    norm = t.quaternion_norm()
    return Transform(t.x, t.y, t.z, t.qx / norm, t.qy / norm, t.qz / norm, t.qw / norm)


def correction(odometry_pose: Transform, wheel_pose: Transform) -> Transform:
    """Поправка ``icp_odom → odom``: поза ``base`` в ``icp_odom`` × обратная ``odom → base`` (``OdometryROS``)."""
    return normalized(compose(odometry_pose, inverse(wheel_pose)))


def is_lost(pose: Transform, covariance_xx: float) -> bool:
    """Пустая поза потерявшейся одометрии: ``OdometryROS`` шлёт нулевой кватернион с ковариацией 9999."""
    return covariance_xx >= LOST_COVARIANCE or pose.quaternion_norm() < 0.5


@dataclass
class Odometry:
    """Сообщение лидарной одометрии, которому ещё не нашли позу колёс."""

    stamp_ns: int
    parent: str  # кадр одометрии, у нас icp_odom
    base: str  # кадр корпуса, у нас base_footprint
    pose: Transform


def slerp(a: Transform, b: Transform, share: float) -> Transform:
    """Поза между ``a`` и ``b``: перенос — линейно, поворот — по дуге (как ``tf2`` между двумя выборками)."""
    dot = a.qx * b.qx + a.qy * b.qy + a.qz * b.qz + a.qw * b.qw
    bx, by, bz, bw = (b.qx, b.qy, b.qz, b.qw) if dot >= 0.0 else (-b.qx, -b.qy, -b.qz, -b.qw)
    dot = abs(dot)
    if dot > 0.9995:
        weight_a, weight_b = 1.0 - share, share
    else:
        angle = math.acos(min(1.0, dot))
        weight_a = math.sin((1.0 - share) * angle) / math.sin(angle)
        weight_b = math.sin(share * angle) / math.sin(angle)
    return normalized(Transform(
        a.x + (b.x - a.x) * share,
        a.y + (b.y - a.y) * share,
        a.z + (b.z - a.z) * share,
        weight_a * a.qx + weight_b * bx,
        weight_a * a.qy + weight_b * by,
        weight_a * a.qz + weight_b * bz,
        weight_a * a.qw + weight_b * bw,
    ))


class WheelTrack:
    """Позы колёс ``guess → base`` по штампам — то, что узлу нужно от колёсной одометрии, без буфера ``tf2``.

    Узлу нужна одна пара — ``odom → base_footprint``. Раньше он держал ``TransformListener`` на весь ``/tf``: на роботе
    это ≈120 сообщений в секунду от шести издателей, и узел ел 19 % ядра Main Pi (4.1 второго захода, 20.12.2026).
    На стенде ПК с той же нагрузкой дорого оказалось само число сообщений через исполнитель rclpy, а не буфер ``tf2``:
    ``/tf`` со своим фильтром вместо ``tf2`` — те же 23–29 %, тема ``/diff_drive_controller/odom`` (50 Гц) — 17 %.
    Поэтому выборки идут из темы колёсной одометрии; ``/tf`` с фильтром остаётся запасным путём.
    Поиск — как у ``tf2`` для одного звена: между двумя ближайшими выборками (перенос линейно, поворот по дуге), без
    экстраполяции: штамп вне диапазона — ``None``, как ``ExtrapolationException``.
    """

    def __init__(self, guess_frame: str, cache_s: float = 10.0) -> None:
        self.guess_frame = guess_frame.lstrip("/")
        self.cache_ns = int(cache_s * NANO)
        self.stamps: dict = {}  # кадр корпуса → [штампы]
        self.poses: dict = {}  # кадр корпуса → [Transform]

    def add(self, parent: str, child: str, stamp_ns: int, pose: Transform) -> None:
        if parent.lstrip("/") != self.guess_frame:
            return
        child = child.lstrip("/")
        stamps = self.stamps.setdefault(child, [])
        poses = self.poses.setdefault(child, [])
        if stamps and stamp_ns <= stamps[-1]:
            if stamp_ns == stamps[-1]:
                poses[-1] = pose  # то же звено ещё раз — последнее слово за последним
                return
            index = bisect.bisect_left(stamps, stamp_ns)
            if index < len(stamps) and stamps[index] == stamp_ns:
                poses[index] = pose
                return
            stamps.insert(index, stamp_ns)
            poses.insert(index, pose)
        else:
            stamps.append(stamp_ns)
            poses.append(pose)
        old = bisect.bisect_left(stamps, stamps[-1] - self.cache_ns)
        if old:
            del stamps[:old]
            del poses[:old]

    def clear(self) -> None:
        self.stamps.clear()
        self.poses.clear()

    def lookup(self, target: str, source: str, stamp_ns: int) -> Optional[Transform]:
        if target.lstrip("/") != self.guess_frame:
            return None
        stamps = self.stamps.get(source.lstrip("/"))
        if not stamps or stamp_ns < stamps[0] or stamp_ns > stamps[-1]:
            return None
        poses = self.poses[source.lstrip("/")]
        index = bisect.bisect_left(stamps, stamp_ns)
        if stamps[index] == stamp_ns:
            return poses[index]
        before, after = index - 1, index
        share = (stamp_ns - stamps[before]) / (stamps[after] - stamps[before])
        return slerp(poses[before], poses[after], share)


#: Поиск позы колёс ``guess → base`` на штамп; ``None`` — TF на этот штамп ещё нет.
WheelLookup = Callable[[str, str, int], Optional[Transform]]


class Relay:
    """Состояние узла без ROS: последняя поправка и решение, слать ли её сейчас.

    ``on_odometry`` — пришло сообщение ``/odom``; ``tick(now_ns)`` — пора слать: вернуть (кадры, штамп, поправку)
    или ``None``. Позу колёс на штамп сообщения ищет ``lookup`` (TF узла): если TF колёс ещё не дошёл до штампа скана,
    сообщение ждёт следующего такта, пока не станет старше ``stale_ns``.
    """

    def __init__(
        self,
        guess_frame: str,
        lookup: WheelLookup,
        ahead_s: float = DEFAULT_AHEAD_S,
        stale_s: float = DEFAULT_STALE_S,
        log: Callable[[str], None] = say,
    ) -> None:
        if ahead_s <= 0.0 or stale_s <= 0.0:
            raise ValueError("ahead и stale должны быть больше нуля")
        self.guess_frame = guess_frame
        self.lookup = lookup
        self.ahead_ns = int(round(ahead_s * NANO))
        self.stale_ns = int(round(stale_s * NANO))
        self.log = log
        self.pending: Optional[Odometry] = None
        self.frames: Optional[Tuple[str, str]] = None  # (icp_odom, odom)
        self.value: Optional[Transform] = None
        self.source_ns = 0  # штамп сообщения /odom, из которого посчитана value
        self.last_now_ns: Optional[int] = None
        self.silent_reason: Optional[str] = "поправки ещё не было"
        self.sent = 0

    def reset(self, reason: str) -> None:
        self.pending = None
        self.value = None
        self.source_ns = 0
        self._silence(reason)

    def _silence(self, reason: str) -> None:
        if self.silent_reason is None:
            self.log(f"молчу: {reason}")
        self.silent_reason = reason

    def on_odometry(self, stamp_ns: int, parent: str, base: str, pose: Transform, covariance_xx: float) -> None:
        if not parent or not base:
            return
        if is_lost(pose, covariance_xx):
            # Потерявшаяся одометрия: звено не обновляем и не держим — иначе Nav2 видел бы свежий TF без одометрии.
            self.reset("одометрия потерялась (пустая поза)")
            return
        if self.value is not None and stamp_ns <= self.source_ns:
            return  # повтор или запоздавшее сообщение
        self.pending = Odometry(stamp_ns, parent, base, normalized(pose))

    def _resolve(self, now_ns: int) -> None:
        pending = self.pending
        if pending is None:
            return
        wheel = self.lookup(self.guess_frame, pending.base, pending.stamp_ns)
        if wheel is None:
            if now_ns - pending.stamp_ns > self.stale_ns:
                self.pending = None  # TF колёс на этот штамп так и не пришёл
            return
        self.pending = None
        self.frames = (pending.parent, self.guess_frame)
        self.value = correction(pending.pose, wheel)
        self.source_ns = pending.stamp_ns

    def tick(self, now_ns: int) -> Optional[Tuple[Tuple[str, str], int, Transform]]:
        if now_ns <= 0:
            return None  # часы сима ещё не пошли
        if self.last_now_ns is not None and now_ns < self.last_now_ns - int(CLOCK_JUMP_BACK_S * NANO):
            self.reset(f"часы ушли назад на {(self.last_now_ns - now_ns) / NANO:.2f} с")
        self.last_now_ns = now_ns
        self._resolve(now_ns)
        if self.value is None or self.frames is None:
            return None
        age_ns = now_ns - self.source_ns
        if age_ns > self.stale_ns:
            self._silence(f"новой одометрии нет {age_ns / NANO:.2f} с")
            return None
        if self.silent_reason is not None:
            self.log(f"шлю {self.frames[0]} → {self.frames[1]} со штампом «сейчас + {self.ahead_ns / NANO:.2f} с»")
            self.silent_reason = None
        self.sent += 1
        return self.frames, now_ns + self.ahead_ns, self.value


class OdometryTap:
    """Отвод темы: подписка, которую исполнитель не ждёт; ``drain()`` забирает накопленные сообщения по порядку.

    Тот же приём, что у заслонки меток (``tag_gate.ros_tf``, стенд 15.12.2026: 23 % ядра на один обход исполнителя
    при 150 сообщениях в секунду). Колёсная одометрия приходит 50 раз в секунду, а нужна узлу раз в такт (20 Гц):
    обычная подписка будила цикл на каждое сообщение — узел ел 12,7 % ядра Main Pi в покое (4.1 набора №8, 22.12).
    """

    def __init__(self, node: object, message_type: type, topic: str, qos: object) -> None:
        from rclpy.callback_groups import CallbackGroup

        class Unspun(CallbackGroup):
            """Группа, которую исполнитель не исполняет: её подписку он не кладёт в набор ожидания."""

            def can_execute(self, entity: object) -> bool:
                return False

            def beginning_execution(self, entity: object) -> bool:
                return False

            def ending_execution(self, entity: object) -> None:
                return None

        self._type = message_type
        self._subscription = node.create_subscription(
            message_type, topic, lambda _message: None, qos, callback_group=Unspun()
        )

    def drain(self, limit: int = 200) -> List[object]:
        messages: List[object] = []
        handle = self._subscription.handle
        with handle:
            for _ in range(limit):
                taken = handle.take_message(self._type, False)
                if taken is None:
                    break
                messages.append(taken[0])
        return messages


def set_process_name(name: str = PROCESS_NAME) -> None:
    """Имя процесса для ``process_guard``/``pgrep -x``: у узла на Python ``comm`` иначе ``python3``."""
    try:
        with open("/proc/self/comm", "w", encoding="utf-8") as handle:
            handle.write(name)
    except OSError:
        pass  # не Linux — имя неважно


def run_node(arguments: argparse.Namespace, ros_arguments: Sequence[str]) -> int:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry as OdometryMessage
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from tf2_msgs.msg import TFMessage
    from tf2_ros import TransformBroadcaster

    # Сигналы ловим сами, как pose_keeper: с rmw_zenoh обработчик rclpy закрывает сессию, а spin из ожидания не
    # выходит (робот, 09.12.2026). Ожидание идёт шагами одного такта, флаг остановки проверяется между ними.
    stopping: List[int] = []
    rclpy.init(args=list(ros_arguments), signal_handler_options=SignalHandlerOptions.NO)
    for number in (signal.SIGTERM, signal.SIGINT):
        signal.signal(number, lambda signum, _frame: stopping.append(signum))
    node = Node(PROCESS_NAME)
    track = WheelTrack(arguments.guess_frame, cache_s=max(10.0, 4 * arguments.stale))
    broadcaster = TransformBroadcaster(node)

    # Позу колёс узел берёт из колёсной одометрии, а не из всего /tf: по /tf на роботе ≈120 сообщений в секунду от
    # шести издателей, и каждое проходит через исполнитель rclpy (см. WheelTrack). Пустой --wheel-odom-topic —
    # запасной путь: те же звенья из /tf со своим фильтром.
    wheel_tap: Optional["OdometryTap"] = None
    if arguments.wheel_odom_topic:

        def on_wheel_odometry(message: OdometryMessage) -> None:
            stamp, p, q = message.header.stamp, message.pose.pose.position, message.pose.pose.orientation
            track.add(message.header.frame_id, message.child_frame_id, stamp.sec * NANO + stamp.nanosec,
                      Transform(p.x, p.y, p.z, q.x, q.y, q.z, q.w))

        # Отвод, а не подписка: 50 Гц колёсной одометрии не будят исполнитель, такт сам забирает накопленное.
        wheel_tap = OdometryTap(node, OdometryMessage, arguments.wheel_odom_topic, QoSProfile(depth=WHEEL_TAP_DEPTH))
    else:

        def on_tf(message: TFMessage) -> None:
            for item in message.transforms:
                if item.header.frame_id.lstrip("/") != track.guess_frame:
                    continue
                stamp, t, r = item.header.stamp, item.transform.translation, item.transform.rotation
                track.add(item.header.frame_id, item.child_frame_id, stamp.sec * NANO + stamp.nanosec,
                          Transform(t.x, t.y, t.z, r.x, r.y, r.z, r.w))

        node.create_subscription(TFMessage, "/tf", on_tf, QoSProfile(depth=100))
    relay = Relay(arguments.guess_frame, track.lookup, arguments.ahead, arguments.stale)

    def on_odometry(message: OdometryMessage) -> None:
        p, q = message.pose.pose.position, message.pose.pose.orientation
        relay.on_odometry(
            Time.from_msg(message.header.stamp).nanoseconds,
            message.header.frame_id,
            message.child_frame_id,
            Transform(p.x, p.y, p.z, q.x, q.y, q.z, q.w),
            message.pose.covariance[0],
        )

    # /odom (10 Гц) — тоже отводом: поправку узел всё равно считает на такте (``Relay._resolve``), будить цикл на
    # каждое сообщение незачем. Бенч на Main 22.12 (только приём, 30 с): обе темы подпиской — 9,4–9,7 % ядра,
    # колёса отводом — 4,6–4,8 %, обе отводом — 3,5–4,1 %; сообщений столько же (1500 колёс, 301 /odom).
    odom_tap = OdometryTap(node, OdometryMessage, arguments.odom_topic, QoSProfile(depth=10))
    say(
        f"поправка из {arguments.odom_topic} и {arguments.wheel_odom_topic or '/tf'} → звено в {arguments.guess_frame}: "
        f"{arguments.rate:g} Гц, штамп «сейчас + {arguments.ahead:g} с», "
        f"молчу после {arguments.stale:g} с без одометрии"
    )
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    period_s = 1.0 / arguments.rate
    # Такт — по монотонным часам процесса: таймер ROS в симе срабатывает пачкой, когда часы узла прыгают с нуля на
    # время /clock (pose_keeper, стенд HIL 10.12.2026). Штамп — по часам узла.
    next_tick = time.monotonic()
    try:
        while not stopping:
            executor.spin_once(timeout_sec=max(0.0, next_tick - time.monotonic()))
            if time.monotonic() < next_tick:
                continue
            next_tick += period_s
            if next_tick < time.monotonic():
                next_tick = time.monotonic() + period_s  # отстали (пауза процесса) — не догоняем пачкой
            now_ns = node.get_clock().now().nanoseconds
            if relay.last_now_ns is not None and now_ns < relay.last_now_ns - int(CLOCK_JUMP_BACK_S * NANO):
                track.clear()
            if wheel_tap is not None:
                for wheel_message in wheel_tap.drain():
                    on_wheel_odometry(wheel_message)
            for odometry_message in odom_tap.drain():
                on_odometry(odometry_message)
            sent = relay.tick(now_ns)
            if sent is None:
                continue
            (parent, child), stamp_ns, value = sent
            message = TransformStamped()
            message.header.stamp = Time(nanoseconds=stamp_ns).to_msg()
            message.header.frame_id = parent
            message.child_frame_id = child
            message.transform.translation.x = value.x
            message.transform.translation.y = value.y
            message.transform.translation.z = value.z
            message.transform.rotation.x = value.qx
            message.transform.rotation.y = value.qy
            message.transform.rotation.z = value.qz
            message.transform.rotation.w = value.qw
            broadcaster.sendTransform(message)
    finally:
        say(f"остановка: отправлено поправок {relay.sent}")
        try:
            node.destroy_node()
        finally:
            rclpy.try_shutdown()
    return 0


def summarize_probe(
    link_samples: Sequence[Tuple[int, int, Transform]],
    odometry_samples: Sequence[Tuple[int, int]],
    seconds: float,
) -> dict:
    """Сводка пробы: звено (время приёма, штамп, значение) и одометрия (время приёма, штамп), наносекунды.

    ``lead`` — штамп звена минус время приёма: у узла поправки он положительный (≈ ``--ahead``), у звена со штампом
    скана — отрицательный. ``odometry_lag`` — время приёма минус штамп ``/odom``: отставание лидарной одометрии.
    """

    def stats(values_ms: List[float]) -> dict:
        if not values_ms:
            return {}
        ordered = sorted(values_ms)
        return {
            "median_ms": round(ordered[len(ordered) // 2], 1),
            "p95_ms": round(ordered[min(len(ordered) - 1, int(0.95 * len(ordered)))], 1),
            "min_ms": round(ordered[0], 1),
            "max_ms": round(ordered[-1], 1),
        }

    leads = [(stamp - received) / 1e6 for received, stamp, _value in link_samples]
    lags = [(received - stamp) / 1e6 for received, stamp in odometry_samples]
    result = {
        "seconds": seconds,
        "link_rate_hz": round(len(link_samples) / seconds, 1),
        "link_lead": stats(leads),
        "link_samples_behind_now": sum(1 for lead in leads if lead < 0),
        "odometry_rate_hz": round(len(odometry_samples) / seconds, 1),
        "odometry_lag": stats(lags),
        # Доля сообщений /odom старше порогов: 0,3 с — признак «упёрся» контроллера (#6411), 1 с — --stale узла.
        "odometry_lag_share": {
            f"over_{threshold}ms": round(sum(1 for lag in lags if lag > threshold) / len(lags), 3)
            for threshold in ODOMETRY_LAG_THRESHOLDS_MS
        }
        if lags
        else {},
    }
    if link_samples:
        value = link_samples[-1][2]
        yaw = math.degrees(2.0 * math.atan2(value.qz, value.qw))
        result["last_correction"] = {"x": round(value.x, 3), "y": round(value.y, 3), "yaw_deg": round(yaw, 2)}
    # Норма: звено идёт (≥ половины частоты узла), ни одной выборки со штампом позади (второго издателя нет), одометрия
    # приходит. Пороги частот — от умолчаний узла и скана 10 Гц.
    result["ok"] = bool(
        link_samples
        and result["link_rate_hz"] >= DEFAULT_RATE_HZ / 2
        and result["link_samples_behind_now"] == 0
        and odometry_samples
    )
    return result


def run_probe(arguments: argparse.Namespace, ros_arguments: Sequence[str]) -> int:
    """Проба на плате или стенде (только чтение): частота и штамп звена, отставание ``/odom``. Печатает JSON."""
    import json

    import rclpy
    from nav_msgs.msg import Odometry as OdometryMessage
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from tf2_msgs.msg import TFMessage

    stopping: List[int] = []
    rclpy.init(args=list(ros_arguments), signal_handler_options=SignalHandlerOptions.NO)
    for number in (signal.SIGTERM, signal.SIGINT):
        signal.signal(number, lambda signum, _frame: stopping.append(signum))
    node = Node(f"{PROCESS_NAME}_probe")
    links: List[Tuple[int, int, Transform]] = []
    odometry: List[Tuple[int, int]] = []

    def on_tf(message: TFMessage) -> None:
        received = node.get_clock().now().nanoseconds
        for item in message.transforms:
            if item.header.frame_id == arguments.parent and item.child_frame_id == arguments.child:
                t, r = item.transform.translation, item.transform.rotation
                value = Transform(t.x, t.y, t.z, r.x, r.y, r.z, r.w)
                links.append((received, Time.from_msg(item.header.stamp).nanoseconds, value))

    def on_odometry(message: OdometryMessage) -> None:
        odometry.append((node.get_clock().now().nanoseconds, Time.from_msg(message.header.stamp).nanoseconds))

    node.create_subscription(TFMessage, "/tf", on_tf, QoSProfile(depth=100))
    node.create_subscription(OdometryMessage, arguments.odom_topic, on_odometry, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    deadline = time.monotonic() + arguments.seconds
    try:
        while not stopping and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
    finally:
        try:
            node.destroy_node()
        finally:
            rclpy.try_shutdown()
    result = summarize_probe(links, odometry, arguments.seconds)
    print(json.dumps(result, ensure_ascii=False), flush=True)
    return 0 if result["ok"] else 1


def main(argv: Optional[Sequence[str]] = None) -> int:
    raw = list(sys.argv[1:] if argv is None else argv)
    ros_arguments: List[str] = []
    if "--ros-args" in raw:
        split = raw.index("--ros-args")
        raw, ros_arguments = raw[:split], raw[split:]
    parser = argparse.ArgumentParser(description="Поправка icp_odom → odom со штампом «сейчас + δ» (#6302)")
    commands = parser.add_subparsers(dest="command", required=True)
    run = commands.add_parser("run", help="узел: слать поправку лидарной одометрии")
    run.add_argument("--odom-topic", default=DEFAULT_ODOM_TOPIC, help="лидарная одометрия (nav_msgs/Odometry)")
    run.add_argument("--guess-frame", default=DEFAULT_GUESS_FRAME, help="кадр колёсной одометрии (guess_frame_id)")
    run.add_argument("--wheel-odom-topic", default=DEFAULT_WHEEL_ODOM_TOPIC,
                     help="колёсная одометрия (nav_msgs/Odometry, guess → корпус); пусто — те же звенья из /tf")
    run.add_argument("--ahead", type=float, default=DEFAULT_AHEAD_S, help="штамп вперёд от часов узла, с")
    run.add_argument("--rate", type=float, default=DEFAULT_RATE_HZ, help="сколько раз в секунду слать, Гц")
    run.add_argument("--stale", type=float, default=DEFAULT_STALE_S, help="молчать, если одометрии нет дольше, с")
    commands.add_parser("selftest", help="код 0, если узел может стартовать")
    probe = commands.add_parser("probe", help="проба (только чтение): звено и отставание одометрии, JSON")
    probe.add_argument("--seconds", type=float, default=10.0, help="сколько слушать, с")
    probe.add_argument("--odom-topic", default=DEFAULT_ODOM_TOPIC, help="лидарная одометрия (nav_msgs/Odometry)")
    probe.add_argument("--parent", default="icp_odom", help="кадр-родитель звена")
    probe.add_argument("--child", default=DEFAULT_GUESS_FRAME, help="кадр-потомок звена")
    arguments = parser.parse_args(raw)
    if arguments.command == "probe":
        return run_probe(arguments, ros_arguments)
    if arguments.command == "selftest":
        try:
            import rclpy  # noqa: F401
            import tf2_ros  # noqa: F401
            from nav_msgs.msg import Odometry as _  # noqa: F401
            from rclpy.callback_groups import CallbackGroup as _group  # noqa: F401  (отвод колёс)
        except ImportError as error:
            say(f"узел не запустится: {error}")
            return 1
        return 0
    if arguments.ahead <= 0.0 or arguments.rate <= 0.0 or arguments.stale <= 0.0:
        parser.error("--ahead, --rate и --stale должны быть больше нуля")
    if arguments.ahead * arguments.rate < 1.0:
        # Штамп «вперёд» должен перекрывать период: иначе между отправками звено на «сейчас» пропадает.
        period = 1.0 / arguments.rate
        parser.error(f"--ahead {arguments.ahead:g} с меньше периода {period:g} с при --rate {arguments.rate:g}")
    set_process_name()
    return run_node(arguments, ros_arguments)


if __name__ == "__main__":
    sys.exit(main())
