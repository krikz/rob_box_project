"""proximity_guard_node — зона безопасности вокруг корпуса (#4365): мигалка, писк, голос, аварийный стоп.

Тонкая нода на Main Pi (контейнер ``proximity-guard`` на образе teleop). Решает всё ``rob_box_teleop.proximity``;
нода подаёт туда скан и скорость и публикует решённое через готовые механизмы:

* ``/scan`` (``LaserScan``) -> точки в ``base_footprint`` (поза лидара — из TF, статическая; перечитывается,
  когда ``/tf_static`` издан заново);
* ``/diff_drive_controller/odom`` (``Odometry``, 50 Гц) -> «в движении» и куда едет корпус. Колёсная одометрия,
  а не ``/odom``: тот публикует rtabmap icp_odometry (10 Гц, живёт вместе с rtabmap), см. controller_manager.yaml.
  Читается отводом (``_OdometryTap``): 50 Гц не будят исполнитель, такт забирает последнее сообщение перед
  решением; свежесть «вслепую» — по штампу приёма этого сообщения (нагрузка Main в покое, 22.12.2026);
* ``/tof/points`` (``PointCloud2``) -> точки у пола, ниже луча лидара (``floor_points``); подписка есть, только
  когда в ``TOF_SENSORS`` сказано, сколько дальномеров стоит (#6972);
* ``/dock_robot/_action/feedback`` и ``/dock_pose`` (сервер стыковки Nav2) -> пока он ведёт робота на станцию, стена
  за местом стоянки не преграда (``docking_zone``, #6302); ``docking_zone:=false`` — без этого режима;
* входы twist_mux (список и таймауты — из ``twist_mux.yaml``, кроме ``cmd_vel_emergency``) -> какая команда
  сейчас прошла бы в mux: пока держится стоп и команда толкает корпус в препятствие, стоп не отпускается;
* стоп: нулевой ``Twist`` в ``cmd_vel_emergency`` — вход twist_mux с priority 255 и timeout 0.1 с,
  поэтому пока держится стоп, нода шлёт его таймером ``rate_hz`` (умолчание 20 Гц);
* мигалка: ``ExpressionRequest.gesture`` в ``/voice/expression/request`` (``expression_client``) —
  её показывает ``face_node`` на Vision Pi;
* писк: имя триггера sound_pack в ``/voice/sound/trigger`` — его играет ``sound_node`` на Sound Pi;
* в HIL (``USE_SIM_TIME=true``) при ``HIL_GUARD_SOUND=off`` (параметр ``hil_mute_alarm``) писк и голос не
  уходят на настоящего робота (#4470; по умолчанию звучат):
  вместо них одна строка в журнал на вход в зону; мигалка и стоп работают как всегда;
* голос: фраза кода (``Utterance``) в ``SpeechRequest`` через ``speech_client``, автор ``system`` — как у
  joystick_control_node; озвучивает владелец голоса на Sound Pi;
* ``alarm_outputs:=false`` — без мигалки, писка и голоса, только стоп и журнал зоны: стек сима
  (``docker/sim/compose.yaml``, #6629), где нет сообщений диалога и платы Sound.

Какие каналы, когда и на сколько — решает ``proximity.AlarmScheduler`` (одно событие тревоги на зону).

Габарит корпуса — footprint local_costmap из того же ``nav2_params.yaml``, что у Nav2 (один источник).
Сервис всегда в стеке main. Выход по SIGTERM (``docker stop``) — чистый: нода запускается без ``ros2 run``
(он PID 1 и SIGTERM не пересылает) и сама ловит SIGTERM.
"""

from __future__ import annotations

import json
import math
import os
import signal
import time
from typing import Optional

import numpy as np

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

try:
    from rob_box_core import expression_client, speech_client
    from rob_box_core.speech_client import SYSTEM_AGENT
    from rob_box_core.utterance import Utterance
except ImportError as _core_missing:
    # Ядро диалога нужно только тревоге (мигалка, голос). Стек сима (#6629) его не ставит и запускает узел с
    # alarm_outputs=false; с тревогой и без ядра узел не стартует (ProximityGuardNode.__init__) — не молчит.
    expression_client = speech_client = Utterance = None
    SYSTEM_AGENT = "system"
    _CORE_MISSING: Optional[ImportError] = _core_missing
else:
    _CORE_MISSING = None
from rob_box_nav_common.tf_lookup import stop_listening

from rob_box_teleop import docking_zone
from rob_box_teleop import floor_points
from rob_box_teleop import proximity as px
from rob_box_teleop.ros_exit import shutdown_rclpy

EMERGENCY_TOPIC = "cmd_vel_emergency"
SOUND_TRIGGER_TOPIC = "/voice/sound/trigger"
#: Скан или колёсная одометрия старше этого — данных нет: сторож слеп, команда вперёд или разворот — стоп (#6456).
STALE_S = 0.5
#: Возраст приёма последнего сообщения из отвода, после которого — предупреждение в журнал: такт забирает
#: одометрию каждые 50 мс, и 5 с означают, что штамп приёма rmw не в системных часах (ревью #6910).
RECEIVED_AGE_WARN_S = 5.0
#: Позу лидара перечитываем не чаще: издатель, который шлёт ``/tf_static`` раз за разом, не заставит поднимать
#: слушатель TF на каждом скане (#5301).
MOUNT_REREAD_MIN_S = 5.0
#: Сколько перечитывание ждёт новый TF молча; дольше — предупреждение (зона всё это время считается по прежней позе).
MOUNT_REREAD_PATIENCE_S = 2.0

_DEFAULTS = {
    "footprint_file": "/config/nav2/nav2_params.yaml",
    "twist_mux_file": "/config/twist_mux/twist_mux.yaml",
    "base_frame": "base_footprint",
    "scan_topic": "/scan",
    "odom_topic": "/diff_drive_controller/odom",
    "rate_hz": 20.0,
    "warn_m": px.Thresholds.warn_m,
    "stop_m": px.Thresholds.stop_m,
    "side_stop_m": px.Thresholds.side_stop_m,
    "spin_stop_min_m": px.Thresholds.spin_stop_min_m,
    "spin_stop_base_m": px.Thresholds.spin_stop_base_m,
    "spin_stop_per_radps": px.Thresholds.spin_stop_per_radps,
    "reaction_s": px.Thresholds.reaction_s,
    "brake_mps2": px.Thresholds.brake_mps2,
    "turn_brake_radps2": px.Thresholds.turn_brake_radps2,
    "top_speed_mps": px.Thresholds.top_speed_mps,
    "top_turn_radps": px.Thresholds.top_turn_radps,
    "brake_margin_m": px.Thresholds.brake_margin_m,
    "free_reach_m": px.Thresholds.free_reach_m,
    "corridor_margin_m": px.Thresholds.corridor_margin_m,
    "release_margin_m": px.Thresholds.release_margin_m,
    "release_s": px.Thresholds.release_s,
    "stop_hold_s": px.Thresholds.stop_hold_s,
    "moving_v": px.Thresholds.moving_v,
    "moving_w": px.Thresholds.moving_w,
    "closing_mps": px.Thresholds.closing_mps,
    "min_points": px.Thresholds.min_points,
}
_THRESHOLD_KEYS = ("warn_m", "stop_m", "side_stop_m", "spin_stop_min_m", "spin_stop_base_m", "spin_stop_per_radps",
                   "reaction_s", "brake_mps2", "turn_brake_radps2", "top_speed_mps", "top_turn_radps",
                   "brake_margin_m", "free_reach_m", "corridor_margin_m", "release_margin_m", "release_s",
                   "stop_hold_s", "moving_v", "moving_w", "closing_mps")


def _load_yaml(path: str):
    import yaml  # noqa: PLC0415 - нужен только на старте ноды

    with open(path, encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def load_body(path: str) -> px.Body:
    """Корпус из ``nav2_params.yaml``."""
    return px.body_from_nav2_params(_load_yaml(path))


def _same_mount(a: px.Mount, b: px.Mount) -> bool:
    """Та же поза лидара: до 1 мм и 0,05° (шум записи чисел в URDF не считается сменой)."""
    return (abs(a.x - b.x) < 1e-3 and abs(a.y - b.y) < 1e-3
            and abs(math.remainder(a.yaw - b.yaw, 2.0 * math.pi)) < math.radians(0.05))


class _OdometryTap:
    """Отвод колёсной одометрии: подписка, которую исполнитель не ждёт; такт сам забирает накопленное.

    Тот же приём, что у ``odom_tf_ahead`` (#6906) и заслонки меток: подписка на 50 Гц будила ``rclpy.spin`` на каждое
    сообщение, хотя узлу нужна последняя скорость раз в такт (20 Гц). Бенч на Main 22.12.2026: одна такая подписка —
    ~5 % ядра, отводом — меньше 1 %; узел в покое ел 16 % ядра (разбивка Штурмана, набор №8).
    ``take()`` — пары (сообщение, штамп приёма rmw в нс системных часов или ``None``) по порядку прихода.
    """

    def __init__(self, node: Node, topic: str, depth: int) -> None:
        from rclpy.callback_groups import CallbackGroup  # noqa: PLC0415 - нужно только живой ноде

        class Unspun(CallbackGroup):
            """Группа, которую исполнитель не исполняет: её подписку он не кладёт в набор ожидания."""

            def can_execute(self, entity) -> bool:
                return False

            def beginning_execution(self, entity) -> bool:
                return False

            def ending_execution(self, entity) -> None:
                return None

        self._subscription = node.create_subscription(
            Odometry, topic, lambda _msg: None, depth, callback_group=Unspun()
        )

    def take(self, limit: int = 200) -> list:
        taken_all = []
        handle = self._subscription.handle
        with handle:
            for _ in range(limit):
                taken = handle.take_message(Odometry, False)
                if not isinstance(taken, tuple) or len(taken) != 2:
                    break
                message, info = taken
                received = info.get("received_timestamp") if isinstance(info, dict) else None
                taken_all.append((message, received))
        return taken_all


class ProximityGuardNode(Node):
    """Скан + одометрия -> зона -> стоп, мигалка, звук."""

    def __init__(self) -> None:
        super().__init__("proximity_guard")
        for name, default in _DEFAULTS.items():
            self.declare_parameter(name, default)
        # HIL = USE_SIM_TIME=true (как у остального стека), глушит HIL_GUARD_SOUND=off; параметр — для переопределения.
        self.declare_parameter("hil_mute_alarm", px.hil_mute_sound(os.environ))
        self.hil_mute = bool(self._p("hil_mute_alarm"))
        # Мигалка, писк и голос. false — только стоп в cmd_vel_emergency и журнал зоны: стек сима (#6629), где нет
        # сообщений диалога (rob_box_dialog_msgs) и платы Sound. На роботе — true, как было.
        self.declare_parameter("alarm_outputs", True)
        self.alarm_outputs = bool(self._p("alarm_outputs"))
        if self.alarm_outputs and _CORE_MISSING is not None:
            raise RuntimeError(f"alarm_outputs=true, но ядра диалога (rob_box_core) нет: {_CORE_MISSING}")
        self._muted_logged_zone = px.ZONE_CLEAR
        self.th = px.Thresholds(min_points=int(self._p("min_points")),
                                **{k: float(self._p(k)) for k in _THRESHOLD_KEYS})
        self.body = load_body(str(self._p("footprint_file")))
        self.base_frame = str(self._p("base_frame"))
        self.tracker = px.ZoneTracker(self.th)
        self.alarms = px.AlarmScheduler()
        self._mount: Optional[px.Mount] = None
        self._points = np.empty((0, 2))
        self._scan_at = -math.inf
        self._vel = (0.0, 0.0)
        self._odom_at = -math.inf
        #: О чём журнал уже знает: слеп сторож или нет. ``None`` — ещё не сказано: состояние пишет и первый такт, а не
        #: только смена — иначе запуск при идущих скане и одометрии молчит, и по журналу не видно, работает ли сторож.
        self._blind_logged: Optional[bool] = None
        self.floor = floor_points.connect(self, os.environ.get("TOF_SENSORS", ""), self.base_frame, self.body)
        self.declare_parameter("docking_zone", True)
        self.dock = docking_zone.connect(self, self.base_frame, self.body) if self._p("docking_zone") else None

        # Статический TF издан заново после того, как поза лидара взята (#6715): перечитать её на следующем скане.
        self._mount_reissued = False
        self._mount_read_at = -math.inf
        self._reread_since = -math.inf
        self._tf_buffer = None
        self._tf_listener = None
        self._start_tf()
        self._watch_tf_static()
        self._stop_pub = self.create_publisher(Twist, EMERGENCY_TOPIC, 10)
        if self.alarm_outputs:
            self._sound_pub = self.create_publisher(String, SOUND_TRIGGER_TOPIC, 10)
            expression_client.prepare(self, "request")
            speech_client.prepare(self, "request")
        else:
            self._sound_pub = None
            self.get_logger().info("🛡️ мигалка, писк и голос выключены (alarm_outputs=false): стоп и журнал зоны")
        self.create_subscription(LaserScan, str(self._p("scan_topic")), self._on_scan, 10)
        self._wall_ns = time.time_ns  # часы штампа приёма из отвода (системные, как у rmw)
        self._odom_tap: Optional[_OdometryTap] = None
        try:
            self._odom_tap = _OdometryTap(self, str(self._p("odom_topic")), 10)
        except (ImportError, AttributeError, TypeError) as exc:
            # Другая сборка rclpy (или заглушки тестов): обычная подписка, как до отвода.
            self.get_logger().warning(f"🛡️ отвод одометрии не поднялся ({exc!r}) — обычная подписка")
            self.create_subscription(Odometry, str(self._p("odom_topic")), self._on_odom, 10)
        self.mux = px.CommandMux(self._mux_sources(str(self._p("twist_mux_file"))))
        for src in self.mux.sources:
            self.create_subscription(Twist, src.topic, lambda msg, topic=src.topic: self._on_cmd(topic, msg), 10)
        self.create_timer(1.0 / float(self._p("rate_hz")), self._on_tick)
        self.get_logger().info(
            f"🛡️ зона корпуса: x[{self.body.x_min:.3f}, {self.body.x_max:.3f}] y[{self.body.y_min:.3f}, "
            f"{self.body.y_max:.3f}], ось разворота x={self.body.rotation_center_x:.3f}; "
            f"внимание < {self.th.warn_m:.2f} м, стоп < {self.th.stop_m:.2f} м в коридоре хода "
            f"(± {self.th.corridor_margin_m:.2f} м), < {self.th.side_stop_m:.2f} м сбоку, "
            f"< max({self.th.spin_stop_min_m:.2f}, {self.th.spin_stop_base_m:.2f} + "
            f"{self.th.spin_stop_per_radps:.2f}·|w|) м на развороте; быстрее — по пути остановки: "
            f"{px.forward_stop(0.5, self.th):.2f} м с 0.5 м/с, {px.forward_stop(1.0, self.th):.2f} м с 1.0; "
            f"только в движении (|v| > {self.th.moving_v}, "
            f"|w| > {self.th.moving_w}); стоп держится, пока толкает команда из "
            f"{[s.topic for s in self.mux.sources]}")

    def _p(self, name: str):
        return self.get_parameter(name).value

    def _mux_sources(self, path: str):
        """Входы twist_mux; без файла удержание стопа по команде выключено (стоп как до #4365 HIL — по таймеру)."""
        try:
            return px.mux_sources(_load_yaml(path), EMERGENCY_TOPIC)
        except Exception as exc:  # noqa: BLE001 - файл, YAML и структура дают разные ошибки
            self.get_logger().error(f"🛡️ входы twist_mux не прочитаны из {path}: {exc!r} — стоп не держится "
                                    "по команде, отпускается через stop_hold_s")
            return []

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # -- входы ------------------------------------------------------------------------------------
    def _on_scan(self, msg) -> None:
        mount = self._mount_for(msg.header.frame_id)
        if mount is None:
            return
        self._points = px.scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
                                      msg.range_max, mount)
        self._scan_at = self._now()

    def _on_odom(self, msg, received_at: Optional[float] = None) -> None:
        self._vel = (float(msg.twist.twist.linear.x), float(msg.twist.twist.angular.z))
        self._odom_at = self._now() if received_at is None else received_at

    def _take_odometry(self) -> None:
        """Одометрия из отвода — перед решением такта: порог разворота (#6783) видит ту |w|, что пришла последней.

        Свежесть «вслепую» (#6456) — по штампу приёма последнего сообщения, а не по времени такта: застывший
        издатель не выглядит свежим до каждого такта. Возраст приёма меряется системными часами (штамп rmw) и
        вычитается из часов узла — и в симе, где часы узла — ``/clock``.
        """
        if self._odom_tap is None:
            return
        taken = self._odom_tap.take()
        if not taken:
            return
        message, received_ns = taken[-1]
        age = 0.0 if received_ns is None else max(0.0, (self._wall_ns() - received_ns) * 1e-9)
        if age > RECEIVED_AGE_WARN_S:
            # Штамп приёма не в системных часах (другая сборка rmw) — узел видел бы одометрию вечно старой и стоял
            # «вслепую». Безопасно, но непонятно: скажем в журнал (Кузнец, ревью #6910).
            self.get_logger().warning(
                f"🛡️ одометрия из отвода пришла {age:.1f} с назад по штампу приёма — часы rmw не системные?",
                throttle_duration_sec=10.0)
        self._on_odom(message, received_at=self._now() - age)

    def _on_cmd(self, topic: str, msg) -> None:
        self.mux.update(topic, self._now(), float(msg.linear.x), float(msg.angular.z))

    def _mount_for(self, frame: str) -> Optional[px.Mount]:
        """Поза лидара в ``base_frame`` из TF: берётся на старте и заново — когда статический TF издан снова.

        Пока новая поза не прочитана, скан считается по прежней: слепой сторож хуже сторожа со старым звеном.
        """
        reread = self._mount_reissued and self._now() - self._mount_read_at >= MOUNT_REREAD_MIN_S
        if self._mount is not None and not reread:
            return self._mount
        import rclpy.time  # noqa: PLC0415

        if self._tf_listener is None:
            self._start_tf()
            self._reread_since = self._now()
        try:
            tf = self._tf_buffer.lookup_transform(self.base_frame, frame, rclpy.time.Time())
        except Exception as exc:  # noqa: BLE001 - tf2 бросает несколько своих типов
            # При перечитывании буфер нового слушателя пуст скан-другой — это не отказ; молчим, пока ждём недолго.
            if self._mount is None or self._now() - self._reread_since > MOUNT_REREAD_PATIENCE_S:
                self.get_logger().warning(f"нет TF {self.base_frame} ← {frame}: {exc}", throttle_duration_sec=5.0)
            return self._mount
        t, q = tf.transform.translation, tf.transform.rotation
        mount = px.Mount(t.x, t.y, px.yaw_from_quaternion(q.x, q.y, q.z, q.w))
        told = f"x={mount.x:.3f} y={mount.y:.3f} yaw={math.degrees(mount.yaw):.1f}°"
        if self._mount is None:
            self.get_logger().info(f"лидар {frame} в {self.base_frame}: {told}")
        elif _same_mount(self._mount, mount):
            self.get_logger().info(f"статический TF издан заново, поза лидара {frame} та же: {told}")
        else:
            was = self._mount
            self.get_logger().warning(
                f"🛡️ поза лидара {frame} в {self.base_frame} изменилась: x={was.x:.3f} y={was.y:.3f} "
                f"yaw={math.degrees(was.yaw):.1f}° → {told} — зона считается по новой")
        self._mount = mount
        self._mount_reissued = False
        self._mount_read_at = self._now()
        self._stop_tf()
        return self._mount

    def _start_tf(self) -> None:
        """Слушатель TF: на старте и на время перечитывания позы лидара."""
        import tf2_ros  # noqa: PLC0415 - TF нужен только живой ноде

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

    def _watch_tf_static(self) -> None:
        """Своя подписка на ``/tf_static``: сообщение там — одно на издателя, а не 109 в секунду, как в ``/tf``.

        Робот 21.12.2026 (#6715): курс лидара в URDF поправили на −7,7°, ``robot_state_publisher`` пересоздали —
        а сторож, взявший позу на старте, считал бы зону по прежнему звену до своего перезапуска.
        """
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415
        from tf2_msgs.msg import TFMessage  # noqa: PLC0415

        latched = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TFMessage, "/tf_static", self._on_tf_static, latched)

    def _on_tf_static(self, msg) -> None:
        if self.floor is not None:
            self.floor.learn(msg.transforms)
        # До первой позы слушатель и так жив. Несколько издателей подряд сводятся в одно перечитывание.
        if self._mount is not None:
            self._mount_reissued = True

    def _stop_tf(self) -> None:
        """Поза лидара взята — TF узлу больше не нужен, подписки слушателя снимаются (#5301).

        Раньше слушатель жил всё время и разбирал каждое сообщение ``/tf`` (109 в секунду на
        роботе), хотя преобразование статическое. Остаётся только подписка ``_watch_tf_static``.
        """
        listener, self._tf_listener = self._tf_listener, None
        if listener is None:
            return
        dropped = stop_listening(self, listener)
        self.get_logger().info(f"слушатель TF снят (подписок: {dropped}): поза лидара получена")

    # -- решение и выходы ---------------------------------------------------------------------------
    def _on_tick(self) -> None:
        self._take_odometry()
        now = self._now()
        threat = self._threat(now)
        tr = self.tracker.update(now, threat)
        if tr is not None:
            self._log_transition(tr, threat)
        if self.tracker.stopping:
            self._stop_pub.publish(Twist())
        effects = self.alarms.tick(now, self.tracker.zone)
        if self.alarm_outputs:
            kept, muted = px.split_hil_effects(effects, self.hil_mute)
        else:
            kept, muted = [], list(effects)
        self._log_muted(muted)
        for effect in kept:
            self._apply(effect)

    def _log_muted(self, muted) -> None:
        """HIL: заглушённые звук и голос — одна строка на вход в зону, повторы писка молчат."""
        zone = self.tracker.zone
        if zone == self._muted_logged_zone:
            return
        if not muted and zone != px.ZONE_CLEAR:
            return  # заглушать нечего (мигалка) — зону отметим, когда придёт заглушённое
        self._muted_logged_zone = zone
        if muted:
            what = ", ".join(f"{e.kind}:{e.name!r}" for e in muted)
            if self.alarm_outputs:
                self.get_logger().info(f"🛡️ HIL: зона {zone}, на настоящий робот не уходит (HIL_GUARD_SOUND=off): {what}")
            else:
                self.get_logger().info(f"🛡️ зона {zone}, тревога не уходит (alarm_outputs=false): {what}")

    def _log_transition(self, tr: px.Transition, threat: px.Threat) -> None:
        point = threat.stop_point if tr.zone == px.ZONE_STOP else threat.point
        where = "" if point is None else f" в точке ({point[0]:+.2f}, {point[1]:+.2f})"
        if where and self.floor is not None and self.floor.saw(point):
            where += " у пола, лидар её не видит"
        line = (f"🛡️ {px.describe(tr)}{where}; v={self._vel[0]:+.2f} м/с w={self._vel[1]:+.2f} рад/с"
                f"{self._stop_path(tr, threat)}")
        # Два вызова, а не выбор метода: rclpy запрещает менять уровень у одного места вызова
        # («Logger severity cannot be changed between calls», поймано в симе).
        if px.severity(tr.zone):
            self.get_logger().warning(line)
        else:
            self.get_logger().info(line)

    def _stop_path(self, tr: px.Transition, threat: px.Threat) -> str:
        """Хвост строки о стопе по пути остановки (#7016): по нему выбег сверяют с рулеткой."""
        if tr.zone != px.ZONE_STOP or threat.stop_speed is None:
            return ""
        v, w = threat.stop_speed
        path, turn = px.stop_travel(v, w, self.th)
        return f"; путь остановки {path:.2f} м и {math.degrees(turn):.0f}° с v={v:+.2f} м/с w={w:+.2f} рад/с"

    def _threat(self, now: float) -> px.Threat:
        no_odometry = now - self._odom_at > STALE_S
        blind = no_odometry or now - self._scan_at > STALE_S
        if blind != self._blind_logged:
            self._blind_logged = blind
            if blind:
                self.get_logger().error(f"🛡️ нет свежих скана или одометрии (> {STALE_S} с) — зона НЕ контролируется: "
                                        "команда вперёд или разворот — стоп, назад можно (#6456)")
            else:
                self.get_logger().info("🛡️ скан и одометрия идут — зона под контролем")
        cmd = self.mux.current(now)
        scan, low, heights = self._points, np.empty((0, 2)), np.empty(0)
        if self.floor is not None:
            vel = (0.0, 0.0) if no_odometry else self._vel  # по старой скорости точки уехали бы от корпуса
            low = self.floor.near(now, vel, self.tracker.stopping, scan)
            heights = self.floor.heights
        if blind:
            return px.blind_threat(cmd, self.th)
        if self.dock is not None:
            scan, low = self.dock.clear(now, self._vel, cmd, scan, low, heights)
        return px.assess(self.body, np.vstack((scan, low)), self._vel, cmd, self.tracker.stopping, self.th)

    def _apply(self, effect: px.Effect) -> None:
        if effect.kind == px.EFFECT_LIGHTS:
            expression_client.express(self, turn_id="", epoch=0, agent=SYSTEM_AGENT, gesture=effect.name,
                                      ttl_ms=effect.ttl_ms)
        elif effect.kind == px.EFFECT_SOUND:
            msg = String()
            msg.data = json.dumps({"sound": effect.name, "request_id": ""}, ensure_ascii=False)
            self._sound_pub.publish(msg)
        else:
            self._say(effect.name)

    def _say(self, text: str) -> None:
        """Фраза тревоги голосом; сбой отправки — в журнал, стоп и мигалку он не трогает (как у джойстика)."""
        try:
            speech_client.say(self, Utterance(text=text), agent=SYSTEM_AGENT)
        except Exception as exc:  # noqa: BLE001 - речь — обратная связь, не управление
            self.get_logger().error(f"🛡️ фраза тревоги не отправлена ({text!r}): {exc!r}")


def _raise_keyboard_interrupt(signum, frame) -> None:
    raise KeyboardInterrupt


def exit_on_sigterm() -> None:
    """SIGTERM (``docker stop``) — как Ctrl+C: spin прерывается, нода гасится в ``finally``.

    Без этого контейнер жил 10 с и получал SIGKILL (Exited 137, HIL 05.11): Python-процесс PID 1 по умолчанию
    SIGTERM не получает. Ставится после ``rclpy.init`` — поверх его обработчика.
    """
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)


def main(args=None) -> None:
    rclpy.init(args=args)
    exit_on_sigterm()
    node = ProximityGuardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)


if __name__ == "__main__":
    main()
