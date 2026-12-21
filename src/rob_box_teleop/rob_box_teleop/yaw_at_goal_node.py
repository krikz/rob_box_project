"""Финальный подъезд к цели, когда xy уже внутри допуска, а yaw нет (#4694).

Живёт в ``followpath_watchdog_node`` (тот же контейнер, тот же процесс): второй
процесс в контейнере ломает выход по SIGTERM. Решает всё ``yaw_at_goal.approach_at_goal``.
Нода подаёт позу ``map ← base_footprint`` и конец живого ``/plan``: это та точка,
с которой ``SimpleGoalChecker`` сравнивает робота (``controller_server`` берёт
``path.poses.back()``). Допуски — из ``nav2_params.yaml``, не константы ноды.

Зачем трансляция, а не только разворот. DWB ``RotateToGoal`` защёлкнут: ``rotating_``
снимается только новым ``setPlan``, а у цели план замирает. Защёлкнутый контроллер везти
не может, progress checker (только трансляция) рвёт FollowPath, и робот досиживает таймаут.
Gate 2 21.11 M3: «разворот на месте» по истине шёл по окружности радиуса 0.088 м, импульс
курса на границе 0.25 м сам выносил позу из окна, и нода отпускала пол. Поэтому нода
держит цель (``_hold``), пока сама не доедет, даже если план старше ``PLAN_STALE_S``.

Механизм: захват только внутри ``xy_goal_tolerance``; дальше ``APPROACH_TARGET_M`` (0.10 м)
сначала доворот носа на точку, потом ход не быстрее ``min(0.10, FollowPath.max_speed_xy)``;
у точки — доворот на курс цели; если он вынес позу из окна — возврат прямым ходом вдоль носа;
затем спуск команды до нуля и тишина. Допуск checker'а и допуск приёмки нода не ослабляет.

Возврат (#5297). Запас 0.10 + 0.088 = 0.188 м держит окно только на малых доворотах: шасси
вращается вокруг своего центра, в HIL это задняя ось в 0.144 м позади, и доворот на 138°
уносит позу на 0.27 м (Depot 09.12: с 0.084 на 0.354 м). Раньше нода на этом говорила done
и молчала, DWB защёлкнут — 24 с стояния до «Failed to make progress» и recovery. Теперь поза
возвращается задним или передним ходом вдоль курса цели; центр вращения для этого знать не
нужно. Боковое смещение ход не убирает: осталось только оно — done, дальше решает Nav2.

Защёлка этапа (``ApproachStage``) не пускает обратно к курсу-на-точку, когда заметание
разворота перескакивает 0.10 м. Снимается вместе с удержанием: новая цель, побег,
потолок, done. Иначе знак ``wz`` перекидывался каждый такт (Gate 2 21.11). Второй вход в
этап — с курса: поза вернулась в окно боком или задом, до курса цели ближе, чем носом до
точки. Доворот на точку позади там — лишние 80° и смена команды с −0.6 на +0.6 рад/с за такт.

Границы удержания. Поза дальше ``ESCAPE_RADIUS_M`` (0.60 м) от удержанной цели — это уже
не финал, цель забываем. Дольше ``ENGAGE_TIME_CAP_S`` (25 с) одну цель не держим: после
этого ``REENGAGE_COOLDOWN_S`` (5 с) тишины, иначе замороженный хвост крутил бы вечно.
Свежий хвост с другой точкой или курсом перенимаем (checker сравнивает с ним); тот же
замороженный хвост часы захвата не сбрасывает.

Twist идёт в ``/cmd_vel_yaw`` (twist_mux priority 15, выше Nav2, timeout 0.2 с), оба поля:
``linear.x`` и ``angular.z``. FollowPath не отменяем и в его ``/cmd_vel`` не пишем: mux сам
отдаёт подъезду пол, пока тик свежий, и возвращает его контроллеру, когда нода замолчала.
Вне подъезда нода молчит: нулевой поток на 10 Гц не даёт timeout 0.2 истечь, и канал
priority 15 вечно перебивает Nav2 (Depot Gate 2, 20.11: M2/M5/R1/R2/R3, 20/20 ``wz=0``).
Подъезд разрешён при живых родительском action и FollowPath. После завершения
FollowPath дерево может выполнять BackUp, Spin или Wait при живом родителе.
Замки руля (51 и 90) глушат подъезд так же, как Nav2.

Как нода отдаёт пол (#5482, ``yaw_at_goal.FloorHandover``). Поездка доехала (цель в допуске, FollowPath
SUCCEEDED, потолок, побег) — команда спускается к нулю пределами сглаживателя Nav2, и нода держит ноль, пока
поток Nav2 в ``/cmd_vel`` затухает: сглаживатель дотормаживает то, что контроллер считал под нашим полом, и без
этого хвост до 0.24 рад/с проходил на колёса (стенд HIL 11.12.2026). Nav2 уже командует движение (следующая
цель пришла сразу, recovery, защёлкнутый контроллер) — нода ведёт свою команду к его потоку и замолкает, когда
они сошлись: иначе через 0.2 с таймаута mux на колёса шла ступенька от нашего нуля до набранного сглаживателем
(чистый сим 12.12.2026: до 0.45 рад/с). Не дольше ``HANDOVER_CAP_S``. Поездку оборвали (отмена, срыв
FollowPath: ``cut_short``) — ровно один нулевой Twist и тишина, как раньше: пол сразу нужен recovery и «стоп».
Поток Nav2 нода берёт из-за ворот, по одному сообщению на такт и только пока пол у неё.

TF слушаем только у цели (#5301). Слушатель в Python разбирает каждое сообщение ``/tf``
(109 в секунду на роботе): пятая часть ядра Main Pi в покое, треть — в движении. Поза нужна
лишь там, где возможен захват, поэтому слушателя нет, пока нет живого FollowPath и пока до
хвоста плана заведомо далеко. «Далеко» нода узнаёт без позы. Дерево считает план один раз на
цель (#4682), и он начинается в позе робота; сколько робот с тех пор проехал, говорит колёсная
одометрия (``/diff_drive_controller/odom``, раз в полсекунды из-за ворот). До хвоста не меньше,
чем ``|начало плана → хвост|`` минус пройденное. Нет плана, нет свежей одометрии, план пришёл
раньше первого замера — слушаем, как раньше. При включении буфер чистится: старая поза не
сойдёт за нынешнюю.

Команда курса — через ограничитель (#5297, п. 2). Между этапами подъезда решение меняет знак
``angular.z`` за один такт (Depot 09.12: −0.6 → +0.6 рад/с, ``icp_odometry`` потерял кадр, курс
ушёл на 10.6°). ``TurnRamp`` меняет команду не быстрее ``FollowPath.acc_lim_theta`` и на такте
захвата стартует с угловой скорости шасси по колёсной одометрии: пол нода забирает у
контроллера на ходу. Одометрию у цели (пока слушаем TF) берём каждый такт, не раз в полсекунды.
Команда хода идёт через такой же ограничитель (#5482, ``DriveRamp``): разгон и торможение — пределы
сглаживателя Nav2 из того же файла, старт — со скорости хода шасси. Раньше подъезд брал пол командой
0.10 м/с сразу: стенд HIL 11.12.2026 — 32 и 37 скачков хода ≥ 0.05 м/с за проход Depot, все отсюда.

Упор (#5536, ``yaw_at_goal.StallWatch``). Команда подъезда идёт, а колёса стоят дольше ``STALL_AFTER_S``:
защита корпуса держит стоп, пока команда толкает в препятствие, и раньше подъезд толкал до потолка в 25 с
(стенд HIL 12.12.2026: точка цели в зоне стопа у стены, цель кончилась таймаутом). Упёрлись на ходу — ближе
не подъехать: курс цели с места, и цель принимает checker (xy в допуске с момента захвата). После этого хвост
для подъезда закрыт до конца поездки: второй заход только качал бы корпус у препятствия. Упёрлись и на довороте —
то же: пол отдаётся спуском, дальше решают контроллер и дерево. Упор помнится за хвостом плана, пока жива
поездка: после recovery подъезд тот же хвост не берёт.

Пол нода берёт не с первого такта (#5455): решение «ехать» должно продержаться ``ENGAGE_AFTER_TICKS``
тактов подряд. Конец FollowPath она узнаёт из темы статуса — бывает, тактом позже, чем контроллер принял
цель. На стенде со сглаживателем Nav2 в цепочке нода из-за этого брала пол на один такт у двух целей из
трёх: команда 0.10 м/с, ноль — и плавное торможение сглаживателя превращалось в рывок. Удержанная цель
и потолок времени считаются с первого такта, как раньше; откладывается только команда.
"""

from __future__ import annotations

import math
from typing import Callable, Optional

import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.callback_groups import CallbackGroup

from rob_box_nav_common.follow_path_halt import NAV_CMD_VEL_TOPIC, YAW_AT_GOAL_CMD_VEL_TOPIC
from rob_box_nav_common.message_gate import gated_callback_group
from rob_box_nav_common.tf_lookup import NoTransform, Tf2Lookup, TransformStale, stop_listening
from rob_box_teleop import yaw_at_goal as yag

PLAN_TOPIC = "/plan"
# Колёсная одометрия (50 Гц): та же, по которой защита корпуса судит о движении. Не /odom —
# тот публикует icp_odometry вместе с rtabmap.
ODOM_TOPIC = "/diff_drive_controller/odom"
MAP_FRAME = "map"
BASE_FRAME = "base_footprint"
# План старше этого далеко от хвоста — не цель. У цели planner замирает; порог не поднимаем.
PLAN_STALE_S = 2.0


def _yaw_quat(q) -> float:
    return yag.shortest_yaw(
        0.0,
        _atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)),
    )


def _atan2(y: float, x: float) -> float:
    import math

    return math.atan2(y, x)


def goal_from_plan(
    path,
    now_s: float,
    stale_s: float = PLAN_STALE_S,
    pose: Optional[tuple] = None,
    xy_tolerance_m: float = 0.0,
) -> Optional[tuple]:
    """Конец ``/plan`` как цель checker'а.

    Пустой или чужой кадр — не цель. План старше ``stale_s`` — не цель, кроме
    позы уже внутри xy-допуска хвоста: у цели planner замирает, подъезд ещё нужен.
    Далеко от старого хвоста путь не выдумываем.
    """
    poses = getattr(path, "poses", None) or []
    header = getattr(path, "header", None)
    frame = getattr(header, "frame_id", "")
    if not poses or frame != MAP_FRAME:
        return None
    last = poses[-1].pose
    tail = (float(last.position.x), float(last.position.y), _yaw_quat(last.orientation))
    stamp = getattr(header, "stamp", None)
    if stamp is not None and now_s - (stamp.sec + stamp.nanosec * 1e-9) > stale_s:
        if not yag.xy_inside(pose, tail, xy_tolerance_m):
            return None
    return tail


def plan_ends(path) -> Optional[tuple]:
    """``(начало, хвост)`` плана в кадре карты, иначе ``None``.

    Начало плана — поза робота на момент расчёта: ``planner_server`` берёт её сам. Возраст
    плана не важен: дерево считает его один раз на цель (#4682), и FollowPath едет по нему.
    """
    poses = getattr(path, "poses", None) or []
    header = getattr(path, "header", None)
    if not poses or getattr(header, "frame_id", "") != MAP_FRAME:
        return None
    first, last = poses[0].pose.position, poses[-1].pose.position
    return (float(first.x), float(first.y), 0.0), (float(last.x), float(last.y), 0.0)


class YawAtGoal:
    """Поза и удержанная цель → ``approach_at_goal`` → twist в ``/cmd_vel_yaw``.

    Не нода: параметры объявляет хозяин (``followpath_watchdog``), чтобы имя
    ``declare_parameter`` не повторилось. ``node`` — любой объект с
    ``create_subscription`` / ``create_publisher`` / ``create_timer`` / ``get_logger``.
    """

    def __init__(
        self,
        node,
        may_approach_goal: Callable[[], bool],
        cut_short: Callable[[], bool] = lambda: False,
        trip_alive: Callable[[], bool] = lambda: False,
    ) -> None:
        self._node = node
        self._may_approach_goal = may_approach_goal
        # Поездка ещё идёт (родительский action жив), хотя FollowPath сейчас нет: recovery между попытками.
        # Пока она жива, упор помнится за хвостом плана (#5536).
        self._trip_alive = trip_alive
        # Подъезд запрещён потому, что поездку оборвали (отмена, срыв FollowPath), а не потому, что она доехала:
        # тогда пол отдаётся одним нулём, без спуска и ожидания (#5482).
        self._cut_short = cut_short
        nav2 = self._load_nav2(str(node.get_parameter("nav2_params_file").value))
        self._xy, self._yaw, self._omega, self._max_v = yag.tolerances_from_nav2(nav2)
        self._turn_accel = yag.turn_accel_from_nav2(nav2)
        self._drive_accel, self._drive_decel = yag.drive_accel_from_nav2(nav2)
        self._tf_timeout = float(node.get_parameter("tf_timeout_s").value)
        self._wire(node)

    def _wire(self, node) -> None:
        import tf2_ros  # noqa: PLC0415 — TF нужен только живой ноде

        self._tf2 = tf2_ros
        self._buffer = tf2_ros.Buffer()
        # Боевой Tf2Lookup (Time/Duration), как map_pose/vision_hailo. Не lambda s: s:
        # tf2_ros.Buffer.lookup_transform ждёт Time, не float — иначе TypeError каждый тик
        # и /cmd_vel_yaw молчит (Depot 17.11 20:27Z, #4788 в образе, разворота нет).
        self._lookup = Tf2Lookup(self._buffer)
        self._tf_listener = None  # живёт только у цели, см. _listen (#5301)
        # Одометрия за воротами: одно свежее сообщение на открытие, 50 Гц поток узел не будит.
        self._odom_gate = gated_callback_group(CallbackGroup)
        self._odom_gate.open()
        node.create_subscription(Odometry, ODOM_TOPIC, self._on_odom, 1, callback_group=self._odom_gate)
        self._odom = None  # (x, y, скорость, когда) — последний замер колёсной одометрии
        self._odom_wz = 0.0  # угловая скорость того же замера, рад/с
        self._odom_vx = 0.0  # скорость хода того же замера со знаком, м/с
        # Поток Nav2 на входе mux (выход сглаживателя) — тоже за воротами: одно сообщение на такт и только
        # пока пол у подъезда. По нему нода решает, держать ли ноль после спуска (#5482).
        self._nav_gate = gated_callback_group(CallbackGroup)
        node.create_subscription(Twist, NAV_CMD_VEL_TOPIC, self._on_nav_cmd, 1, callback_group=self._nav_gate)
        self._nav_cmd = None  # (ход, курс, когда) — последняя команда Nav2 в /cmd_vel
        self._plan_origin = None  # (x, y) одометрии на момент прихода плана
        self._ticks = 0
        node.create_subscription(Path, PLAN_TOPIC, self._on_plan, 10)
        self._cmd_vel = node.create_publisher(Twist, YAW_AT_GOAL_CMD_VEL_TOPIC, 10)
        self._plan = None
        self._hold = None
        self._engaged_at = 0.0
        self._block_until = 0.0
        self._floor = False  # пол у mux: был наш Twist, последним сообщением обязан быть ноль
        self._wanted = 0  # сколько тактов подряд решение — ехать, а пол ещё не наш (#5455)
        self._reason = ""
        self._stage = yag.ApproachStage()
        self._stall = yag.StallWatch()
        self._blocked = None  # хвост, к которому ход закрыт упором: повторный захват — сразу курс с места (#5536)
        self._dead = None  # хвост, на котором упёрся и доворот: до конца поездки подъезд его не берёт
        rate = max(float(node.get_parameter("check_rate_hz").value), 1.0)
        self._odom_every = max(1, int(round(rate * yag.ODOM_SAMPLE_PERIOD_S)))
        self._ramp = yag.TurnRamp(self._turn_accel, 1.0 / rate)
        self._drive = yag.DriveRamp(self._drive_accel, self._drive_decel, 1.0 / rate)
        self._handover = yag.FloorHandover(self._drive, self._ramp)  # как пол возвращается mux (#5482)
        node.create_timer(1.0 / rate, self._tick)
        node.get_logger().info(
            f"#4694 финальный подъезд: xy≤{self._xy:.2f} м, yaw≤{self._yaw:.2f} рад, "
            f"w≤{self._omega:.2f} рад/с (изменение ≤{self._turn_accel:.2f} рад/с²), v≤{self._max_v:.2f} м/с "
            f"(разгон ≤{self._drive_accel:.2f}, торможение ≤{self._drive_decel:.2f} м/с²); "
            f"TF слушаю ближе {yag.listen_range_m(self._xy, self._max_v):.2f} м от хвоста плана"
        )

    def _load_nav2(self, path: str) -> dict:
        with open(path, encoding="utf-8") as handle:
            return yaml.safe_load(handle)

    def _on_plan(self, msg) -> None:
        self._plan = msg
        # Опора для пройденного пути: где одометрия застала робота в начале этого плана.
        odom = self._fresh_odom(self._now())
        self._plan_origin = None if odom is None else (odom[0], odom[1])

    def _on_odom(self, msg) -> None:
        position, twist = msg.pose.pose.position, msg.twist.twist
        speed = math.hypot(float(twist.linear.x), float(twist.linear.y))
        self._odom = (float(position.x), float(position.y), speed, self._now())
        self._odom_wz = float(twist.angular.z)
        self._odom_vx = float(twist.linear.x)

    def _on_nav_cmd(self, msg) -> None:
        self._nav_cmd = (float(msg.linear.x), float(msg.angular.z), self._now())

    def _fresh_odom(self, now: float) -> Optional[tuple]:
        """Последний замер одометрии, если он не старше ``ODOM_FRESH_S`` и не «из будущего»."""
        if self._odom is None or not 0.0 <= now - self._odom[3] <= yag.ODOM_FRESH_S:
            return None
        return self._odom

    def _sample_odom(self) -> None:
        """Пустить из-за ворот одно сообщение одометрии: раз в ``ODOM_SAMPLE_PERIOD_S``, у цели — каждый такт.

        У цели (слушатель TF включён) замер нужен свежим: с его угловой скорости стартует
        ограничитель команды курса, когда подъезд забирает пол (#5297, п. 2).
        """
        self._ticks += 1
        if self._tf_listener is not None or self._ticks % self._odom_every == 0:
            self._odom_gate.open()

    def odom_sample(self) -> Optional[tuple]:
        """Последний замер колёсной одометрии ``(x, y, время)`` или ``None``: им считает пройденное сторож продвижения
        к цели (#6753) — без второй подписки на поток 50 Гц."""
        return None if self._odom is None else (self._odom[0], self._odom[1], self._odom[3])

    def _turn_rate(self, now: float) -> Optional[float]:
        """Угловая скорость шасси по свежей колёсной одометрии, иначе ``None``."""
        return None if self._fresh_odom(now) is None else self._odom_wz

    def _drive_rate(self, now: float) -> Optional[float]:
        """Скорость хода шасси (со знаком) по свежей колёсной одометрии, иначе ``None``."""
        return None if self._fresh_odom(now) is None else self._odom_vx

    def _wheels(self, now: float) -> Optional[tuple]:
        """``(ход, курс)`` шасси по свежей колёсной одометрии, иначе ``None``: по ним судим об упоре (#5536)."""
        return None if self._fresh_odom(now) is None else (self._odom_vx, self._odom_wz)

    def _now(self) -> float:
        return self._node.get_clock().now().nanoseconds * 1e-9

    def _pose(self) -> Optional[tuple]:
        try:
            tf = self._lookup.latest(MAP_FRAME, BASE_FRAME, self._tf_timeout)
        except (NoTransform, TransformStale, ValueError):
            return None
        return (tf.translation[0], tf.translation[1], tf.yaw)

    def _far_from_tail(self, now: float) -> bool:
        """До хвоста плана заведомо далеко: захват невозможен, поза не нужна.

        Чего-то не знаем (плана, опоры, свежей одометрии) — не далеко: слушаем, как раньше.
        """
        ends = plan_ends(self._plan)
        odom = self._fresh_odom(now)
        if ends is None or odom is None or self._plan_origin is None:
            return False
        travelled = math.hypot(odom[0] - self._plan_origin[0], odom[1] - self._plan_origin[1])
        limit = yag.listen_range_m(self._xy, max(self._max_v, odom[2]))
        if self._tf_listener is not None:
            limit += yag.LISTEN_HYSTERESIS_M
        return yag.remaining_at_least_m(ends[0], ends[1], travelled) > limit

    def _listen(self, wanted: bool) -> None:
        """Слушатель TF есть, только пока нужна поза (#5301)."""
        if wanted == (self._tf_listener is not None):
            return
        if wanted:
            # В буфере — поза с прошлого раза. Без очистки первые тики, пока свежих
            # сообщений нет, приняли бы её за нынешнюю.
            self._buffer.clear()
            self._tf_listener = self._tf2.TransformListener(self._buffer, self._node)
            self._node.get_logger().info("#5301 цель близко — слушаю TF")
            return
        listener, self._tf_listener = self._tf_listener, None
        stop_listening(self._node, listener)
        self._node.get_logger().info("#5301 поза не нужна — TF не слушаю")

    def _forget(self, now: float, block: bool) -> None:
        """Цель больше не держим. ``block`` — потолок: столько тишины до нового захвата."""
        self._hold = None
        self._stage.forget()
        if block:
            self._block_until = now + yag.REENGAGE_COOLDOWN_S
        self._release()

    def _same_tail(self, remembered, tail) -> bool:
        return remembered is not None and not yag.goal_differs(
            remembered, tail, yag.GOAL_CHANGE_EPS_M, yag.GOAL_CHANGE_EPS_RAD
        )

    def _take(self, tail: tuple, now: float) -> None:
        self._hold = tail
        self._engaged_at = now
        self._stall.reset()
        if self._same_tail(self._blocked, tail):
            # К этому хвосту уже упирались (#5536): ход не пробуем, сразу курс цели с места.
            self._stage.give_up_driving(tail)

    def _capture(self, tail, pose, now: float) -> None:
        """Нет удержания — взять хвост, только если окно, кулдаун прошёл и хвост есть."""
        if self._hold is not None or tail is None:
            return
        if now < self._block_until or not yag.xy_inside(pose, tail, self._xy):
            return
        if self._same_tail(self._dead, tail):
            return  # на этом хвосте упёрся и доворот: до конца поездки подъезд молчит (#5536)
        self._take(tail, now)

    def _retarget(self, tail, now: float) -> None:
        """Свежий другой хвост — то, с чем сравнивает checker. Тот же хвост часы не сбрасывает."""
        if self._hold is None or tail is None:
            return
        if yag.goal_differs(
            self._hold, tail, yag.GOAL_CHANGE_EPS_M, yag.GOAL_CHANGE_EPS_RAD
        ):
            self._take(tail, now)

    def _within_bounds(self, pose, now: float) -> bool:
        """Потолок времени и радиус побега. False — тик закрыт, цель забыта."""
        if now - self._engaged_at > yag.ENGAGE_TIME_CAP_S:
            self._node.get_logger().warning(
                f"#4694 потолок {yag.ENGAGE_TIME_CAP_S:.0f} с — цель забыта, тишина"
            )
            self._forget(now, block=True)
            return False
        dist = yag.pose_distance(pose, self._hold)
        if dist > yag.ESCAPE_RADIUS_M:
            self._node.get_logger().warning(
                f"#4694 побег {dist:.2f} м > {yag.ESCAPE_RADIUS_M:.2f} — цель забыта"
            )
            self._forget(now, block=False)
            return False
        return True

    def _track(self, pose, now: float):
        """Удержать цель или отпустить. ``None`` — этот тик уже закрыт."""
        tail = goal_from_plan(self._plan, now, pose=pose, xy_tolerance_m=self._xy)
        self._capture(tail, pose, now)
        self._retarget(tail, now)
        if self._hold is None:
            self._stage.forget()
            self._release()
            return None
        if not self._within_bounds(pose, now):
            return None
        return self._hold

    def _tick(self) -> None:
        self._sample_odom()
        if self._floor:
            self._nav_gate.open()  # к следующему такту — свежая команда Nav2: по ней решается удержание нуля
        if not self._may_approach_goal():
            self._hold = None
            self._stage.forget()
            self._release(hard=self._cut_short(), nav_live=False)
            self._listen(False)
            if not self._trip_alive():
                self._blocked = self._dead = None  # поездка кончилась: к следующей препятствие могло уйти
            return
        now = self._now()
        if self._hold is None and self._far_from_tail(now):
            self._stage.forget()
            self._release()
            self._listen(False)
            return
        self._listen(True)
        pose = self._pose()
        if pose is None:
            self._release()  # цель не забываем: TF вернётся — доезжаем ту же
            return
        goal = self._track(pose, now)
        if goal is None:
            return
        self._step(pose, goal)

    def _step(self, pose, goal) -> None:
        step = self._stage.step(
            pose, goal, self._xy, self._yaw, self._max_v, self._omega
        )
        if step is None or step.done:
            if step is not None and step.reason == yag.COURSE_TAKEN_IN_PLACE:
                # После упора курс цели взят с места — подъезду здесь больше делать нечего. Если checker цель так и
                # не принял, второй заход только качал бы корпус у препятствия: стенд HIL 12.12.2026, курс цели
                # вдоль стены — доворот выносил позу из окна, DWB возвращал нос к точке, шесть кругов за 80 с.
                self._dead = goal
            self._hold = None
            self._stage.forget()
            self._release()
            return
        if not self._floor:
            # Пол берём, когда решение «ехать» продержалось несколько тактов: один такт — это запоздавший
            # статус FollowPath, а не застрявший контроллер (#5455).
            self._wanted += 1
            if self._wanted < yag.ENGAGE_AFTER_TICKS:
                return
            # Пол берём на ходу: обе команды стартуют с того, чем шасси едет сейчас (#5297, #5482).
            now = self._now()
            self._ramp.start(self._turn_rate(now))
            self._drive.start(self._drive_rate(now))
        self._handover.reset()  # отдача пола, если шла, отменена: подъезд снова едет
        command = (self._drive.step(step.vx), self._ramp.step(step.omega))
        self._publish(*command)
        self._log_reason(step, pose, goal)
        self._floor = True
        now = self._now()
        if self._stall.stalled(now, command, self._wheels(now)):
            self._on_stall(step, goal, now)

    def _on_stall(self, step, goal, now: float) -> None:
        """Команда идёт, колёса стоят ``STALL_AFTER_S`` (#5536). На ходу — курс с места; на довороте — отказ."""
        self._stall.reset()
        if step.vx != 0.0:
            self._node.get_logger().warning(
                f"#5536 упор на ходу ({step.reason}): {yag.STALL_AFTER_S:.0f} с команда идёт, колёса стоят — "
                "ближе не подъехать, беру курс цели с места"
            )
            self._blocked = goal
            self._stage.give_up_driving(goal)
            return
        self._node.get_logger().warning(
            f"#5536 упор на довороте ({step.reason}): {yag.STALL_AFTER_S:.0f} с команда идёт, колёса стоят — "
            "цель для подъезда закрыта до конца поездки"
        )
        self._dead = goal
        self._forget(now, block=False)

    def _log_reason(self, step, pose, goal) -> None:
        if step.reason == self._reason:
            return
        dist = yag.pose_distance(pose, goal)
        dyaw = yag.shortest_yaw(float(pose[2]), float(goal[2]))
        self._node.get_logger().info(
            f"#4694 {step.reason}: dist={dist:.3f} dyaw={dyaw:.3f} vx={step.vx:.2f} w={step.omega:.2f}"
        )
        self._reason = step.reason

    def _release(self, hard: bool = False, nav_live: bool = True) -> None:
        """Подъезд этим тактом не едет. Пол наш — отдать его mux; без пола — ни одного сообщения.

        Обычно — ``FloorHandover`` (#5482): спуск команды к нулю, ноль, пока сглаживатель Nav2 дотормаживает своё,
        или сведение команды с потоком Nav2, если тот уже едет; по сообщению за такт. ``nav_live`` — жив ли
        FollowPath (сюда приходят и при живом: цель в допуске, поза пропала, побег). ``hard`` — поездку оборвали:
        ровно один ноль этим же тактом.
        """
        self._wanted = 0
        self._stall.reset()
        if not self._floor:
            return
        if hard:
            self._publish(0.0, 0.0)
            self._drop_floor("поездку оборвали, один ноль")
            return
        now = self._now()
        command, given, how = self._handover.step(now, self._fresh_nav_cmd(now), nav_live)
        if command is not None:
            self._publish(*command)
        if not given:
            return
        if how.startswith("поток Nav2 не унялся"):
            self._node.get_logger().warning(
                f"#5482 {how} ({yag.HANDOVER_CAP_S:.1f} с) — пол отдаю как есть"
            )
        self._drop_floor(how)

    def _fresh_nav_cmd(self, now: float) -> Optional[tuple]:
        """Последняя команда Nav2 в ``/cmd_vel``, если она не старше ``STREAM_FRESH_S``; иначе поток молчит."""
        sample = self._nav_cmd
        if sample is None or not 0.0 <= now - sample[2] <= yag.STREAM_FRESH_S:
            return None
        return sample

    def _drop_floor(self, how: str) -> None:
        self._node.get_logger().info(f"#4694 финальный подъезд снят — {how}, дальше тишина, пол у Nav2")
        self._floor = False
        self._handover.reset()
        self._reason = ""

    def _publish(self, vx: float, omega: float) -> None:
        twist = Twist()
        twist.linear.x = float(vx)
        twist.angular.z = float(omega)
        self._cmd_vel.publish(twist)
