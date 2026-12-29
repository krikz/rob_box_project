"""docking_zone — стена за станцией не преграда, пока робота ведёт на неё сервер стыковки (#6302). Решает без ROS.

Робот встаёт на станцию задом, а станция стоит у стены. Для сторожа корпуса стена в коридоре хода — стоп с 0.20 м, и до
контактов он не доезжал: в симе 29.12.2026 со сторожем стыковка у стены не проходит, без него — 10 из 10 (Буран).

Правило. Сервер стыковки (``opennav_docking``) сам говорит, где робот будет стоять. Всё, что за задним краем робота,
стоящего там, — стена и станция: дальше этой черты он не едет, и задеть их ему нечем. Всё, что ближе черты, — нога,
коробка, кот — останавливает как обычно.

Режима нет, и сторож работает по обычным правилам, если:

* сервер не ведёт: ``DockRobot.Feedback.state`` не 3 (``CONTROLLING``) и не 4 (``WAIT_FOR_CHARGE``) или отклика нет
  дольше ``fresh_s``;
* места стоянки нет, оно только что прыгнуло или по нему не считается TF;
* робот едет или его ведут быстрее ``top_speed_mps``: сервер так не ездит, командует кто-то другой;
* место стоянки не позади, далеко, сбоку или под углом — или робот уже проехал его: станция не там, где думает сервер.

Ошибка места или застывший TF стену не прячут: черта считается от того же места, и стена, оказавшаяся ближе неё, снова
преграда — робот встанет раньше станции, а не позже.

Дальномеры у пола (``floor_points``) видят и саму станцию: она ниже лидара и уходит под робота. Для их точек вырезан ещё
её контур по высоту станции: кот на ней выше и остаётся преградой, а тапок на ней сторож не отличит от станции.

Буфер TF на ``/tf`` стоит Main Pi десятой доли ядра (#5301), поэтому слушатель живёт только во время заезда.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Optional, Tuple, Union

import numpy as np

from rob_box_nav_common.tf_lookup import NoTransform, RigidTransform, Tf2Lookup, TransformStale, stop_listening

from rob_box_teleop.proximity import Body

FEEDBACK_TOPIC = "/dock_robot/_action/feedback"
#: Место стоянки, к которому сервер ведёт ``base_frame``, — пишет его сам, пока ведёт (``SimpleChargingDock``).
POSE_TOPIC = "/dock_pose"
#: ``DockRobot.Feedback.state``: ищет станцию; ведёт робота к контактам; ждёт заряда.
PERCEPTION, CONTROLLING, WAIT_FOR_CHARGE = 2, 3, 4
LEADING = (CONTROLLING, WAIT_FOR_CHARGE)


@dataclass(frozen=True)
class Rules:
    """Числа режима.

    Станции в железе ещё нет, контур — с эскиза 29.12.2026: под робота до x 0.103, вбок 0.10, верх 0.098 м.
    """

    #: Отклик сервера старше этого — он робота не ведёт, с.
    fresh_s: float = 1.0
    #: Сервер ведёт на 0.05–0.15 м/с.
    top_speed_mps: float = 0.2
    #: Место стоянки не дальше этого, не дальше вбок и не под большим углом, м и рад.
    reach_m: float = 2.0
    aside_m: float = 0.3
    turn_rad: float = math.radians(30.0)
    #: На сколько робот может проехать место стоянки, м.
    past_m: float = 0.05
    #: Черта — за задним краем стоящего робота на столько, м, и на столько шире корпуса с каждого бока.
    line_m: float = 0.02
    side_m: float = 0.20
    #: Место стоянки прыгнуло дальше этого — ждём, пока простоит ``steady_s``.
    jump_m: float = 0.10
    jump_rad: float = math.radians(10.0)
    steady_s: float = 0.5
    #: Контур станции для дальномеров у пола, м, с запасом на их шум.
    station_front_m: float = 0.13
    station_half_m: float = 0.13
    station_top_m: float = 0.14


@dataclass(frozen=True)
class Berth:
    """Место стоянки в нынешнем ``base_footprint``: где окажется его начало и с каким курсом."""

    x: float
    y: float
    yaw: float

    def seen_from(self, points: np.ndarray) -> np.ndarray:
        """Точки ``(n, 2)`` в осях робота, который уже стоит на станции."""
        cos, sin = math.cos(self.yaw), math.sin(self.yaw)
        return (points - (self.x, self.y)) @ np.array([[cos, -sin], [sin, cos]])


@dataclass(frozen=True)
class NoBerth:
    """Режима нет: почему и с какими числами. Пустая причина — сервер робота не ведёт."""

    why: str = ""
    numbers: str = ""


def berth_of(frame: RigidTransform, x: float, y: float, yaw: float) -> Berth:
    """Место стоянки ``(x, y, yaw)`` из кадра сервера; ``frame`` — ``base_footprint`` ← этот кадр.

    При заезде задом сервер пишет курс на станцию, а робот встаёт к ней спиной. Из двух встречных курсов верен тот, что
    ближе к нынешнему: разворачиваться на станции роботу некуда."""
    at_x, at_y, _ = frame.apply((x, y, 0.0))
    turn = math.remainder(frame.yaw + yaw, math.tau)
    if abs(turn) > math.pi / 2:
        turn = math.remainder(turn + math.pi, math.tau)
    return Berth(at_x, at_y, turn)


def is_behind(berth: Berth, rules: Rules) -> bool:
    """Место стоянки там, куда робот сейчас сдаёт задом."""
    return (
        -rules.reach_m <= berth.x <= rules.past_m
        and abs(berth.y) <= rules.aside_m
        and abs(berth.yaw) <= rules.turn_rad
    )


def beyond_the_line(body: Body, berth: Berth, points: np.ndarray, rules: Rules) -> np.ndarray:
    """Какие точки ``(n, 2)`` лежат за задним краем робота, стоящего на станции."""
    along, across = berth.seen_from(points).T
    return (
        (along < body.x_min - rules.line_m)
        & (across > body.y_min - rules.side_m)
        & (across < body.y_max + rules.side_m)
    )


def on_the_station(berth: Berth, points: np.ndarray, heights: np.ndarray, rules: Rules) -> np.ndarray:
    """Какие точки у пола — сама станция: внутри её контура и не выше её."""
    along, across = berth.seen_from(points).T
    return (along < rules.station_front_m) & (np.abs(across) < rules.station_half_m) & (heights < rules.station_top_m)


class DockWatch:
    """Сервер стыковки глазами сторожа: ведёт ли он робота и куда."""

    def __init__(self, node: Any, feedback_type: Any, base_frame: str, body: Body, rules: Rules = Rules()) -> None:
        from geometry_msgs.msg import PoseStamped  # noqa: PLC0415

        self._node = node
        self._base_frame = base_frame
        self._body = body
        self.rules = rules
        self._goal: Optional[bytes] = None
        self._state = 0
        self._told_at = -math.inf
        #: Кадр сервера и место стоянки в нём; с какого момента оно не прыгает.
        self._pose: Optional[Tuple[str, float, float, float]] = None
        self._steady_since = math.inf
        self._listener: Any = None
        self._tf: Optional[Tf2Lookup] = None
        #: О чём журнал уже знает: ``None`` — режим включён, иначе причина, по которой его нет.
        self._logged: Optional[str] = ""
        node.create_subscription(feedback_type, FEEDBACK_TOPIC, self._on_feedback, 10)
        node.create_subscription(PoseStamped, POSE_TOPIC, self._on_pose, 10)

    def clear(
        self,
        now: float,
        vel: Tuple[float, float],
        cmd: Optional[Tuple[float, float]],
        scan: np.ndarray,
        low: np.ndarray,
        heights: np.ndarray,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Точки лидара и точки у пола без стены за станцией и самой станции; режима нет — как были."""
        berth = self._berth(now, vel, cmd)
        self._tell(berth)
        if isinstance(berth, NoBerth):
            return scan, low
        station = on_the_station(berth, low, heights, self.rules)
        return (
            scan[~beyond_the_line(self._body, berth, scan, self.rules)],
            low[~(station | beyond_the_line(self._body, berth, low, self.rules))],
        )

    def _berth(
        self, now: float, vel: Tuple[float, float], cmd: Optional[Tuple[float, float]]
    ) -> Union[Berth, NoBerth]:
        if now - self._told_at > self.rules.fresh_s:
            self._stop_tf()
            return NoBerth()
        if self._state not in LEADING:
            return NoBerth()
        speed = max(abs(vel[0]), 0.0 if cmd is None else abs(cmd[0]))
        if speed > self.rules.top_speed_mps:
            return NoBerth("робот едет быстрее, чем водит сервер", f"{speed:.2f} м/с")
        if self._pose is None or now - self._steady_since < self.rules.steady_s:
            return NoBerth("место стоянки не устоялось")
        frame, x, y, yaw = self._pose
        try:
            berth = berth_of(self._tf.latest(self._base_frame, frame, 0.0), x, y, yaw)
        except (NoTransform, TransformStale) as exc:
            return NoBerth(f"нет TF {self._base_frame} ← {frame}", str(exc))
        if not is_behind(berth, self.rules):
            return NoBerth(
                "место стоянки не позади", f"{berth.x:+.2f} {berth.y:+.2f} м, {math.degrees(berth.yaw):+.0f}°"
            )
        return berth

    def _on_feedback(self, msg: Any) -> None:
        goal = bytes(msg.goal_id.uuid)
        if goal != self._goal:  # новый заезд: место стоянки прошлого ему не указ
            self._goal, self._pose = goal, None
        self._state = int(msg.feedback.state)
        self._told_at = self._node._now()
        if self._state >= PERCEPTION:
            self._start_tf()

    def _on_pose(self, msg: Any) -> None:
        at, turn = msg.pose.position, msg.pose.orientation
        yaw = RigidTransform((0.0, 0.0, 0.0), (turn.x, turn.y, turn.z, turn.w)).yaw
        now, was = (msg.header.frame_id, float(at.x), float(at.y), yaw), self._pose
        if (
            was is None
            or was[0] != now[0]
            or math.hypot(now[1] - was[1], now[2] - was[2]) > self.rules.jump_m
            or abs(math.remainder(now[3] - was[3], math.tau)) > self.rules.jump_rad
        ):
            self._steady_since = self._node._now()
        self._pose = now

    def _start_tf(self) -> None:
        if self._listener is not None:
            return
        import tf2_ros  # noqa: PLC0415 - TF нужен только живой ноде

        buffer = tf2_ros.Buffer()
        self._listener = tf2_ros.TransformListener(buffer, self._node)
        self._tf = Tf2Lookup(buffer)

    def _stop_tf(self) -> None:
        if self._listener is not None:
            stop_listening(self._node, self._listener)
            self._listener = self._tf = None

    def _tell(self, berth: Union[Berth, NoBerth]) -> None:
        """В журнал — только перемены: где место стоянки и почему режима нет, хотя сервер ведёт."""
        why = berth.why if isinstance(berth, NoBerth) else None
        if why == self._logged:
            return
        self._logged = why
        if why is None:
            self._node.get_logger().info(
                f"🛡️ стыковка: место стоянки в {-berth.x:.2f} м позади, стена и станция за ним — не преграда"
            )
        elif why:
            numbers = f" ({berth.numbers})" if berth.numbers else ""
            self._node.get_logger().warning(f"🛡️ стыковка: {why}{numbers} — стена за станцией преграда, как обычно")
        else:
            self._node.get_logger().info("🛡️ сервер стыковки робота не ведёт — обычные правила")


def connect(node: Any, base_frame: str, body: Body) -> Optional[DockWatch]:
    """Режим стыковки, если в образе есть сообщения Nav2; нет их — ``None``, сторож живёт по обычным правилам."""
    try:
        from nav2_msgs.action import DockRobot  # noqa: PLC0415
    except ImportError as exc:
        node.get_logger().info(f"🛡️ режима стыковки нет: {exc}")
        return None
    return DockWatch(node, DockRobot.Impl.FeedbackMessage, base_frame, body)
