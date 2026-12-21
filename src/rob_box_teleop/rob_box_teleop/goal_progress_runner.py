"""Сторож продвижения к цели (#6753, шаг 2) в ноде ``followpath_watchdog``: подписки, отмена цели, журнал, причина.

Решение — ``rob_box_teleop.goal_progress`` (чистая логика, ряды сима и пороги — там). Здесь только ROS:

* ``/plan`` — длина нового плана. С его приходом счёт пройденного начинается заново. План, пришедший раньше, чем
  принята цель, — от прошлой поездки, не считается;
* колёсная одометрия — замеры подъезда к цели (``YawAtGoal.odom_sample``): он и так берёт
  ``/diff_drive_controller/odom`` из-за ворот раз в 0.5 с (#5301), вторая подписка на поток 50 Гц не нужна.
  Пройденное — сумма отрезков между замерами;
* остаток = длина плана − пройдено с его прихода (не меньше нуля). TF не нужен: слушатель TF в Python съедает треть
  ядра Main Pi в движении (#5301). На записанных рядах сима оценка по одометрии даёт тот же итог, что остаток от позы:
  37 честных целей — ни одного срабатывания, цель за стеной — снята на 36–155-й секунде вместо 200-й;
* цель — последняя живая ``navigate_to_pose``. ``navigate_through_poses`` не трогаем: там путь через точки. Цель
  слежения (#6036, дерево ``follow_person.xml``) тоже не судим: тул ведёт её точкой в ``/goal_update`` за человеком,
  она сама не завершается, и остаток до неё не обязан сокращаться (человек стоит — остаток около нуля, идёт — держится
  на дистанции слежения). Признак — пришедший после приёма цели ``/goal_update``: туда пишет только слежение.

Сработало (один раз на цель) — ноль скорости от имени Nav2 (``HaltTwist``), отмена целей ``navigate_to_pose``
(нулевой ``goal_id`` — «все цели», как у сторожа локализации), строка ``#6753`` в журнал и защёлкнутое срабатывание в
``/navigation/goal_progress`` (``rob_box_nav_common.goal_progress_status``): по нему тул навигации отличит «цель снял
сторож продвижения» от «движение отменили».
"""

from __future__ import annotations

import math
import time
from typing import Callable, Optional

from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from rob_box_nav_common import goal_progress_status as progress_status
from rob_box_teleop import followpath_orphan as fo
from rob_box_teleop import goal_progress as gp

PLAN_TOPIC = "/plan"
#: Точка цели слежения (``GoalUpdater`` в ``follow_person.xml``; пишет ``rob_box_mcp_tools.tools.follow``).
GOAL_UPDATE_TOPIC = "/goal_update"
NAV_TO_POSE = "navigate_to_pose"
NAV_TO_POSE_CANCEL_SRV = "/navigate_to_pose/_action/cancel_goal"

DEFAULTS = {
    "goal_progress_enabled": True,
    "goal_progress_patience_s": gp.ProgressConfig.patience_s,
    "goal_progress_margin_m": gp.ProgressConfig.margin_m,
    "goal_progress_jump_m": gp.ProgressConfig.jump_m,
    "goal_progress_jump_window_s": gp.ProgressConfig.jump_window_s,
    "goal_progress_max_forgiven_jumps": gp.ProgressConfig.max_forgiven_jumps,
}


def path_length(points) -> float:
    """Длина ломаной по точкам ``(x, y)``, м."""
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


class GoalProgressRunner:
    """Сторож продвижения внутри ноды.

    ``parents()`` — {action: [(goal_id, stamp, status)]}; ``halt`` — ``HaltTwist`` ноды; ``odom_sample()`` — последний
    замер колёсной одометрии ``(x, y, время)`` или ``None``.
    """

    def __init__(self, node, parents: Callable[[], dict], halt, odom_sample: Callable[[], Optional[tuple]]) -> None:
        for name, default in DEFAULTS.items():
            node.declare_parameter(name, default)
        self._node = node
        self.enabled = bool(node.get_parameter("goal_progress_enabled").value)
        self._config = gp.ProgressConfig(
            patience_s=float(node.get_parameter("goal_progress_patience_s").value),
            margin_m=float(node.get_parameter("goal_progress_margin_m").value),
            jump_m=float(node.get_parameter("goal_progress_jump_m").value),
            jump_window_s=float(node.get_parameter("goal_progress_jump_window_s").value),
            max_forgiven_jumps=int(node.get_parameter("goal_progress_max_forgiven_jumps").value),
        )
        self._parents = parents
        self._halt = halt
        self._odom_sample = odom_sample
        self.state = gp.ProgressState()
        #: Последний план: (время прихода по часам ноды, длина, м); пройдено с его прихода, последний замер (x, y).
        self._plan: Optional[tuple] = None
        self._travelled = 0.0
        self._last_sample: Optional[tuple] = None
        self._pending_cancel: Optional[str] = None
        #: Последний ``/goal_update`` по часам ноды и цель, признанная целью слежения (о ней — одна строка журнала).
        self._goal_update_at: Optional[float] = None
        self._following: Optional[str] = None
        #: Настенные часы для времени на шине (подменяют тесты).
        self.wall = time.time
        self._client = None
        self._status_pub = None
        if not self.enabled:
            node.get_logger().info("#6753 сторож продвижения к цели выключен (goal_progress_enabled=false)")
            return
        node.create_subscription(Path, PLAN_TOPIC, self._on_plan, 10)
        node.create_subscription(PoseStamped, GOAL_UPDATE_TOPIC, self._on_goal_update, 10)
        self._client = node.create_client(CancelGoal, NAV_TO_POSE_CANCEL_SRV)
        latched = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE
        )
        self._status_pub = node.create_publisher(String, progress_status.TOPIC, latched)
        c = self._config
        node.get_logger().info(
            f"#6753 сторож продвижения к цели: {NAV_TO_POSE} снимается, если путь до цели не стал короче на "
            f"{c.margin_m:g} м за {c.patience_s:g} с (скачок плана ≥ {c.jump_m:g} м прощается, пока их за "
            f"{c.jump_window_s:g} с не больше {c.max_forgiven_jumps})"
        )

    def _now(self) -> float:
        return self._node.get_clock().now().nanoseconds * 1e-9

    def _on_plan(self, msg) -> None:
        points = [(float(p.pose.position.x), float(p.pose.position.y)) for p in msg.poses]
        if not points:
            return
        self._plan = (self._now(), path_length(points))
        self._travelled = 0.0

    def _on_goal_update(self, _msg) -> None:
        self._goal_update_at = self._now()

    def _is_followed(self, goal: tuple) -> bool:
        """Цель слежения: после её приёма приходил ``/goal_update``."""
        if self._goal_update_at is None or self._goal_update_at < goal[1] - 0.5:
            return False
        if self._following != goal[0]:
            self._following = goal[0]
            self._node.get_logger().info(
                f"#6753 {NAV_TO_POSE} {goal[0]}: цель слежения ({GOAL_UPDATE_TOPIC}) — продвижение не сужу"
            )
        return True

    def _take_odom(self) -> None:
        """Новый замер одометрии (по времени замера) — к пройденному отрезок от прошлого."""
        sample = self._odom_sample()
        if sample is None or (self._last_sample is not None and sample[2] == self._last_sample[2]):
            return
        if self._last_sample is not None:
            self._travelled += math.dist(self._last_sample[:2], sample[:2])
        self._last_sample = sample

    def _live_goal(self) -> Optional[tuple]:
        """Последняя принятая живая цель ``navigate_to_pose``: ``(goal_id, stamp)`` или ``None``."""
        goals = self._parents().get(NAV_TO_POSE, [])
        live = [(gid, stamp) for gid, stamp, status in goals if status in fo.FOLLOW_ACTIVE]
        return max(live, key=lambda goal: goal[1]) if live else None

    def remaining(self, goal_stamp: float) -> Optional[float]:
        """Остаток пути до цели, м: длина плана этой цели минус пройденное с его прихода.

        Плана этой цели ещё нет — ``None``.
        """
        if self._plan is None or self._plan[0] < goal_stamp - 0.5:
            return None
        return max(0.0, self._plan[1] - self._travelled)

    def tick(self, now: float) -> None:
        if not self.enabled:
            return
        goal = self._live_goal()
        if goal is None:
            self._last_sample = None
            self._pending_cancel = None
            return
        self._take_odom()
        if self._pending_cancel is not None:
            self._cancel(self._pending_cancel)
            return
        if self._is_followed(goal):
            return
        decision = gp.update(self.state, goal[0], now, self.remaining(goal[1]), self._config)
        self.state = decision.state
        if decision.stalled:
            self._halt.publish()
            self._node.get_logger().warning(f"#6753 {NAV_TO_POSE} {goal[0]}: {decision.note} — цель снимаю")
            self._publish_status(goal[0], now)
            self._cancel(goal[0])

    def _publish_status(self, goal_id: str, now: float) -> None:
        state = self.state
        message = String()
        message.data = progress_status.payload(
            goal_id,
            state.previous_m if state.previous_m is not None else math.nan,
            state.best_m if state.best_m is not None else math.nan,
            now - state.best_at if state.best_at is not None else math.nan,
            f"путь до цели не сокращается {now - state.best_at:.0f} с",
            self.wall(),
        )
        self._status_pub.publish(message)

    def _cancel(self, goal_id: str) -> None:
        if not self._client.service_is_ready():
            self._pending_cancel = goal_id
            self._node.get_logger().warning(f"#6753 {NAV_TO_POSE}: отмена недоступна, цель {goal_id} — повтор")
            return
        self._pending_cancel = None
        self._client.call_async(CancelGoal.Request())  # нулевой goal_id и штамп — «все цели» этого action
