"""Сторож локализации (#5379, шаг 2) в ноде ``followpath_watchdog``: подписки, отмена целей, журнал.

Решение — ``rob_box_teleop.localization_guard`` (чистая логика). Здесь только ROS:

* ``/odom`` (``icp_odometry``) и ``/rtabmap/localization_pose`` — признаки живой локализации;
* закрыт — каждый такт, пока есть живая цель ``navigate_to_pose`` / ``navigate_through_poses`` / ``follow_path``:
  отмена всех целей этого action (``CancelGoal`` с нулевым ``goal_id`` — «все цели», не чаще ``cancel_period_s``)
  и ноль скорости от имени Nav2 (``HaltTwist``). Пульт и руль шлема не трогает.
* каждый переход (закрыт / открыт) — строка в журнал с причиной и защёлкнутое состояние в
  ``/navigation/localization_guard`` (``rob_box_nav_common.localization_guard_status``): по нему тул навигации
  говорит «потерял, где нахожусь на карте», а консоль показывает «НЕТ КАРТЫ».
"""

from __future__ import annotations

import time
from typing import Callable, Sequence

from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

from rob_box_nav_common import localization_guard_status as guard_status
from rob_box_teleop import followpath_orphan as fo
from rob_box_teleop import localization_guard as lg

ODOM_TOPIC = "/odom"
LOC_TOPIC = "/rtabmap/localization_pose"
#: Action, цели которых сторож снимает, пока локализации нет. FollowPath — тем же клиентом, что у сторожа сирот.
NAV_CANCEL_SERVICES = (
    ("navigate_to_pose", "/navigate_to_pose/_action/cancel_goal"),
    ("navigate_through_poses", "/navigate_through_poses/_action/cancel_goal"),
)

#: Причина закрытия на шине (``localization_guard_status``) — по коду причины решения.
WIRE_REASONS = {
    lg.REASON_START: guard_status.REASON_START,
    lg.REASON_ODOM_GAP: guard_status.REASON_ODOM,
    lg.REASON_LOC_GAP: guard_status.REASON_LOCALIZATION_POSE,
}

DEFAULTS = {
    "localization_guard_enabled": True,
    "localization_odom_gap_s": 0.5,
    "localization_loc_gap_s": 10.0,
    "localization_open_steady_s": 1.0,
    "localization_cancel_period_s": 1.0,
}


class LocalizationGuardRunner:
    """Сторож локализации внутри ноды. ``parents()`` — {action: [(goal_id, stamp, status)]}, ``follow()`` — то же
    для ``follow_path``; ``follow_cancel`` — клиент отмены ``follow_path``; ``halt`` — ``HaltTwist`` ноды."""

    def __init__(self, node, parents: Callable[[], dict], follow: Callable[[], Sequence], follow_cancel, halt) -> None:
        for name, default in DEFAULTS.items():
            node.declare_parameter(name, default)
        self._node = node
        self.enabled = bool(node.get_parameter("localization_guard_enabled").value)
        self._config = lg.GuardConfig(
            odom_gap_s=float(node.get_parameter("localization_odom_gap_s").value),
            loc_gap_s=float(node.get_parameter("localization_loc_gap_s").value),
            open_steady_s=float(node.get_parameter("localization_open_steady_s").value),
        )
        self._cancel_period = float(node.get_parameter("localization_cancel_period_s").value)
        self._parents = parents
        self._follow = follow
        self._follow_cancel = follow_cancel
        self._halt = halt
        self.state = lg.GuardState()
        self._last_cancel: dict = {}
        #: Настенные часы для времени на шине (подменяют тесты); ``since`` — когда наступило нынешнее состояние.
        self.wall = time.time
        self._since = self.wall()
        self._status_pub = None
        if not self.enabled:
            node.get_logger().info("#5379 сторож локализации выключен (localization_guard_enabled=false)")
            return
        node.create_subscription(Odometry, ODOM_TOPIC, self._on_odom, qos_profile_sensor_data)
        node.create_subscription(PoseWithCovarianceStamped, LOC_TOPIC, self._on_loc, 10)
        self._clients = {source: node.create_client(CancelGoal, srv) for source, srv in NAV_CANCEL_SERVICES}
        latched = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE
        )
        self._status_pub = node.create_publisher(String, guard_status.TOPIC, latched)
        self._publish_status()
        c = self._config
        node.get_logger().info(
            f"#5379 сторож локализации: закрыт, пока {ODOM_TOPIC} молчит дольше {c.odom_gap_s:g} с или {LOC_TOPIC} "
            f"дольше {c.loc_gap_s:g} с; открывается после {c.open_steady_s:g} с ровного {ODOM_TOPIC} и позы узла"
        )

    def _now(self) -> float:
        return self._node.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, _msg) -> None:
        self.state = lg.on_odom(self.state, self._now(), self._config)

    def _on_loc(self, _msg) -> None:
        self.state = lg.on_loc(self.state, self._now())

    def tick(self, now: float) -> None:
        if not self.enabled:
            return
        decision = lg.tick(self.state, now, self._config)
        self.state = decision.state
        log = self._node.get_logger()
        if decision.changed:
            self._since = self.wall()
            self._publish_status()
            if self.state.closed:
                log.warning(f"#5379 локализация мертва ({self.state.reason}): {decision.note} — цели навигации снимаю")
            else:
                log.info(f"#5379 {decision.note} — цели навигации снова можно")
        if self.state.closed:
            self._cancel_live_goals(now)

    def _publish_status(self) -> None:
        """Защёлкнутое состояние сторожа: закрыт ли и почему, с какого момента (настенные часы)."""
        message = String()
        message.data = guard_status.payload(
            self.state.closed, WIRE_REASONS.get(self.state.reason, self.state.reason), self.wall(), self._since
        )
        self._status_pub.publish(message)

    def _cancel_live_goals(self, now: float) -> None:
        live = {
            source: [gid for gid, _, status in goals if status in fo.FOLLOW_ACTIVE]
            for source, goals in self._parents().items()
        }
        live["follow_path"] = [gid for gid, _, status in self._follow() if status in fo.FOLLOW_ACTIVE]
        clients = dict(self._clients, follow_path=self._follow_cancel)
        halted = False
        for source, goal_ids in live.items():
            if not goal_ids:
                continue
            if not halted:
                self._halt.publish()
                halted = True
            if now - self._last_cancel.get(source, float("-inf")) < self._cancel_period:
                continue
            client = clients.get(source)
            if client is None or not client.service_is_ready():
                self._node.get_logger().warning(f"#5379 {source}: отмена недоступна, цели {goal_ids} — повтор")
                continue
            self._last_cancel[source] = now
            client.call_async(CancelGoal.Request())  # нулевой goal_id и штамп — «все цели» этого action
            self._node.get_logger().warning(
                f"#5379 {source}: локализации нет ({self.state.reason}) — отмена всех целей {goal_ids}, ноль скорости"
            )
