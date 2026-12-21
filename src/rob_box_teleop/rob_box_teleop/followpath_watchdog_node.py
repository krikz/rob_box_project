"""followpath_watchdog_node — сторож «сирот» FollowPath для любого источника цели (#4458).

Тонкая нода (контейнер ``followpath-watchdog`` на образе teleop). Решает всё ``followpath_orphan.decide``:
нода подаёт туда статусы родительских action и ``/follow_path/_action/status`` и время.

Родитель — action, из которого дерево bt_navigator зовёт FollowPath. Голос, Quest и HIL-цель
``NavigateToPose`` и полоса HIL ``NavigateThroughPoses`` идут одним правилом: код не различает клиента.
Там же финальный подъезд к цели (#4694, ``YawAtGoal``): держит цель, едет, twist в ``/cmd_vel_yaw``.

Срабатывание — как у тулов навигации (#4456): отмена цели ``controller_server`` через
``/follow_path/_action/cancel_goal`` (по ``goal_id``) и нулевой ``Twist`` от имени Nav2 — в ``/cmd_vel``, а когда
в цепочке сглаживатель Nav2, на его вход (``rob_box_nav_common.follow_path_halt.HaltTwist``, #5455).
Каждое срабатывание пишется в журнал с ``goal_id`` и временем.
Выход по SIGTERM (``docker stop``) — чистый: нода запускается без ``ros2 run`` и сама ловит SIGTERM.

Там же сторож продвижения к цели (#6753, ``goal_progress_runner``): путь до цели ``navigate_to_pose`` не
сокращается 30 с (цель за увиденной стеной) — цель снимается, а не бродит до срока клиента.

Там же сторож локализации (#5379, шаг 2, ``localization_guard_runner``): пока ``/odom`` или поза узла карты
молчат, цели навигации снимаются — робот не едет по карте, на которой себя не знает.
"""

from __future__ import annotations

import signal

import rclpy
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from rob_box_nav_common.follow_path_halt import FOLLOW_PATH_CANCEL_SRV, HaltTwist
from rob_box_teleop import followpath_orphan as fo
from rob_box_teleop.ros_exit import shutdown_rclpy
from rob_box_teleop.goal_progress_runner import GoalProgressRunner
from rob_box_teleop.localization_guard_runner import LocalizationGuardRunner
from rob_box_teleop.yaw_at_goal_node import YawAtGoal

#: Action, из которых дерево зовёт FollowPath. Новый источник — строка сюда, не новая ветка правила.
PARENT_STATUS_TOPICS = (
    ("navigate_to_pose", "/navigate_to_pose/_action/status"),
    ("navigate_through_poses", "/navigate_through_poses/_action/status"),
)
FOLLOW_STATUS_TOPIC = "/follow_path/_action/status"
#: Поездку оборвали: отмена («стоп», новая цель) или срыв контроллера. Не «доехала» (SUCCEEDED).
CUT_SHORT = frozenset({fo.STATUS_CANCELING, fo.STATUS_CANCELED, fo.STATUS_ABORTED})

_DEFAULTS = {
    "orphan_timeout_s": 1.5,
    "check_rate_hz": 10.0,
    # #4694: разворот у цели. Файл — тот же, что у Nav2 (том ./config).
    "nav2_params_file": "/config/nav2/nav2_params.yaml",
    "tf_timeout_s": 0.05,
}


def _uuid_hex(goal_info) -> str:
    return bytes(bytearray(int(b) for b in goal_info.goal_id.uuid)).hex()


def _stamp_s(goal_info) -> float:
    return goal_info.stamp.sec + goal_info.stamp.nanosec * 1e-9


def _goals(msg) -> list:
    return [(_uuid_hex(s.goal_info), _stamp_s(s.goal_info), int(s.status)) for s in msg.status_list]


def latest_status(goals) -> int | None:
    """Статус цели, принятой позже всех (``(goal_id, время приёма, статус)``); целей нет — ``None``."""
    return max(goals, key=lambda goal: goal[1])[2] if goals else None


class FollowPathWatchdogNode(Node):
    def __init__(self) -> None:
        super().__init__("followpath_watchdog")
        for name, default in _DEFAULTS.items():
            self.declare_parameter(name, default)
        self._timeout = float(self.get_parameter("orphan_timeout_s").value)
        rate = float(self.get_parameter("check_rate_hz").value)

        self._state = fo.WatchState()
        self._parents: dict = {source: [] for source, _ in PARENT_STATUS_TOPICS}
        self._follow: list = []
        self._follow_infos: dict = {}  # goal_id (hex) -> GoalInfo для запроса отмены

        # QoS статусов action: transient_local — поздний подписчик сразу получает последние статусы.
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        for source, topic in PARENT_STATUS_TOPICS:
            self.create_subscription(
                GoalStatusArray,
                topic,
                lambda msg, src=source: self._on_parent(src, msg),
                qos,
            )
        self.create_subscription(GoalStatusArray, FOLLOW_STATUS_TOPIC, self._on_follow, qos)
        self._cancel_client = self.create_client(CancelGoal, FOLLOW_PATH_CANCEL_SRV)
        self._halt_twist = HaltTwist(self, Twist)
        self.create_timer(1.0 / max(rate, 1.0), self._tick)
        self._yaw = YawAtGoal(self, self._may_approach_goal, self._approach_cut_short, self._trip_alive)
        # #5379 шаг 2: нет живой локализации — цели навигации снимаются (тот же такт, те же статусы и отмена).
        self._loc_guard = LocalizationGuardRunner(
            self, lambda: self._parents, lambda: self._follow, self._cancel_client, self._halt_twist
        )
        # #6753: путь до цели navigate_to_pose не сокращается (цель за стеной) — цель снимается раньше срока клиента.
        self._progress = GoalProgressRunner(self, lambda: self._parents, self._halt_twist, self._yaw.odom_sample)
        sources = ", ".join(source for source, _ in PARENT_STATUS_TOPICS)
        self.get_logger().info(f"#4458 сторож сирот FollowPath: orphan_timeout_s={self._timeout} источники={sources}")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_parent(self, source: str, msg) -> None:
        self._parents[source] = _goals(msg)

    def _on_follow(self, msg) -> None:
        self._follow = _goals(msg)
        self._follow_infos = {_uuid_hex(s.goal_info): s.goal_info for s in msg.status_list}

    def _trip_alive(self) -> bool:
        """Родительский action жив: поездка идёт, даже если FollowPath сейчас нет (recovery между попытками)."""
        return any(status in fo.FOLLOW_ACTIVE for goals in self._parents.values() for _, _, status in goals)

    def _may_approach_goal(self) -> bool:
        # Для управления подходят ACCEPTED/EXECUTING. Сторож считает живым и CANCELING.
        return self._trip_alive() and any(status in fo.FOLLOW_ACTIVE for _, _, status in self._follow)

    def _approach_cut_short(self) -> bool:
        """Подъезд больше не разрешён, потому что поездку оборвали, а не потому, что она доехала (#5482).

        Оборвали — последний по времени приёма FollowPath или родитель в CANCELING, CANCELED либо ABORTED:
        «стоп», новая цель или срыв контроллера, за которым дерево начнёт recovery. Тогда подъезд отдаёт пол
        одним нулём сразу; доехавшую поездку (SUCCEEDED) он снимает спуском.
        """
        parents = [goal for goals in self._parents.values() for goal in goals]
        return latest_status(parents) in CUT_SHORT or latest_status(self._follow) in CUT_SHORT

    def _tick(self) -> None:
        now = self._now()
        self._loc_guard.tick(now)
        self._progress.tick(now)
        parents = tuple((source, goals) for source, goals in self._parents.items())
        decision = fo.decide(self._state, now, parents, self._follow, self._timeout)
        if decision.cancel and not self._cancel_client.service_is_ready():
            self.get_logger().warning("#4458 сирота есть, но cancel_goal controller_server недоступен — повтор")
            return  # состояние не меняем: попробуем на следующем такте
        self._state = decision.state
        for goal_id in decision.cancel:
            self._halt(goal_id, now, decision)

    def _halt(self, goal_id: str, now: float, decision: fo.Decision) -> None:
        parent_status = fo.STATUS_NAMES.get(decision.parent_status, decision.parent_status)
        request = CancelGoal.Request()
        request.goal_info = self._follow_infos[goal_id]
        future = self._cancel_client.call_async(request)
        future.add_done_callback(lambda f, g=goal_id: self._on_cancel_done(g, f))
        zero_topic = self._halt_twist.publish()
        self.get_logger().warning(
            f"#4458 сирота FollowPath goal_id={goal_id} t={now:.3f}: "
            f"{decision.parent_source} {decision.parent_goal} в {parent_status} дольше {self._timeout} с "
            f"— отмена follow_path и ноль в {zero_topic}"
        )

    def _on_cancel_done(self, goal_id: str, future) -> None:
        try:
            code = future.result().return_code
        except Exception as exc:  # noqa: BLE001 - отмена вторична, журнал важнее
            self.get_logger().error(f"#4458 cancel_goal goal_id={goal_id}: сбой вызова: {exc}")
            return
        self.get_logger().info(f"#4458 cancel_goal goal_id={goal_id}: return_code={code}")
        self._halt_twist.publish()


def _raise_keyboard_interrupt(signum, frame) -> None:
    raise KeyboardInterrupt


def exit_on_sigterm() -> None:
    """SIGTERM (``docker stop``) — как Ctrl+C: spin прерывается, нода гасится в ``finally``."""
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)


def main(args=None) -> None:
    rclpy.init(args=args)
    exit_on_sigterm()
    node = FollowPathWatchdogNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)


if __name__ == "__main__":
    main()
