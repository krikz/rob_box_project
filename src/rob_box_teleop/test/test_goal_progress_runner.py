"""Сторож продвижения к цели в ноде followpath_watchdog (#6753, шаг 2): проводка — что слушает, когда снимает цель.

Пороги и ряды сима проверяет test_goal_progress.py на чистой логике. Здесь — остаток по плану и колёсной одометрии,
отмена navigate_to_pose, ноль скорости, журнал и защёлка для тула навигации.
"""

import types
from pathlib import Path

import pytest

from rob_box_nav_common import goal_progress_status as progress_status
from rob_box_nav_common.follow_path_halt import NAV_CMD_VEL_TOPIC
from rob_box_teleop import followpath_orphan as fo
from rob_box_teleop.followpath_watchdog_node import PARENT_STATUS_TOPICS, FollowPathWatchdogNode
from rob_box_teleop.goal_progress_runner import GOAL_UPDATE_TOPIC, PLAN_TOPIC, path_length
from rob_box_teleop.yaw_at_goal_node import ODOM_TOPIC

_TO_POSE = PARENT_STATUS_TOPICS[0][1]
NAV2 = Path(__file__).resolve().parents[3] / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"


def _status(node, goal_id, code, stamp_sec=100):
    goal_info = types.SimpleNamespace(
        goal_id=types.SimpleNamespace(uuid=bytes([goal_id]) * 16),
        stamp=types.SimpleNamespace(sec=stamp_sec, nanosec=0),
    )
    message = types.SimpleNamespace(status_list=[types.SimpleNamespace(goal_info=goal_info, status=code)])
    for topic, callback in node.subscriptions:
        if topic == _TO_POSE:
            callback(message)


def _send(node, topic, message):
    for subscribed, callback in node.subscriptions:
        if subscribed == topic:
            callback(message)


def _plan(node, length_m):
    """План по прямой от (0, 0) вдоль x длиной ``length_m``, точки через 0.05 м."""
    count = max(2, int(round(length_m / 0.05)) + 1)
    poses = [
        types.SimpleNamespace(
            pose=types.SimpleNamespace(position=types.SimpleNamespace(x=i * length_m / (count - 1), y=0.0))
        )
        for i in range(count)
    ]
    _send(node, PLAN_TOPIC, types.SimpleNamespace(poses=poses, header=types.SimpleNamespace(frame_id="map")))


def _odom(node, x, y):
    twist = types.SimpleNamespace(
        linear=types.SimpleNamespace(x=0.15, y=0.0, z=0.0), angular=types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
    )
    message = types.SimpleNamespace(
        pose=types.SimpleNamespace(pose=types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=y, z=0.0))),
        twist=types.SimpleNamespace(twist=twist),
    )
    _send(node, ODOM_TOPIC, message)


@pytest.fixture
def watched(node_params):
    node_params["nav2_params_file"] = str(NAV2)
    node = FollowPathWatchdogNode()
    clock = {"t": 100.0}
    node._now = lambda: clock["t"]
    node._loc_guard._now = lambda: clock["t"]
    node._progress._now = lambda: clock["t"]
    node._yaw._now = lambda: clock["t"]  # подъезд у цели тоже слушает /plan и одометрию
    node._progress._client.service_is_ready.return_value = True
    node._loc_guard.enabled = False  # сторож локализации проверяет свой тест; здесь его отмены мешали бы счёту
    node.graph_subscribers = {}
    node.clock = clock
    return node


def _drive(node, seconds, step_xy, plans=None, goal_updates=False):
    """``seconds`` секунд тактов по 0.1 с.

    Одометрия сдвигается на ``step_xy(t)`` за такт; ``plans`` — {секунда от начала: длина плана};
    ``goal_updates`` — тул слежения шлёт точку цели в ``/goal_update`` 4 раза в секунду.
    """
    start = node.clock["t"]
    position = [0.0, 0.0]
    for step in range(int(round(seconds / 0.1))):
        t = round(start + (step + 1) * 0.1, 6)
        node.clock["t"] = t
        elapsed = round(t - start, 6)
        if plans and round(elapsed, 1) in plans:
            _plan(node, plans[round(elapsed, 1)])
        if goal_updates and step % 3 == 0:
            _send(node, GOAL_UPDATE_TOPIC, types.SimpleNamespace())
        dx, dy = step_xy(elapsed)
        position[0] += dx
        position[1] += dy
        _odom(node, position[0], position[1])
        node._tick()


def _cancels(node):
    return node._progress._client.call_async.call_count


def test_listens_to_plan_and_takes_odometry_from_the_approach(watched):
    """Своей подписки на колёсную одометрию нет: поток 50 Гц и так берёт подъезд к цели из-за ворот (#5301)."""
    topics = [topic for topic, _ in watched.subscriptions]
    assert PLAN_TOPIC in topics
    assert topics.count(ODOM_TOPIC) == 1
    assert watched._progress._odom_sample == watched._yaw.odom_sample


def test_path_length_sums_segments():
    assert path_length([(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)]) == pytest.approx(7.0)


def test_honest_trip_along_one_plan_is_left_alone(watched):
    _status(watched, 1, fo.STATUS_EXECUTING)
    _plan(watched, 6.0)
    _drive(watched, 45.0, lambda t: (0.015, 0.0))  # 0.15 м/с
    assert _cancels(watched) == 0


def test_detour_with_two_longer_plans_is_forgiven(watched):
    """Как ``wc`` на этаже: прямой путь закрыт, план 5 → 8 → 12 м за две секунды, дальше честный ход."""
    _status(watched, 1, fo.STATUS_EXECUTING)
    _plan(watched, 5.0)
    moving = lambda t: (0.015, 0.0) if t < 8.0 or t > 14.0 else (0.0, 0.0)  # noqa: E731
    _drive(watched, 80.0, moving, plans={10.0: 8.0, 12.0: 12.0})
    assert _cancels(watched) == 0


def test_wandering_behind_a_wall_is_cancelled_once_with_zero_speed_and_a_reason(watched):
    """Как цель за стеной: план перестраивается каждую секунду той же длины, робот едет, но к цели не ближе."""
    _status(watched, 1, fo.STATUS_EXECUTING)
    plans = {float(second): 10.0 for second in range(0, 61)}
    _drive(watched, 60.0, lambda t: (0.015, 0.0) if int(t) % 2 == 0 else (-0.015, 0.0), plans=plans)
    assert _cancels(watched) == 1
    request = watched._progress._client.call_async.call_args.args[0]
    assert request is not None  # нулевой goal_id — «все цели» navigate_to_pose
    sent = {topic: publisher.messages for topic, publisher in watched.publishers}
    assert sent[NAV_CMD_VEL_TOPIC] and all(t.linear.x == 0.0 and t.angular.z == 0.0 for t in sent[NAV_CMD_VEL_TOPIC])
    stalled = [progress_status.parse(m.data) for m in sent[progress_status.TOPIC]]
    assert len(stalled) == 1 and stalled[0]["state"] == progress_status.STATE_STALLED
    assert stalled[0]["stalled_s"] >= 30.0
    warnings = " ".join(str(c.args[0]) for c in watched.get_logger().warning.call_args_list)
    assert "#6753 navigate_to_pose" in warnings and "нет продвижения к цели" in warnings


def test_plan_of_the_previous_goal_does_not_count(watched):
    _plan(watched, 6.0)  # пришёл до цели — от прошлой поездки
    watched.clock["t"] = 105.0
    _status(watched, 1, fo.STATUS_EXECUTING, stamp_sec=105)
    _drive(watched, 45.0, lambda t: (0.0, 0.0))
    assert _cancels(watched) == 0


def test_cancel_is_retried_when_the_service_is_not_ready(watched):
    watched._progress._client.service_is_ready.return_value = False
    _status(watched, 1, fo.STATUS_EXECUTING)
    _plan(watched, 10.0)
    _drive(watched, 31.0, lambda t: (0.0, 0.0))
    assert _cancels(watched) == 0
    watched._progress._client.service_is_ready.return_value = True
    _drive(watched, 0.2, lambda t: (0.0, 0.0))
    assert _cancels(watched) == 1


def test_no_live_goal_no_cancel(watched):
    _plan(watched, 10.0)
    _drive(watched, 40.0, lambda t: (0.0, 0.0))
    assert _cancels(watched) == 0


def test_disabled_runner_neither_listens_nor_cancels(node_params):
    node_params["goal_progress_enabled"] = False
    node_params["nav2_params_file"] = str(NAV2)
    node = FollowPathWatchdogNode()
    assert node._progress._client is None
    node._now = lambda: 100.0
    node._loc_guard.enabled = False
    _status(node, 1, fo.STATUS_EXECUTING)
    node._tick()
    assert not any(topic == progress_status.TOPIC for topic, _ in node.publishers)


def test_follow_goal_is_not_judged(watched):
    """Слежение (#6036): человек стоит — цель в точке робота, остаток около нуля минуту; цель не снимается."""
    _status(watched, 1, fo.STATUS_EXECUTING)
    plans = {float(second) / 2: 0.0 for second in range(0, 121)}  # путь к свежей цели 2 раза в секунду
    _drive(watched, 60.0, lambda t: (0.0, 0.0), plans=plans, goal_updates=True)
    assert _cancels(watched) == 0
    infos = " ".join(str(c.args[0]) for c in watched.get_logger().info.call_args_list)
    assert infos.count("цель слежения") == 1


def test_follow_behind_a_walking_person_is_not_judged(watched):
    """Человек идёт — робот держится на дистанции: остаток 1.2 м всё время, а робот едет."""
    _status(watched, 1, fo.STATUS_EXECUTING)
    plans = {float(second) / 2: 1.2 for second in range(0, 121)}
    _drive(watched, 60.0, lambda t: (0.015, 0.0), plans=plans, goal_updates=True)
    assert _cancels(watched) == 0


def test_goal_after_a_follow_is_judged_again(watched):
    """Слежение кончилось; следующая обычная цель (принята позже последнего ``/goal_update``) — под сторожем."""
    _status(watched, 1, fo.STATUS_EXECUTING)
    _drive(watched, 5.0, lambda t: (0.0, 0.0), plans={0.5: 0.0}, goal_updates=True)
    watched.clock["t"] = 110.0
    _status(watched, 2, fo.STATUS_EXECUTING, stamp_sec=110)
    plans = {float(second): 10.0 for second in range(0, 61)}
    _drive(watched, 60.0, lambda t: (0.015, 0.0) if int(t) % 2 == 0 else (-0.015, 0.0), plans=plans)
    assert _cancels(watched) == 1
