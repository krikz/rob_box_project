"""Финальный подъезд слушает TF только у цели (#5301).

Слушатель TF в Python разбирает каждое сообщение ``/tf``: на роботе их 109 в секунду, и
``followpath_watchdog_node`` тратил на это 19 % ядра Main Pi в покое и 30 % в движении (HIL
Depot 09.12). Поза нужна только там, где возможен захват цели, — внутри ``xy_goal_tolerance``.
Тесты держат три вещи: вдали от хвоста свежего плана слушателя нет; у цели, при замершем плане
и во время удержания он есть, как раньше; включённый заново слушатель не видит старой позы.
"""

import math
import types
from pathlib import Path

import pytest
import yaml

from rob_box_core.follow_path_halt import YAW_AT_GOAL_CMD_VEL_TOPIC
from rob_box_teleop import followpath_orphan as fo
from rob_box_teleop import yaw_at_goal as yag
from rob_box_teleop.followpath_watchdog_node import FOLLOW_STATUS_TOPIC, PARENT_STATUS_TOPICS, FollowPathWatchdogNode
from rob_box_teleop.yaw_at_goal_node import PLAN_STALE_S, fresh_plan_ends

REPO = Path(__file__).resolve().parents[3]
NAV2 = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
_TO_POSE = PARENT_STATUS_TOPICS[0][1]

GOAL = (-1.0, 4.5, 0.0)
NOW_S = 100.0


def _tolerances():
    return yag.tolerances_from_nav2(yaml.safe_load(NAV2.read_text(encoding="utf-8")))


def _quat(yaw: float):
    return types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def _pose_stamped(x: float, y: float, yaw: float = 0.0):
    pose = types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=y, z=0.0), orientation=_quat(yaw))
    return types.SimpleNamespace(pose=pose)


def _plan(start_xy, tail=GOAL, stamp_s=NOW_S, frame="map"):
    """План из двух точек: начало (поза робота на момент расчёта) и хвост (цель)."""
    sec, nsec = divmod(int(round(stamp_s * 1e9)), 1_000_000_000)
    header = types.SimpleNamespace(frame_id=frame, stamp=types.SimpleNamespace(sec=sec, nanosec=nsec))
    return types.SimpleNamespace(header=header, poses=[_pose_stamped(*start_xy), _pose_stamped(*tail)])


def _start_at(distance_m: float):
    """Начало плана на этом расстоянии от цели (по оси x)."""
    return (GOAL[0] - distance_m, GOAL[1])


def _tf(pose):
    x, y, yaw = pose
    return types.SimpleNamespace(
        transform=types.SimpleNamespace(translation=types.SimpleNamespace(x=x, y=y, z=0.0), rotation=_quat(yaw))
    )


def _status(node, topic, code):
    goal_info = types.SimpleNamespace(
        goal_id=types.SimpleNamespace(uuid=bytes([1]) * 16), stamp=types.SimpleNamespace(sec=100, nanosec=0)
    )
    msg = types.SimpleNamespace(status_list=[types.SimpleNamespace(goal_info=goal_info, status=code)])
    for subscribed_topic, callback in node.subscriptions:
        if subscribed_topic == topic:
            callback(msg)


class _Listeners:
    """Вместо ``tf2_ros``: помнит созданных слушателей и что было в буфере на момент создания."""

    def __init__(self, buffer):
        self.created = []
        self._buffer = buffer

    def TransformListener(self, buffer, node):  # noqa: N802 - имя как у tf2_ros
        listener = types.SimpleNamespace(
            tf_sub=object(), tf_static_sub=object(), cleared_before=self._buffer.clear.call_count
        )
        self.created.append(listener)
        return listener


@pytest.fixture
def watchdog(node_params):
    """Нода с живыми родителем и FollowPath; поза робота — в 5 м от цели, пока тест не скажет иначе."""
    node_params["nav2_params_file"] = str(NAV2)
    node = FollowPathWatchdogNode()
    yaw = node._yaw
    yaw._now = lambda: NOW_S
    yaw._tf2 = _Listeners(yaw._buffer)
    yaw._buffer.clear.reset_mock()
    yaw._buffer.lookup_transform = lambda *args: _tf((GOAL[0] - 5.0, GOAL[1], 0.0))
    _status(node, _TO_POSE, fo.STATUS_EXECUTING)
    _status(node, FOLLOW_STATUS_TOPIC, fo.STATUS_EXECUTING)
    return node


def _yaw_twists(node):
    return {topic: pub.messages for topic, pub in node.publishers}[YAW_AT_GOAL_CMD_VEL_TOPIC]


def _destroyed(node):
    return node.__dict__.get("destroyed_subscriptions", [])


# -- расчёт ---------------------------------------------------------------------------------------


def test_listen_range_gives_the_robot_no_time_to_reach_the_window_unseen():
    """Порог из боевого yaml: на полной скорости за время «решили по плану → поза есть» в окно не войти."""
    xy, _yaw, _omega, speed = _tolerances()
    range_m = yag.listen_range_m(xy, speed, PLAN_STALE_S)
    lead_s = PLAN_STALE_S + yag.REPLAN_PERIOD_S + yag.TF_WARMUP_S
    assert range_m == pytest.approx(xy + speed * lead_s + yag.LISTEN_MARGIN_M)
    assert range_m - speed * lead_s > xy
    assert range_m == pytest.approx(1.15)  # 0.25 + 0.15 * 4 + 0.30 на сегодняшнем yaml


def test_listen_range_grows_with_speed():
    slow = yag.listen_range_m(0.25, 0.15, PLAN_STALE_S)
    fast = yag.listen_range_m(0.25, 0.30, PLAN_STALE_S)
    assert fast - slow == pytest.approx(0.15 * (PLAN_STALE_S + yag.REPLAN_PERIOD_S + yag.TF_WARMUP_S))


def test_tail_is_far_only_with_both_points_known():
    assert yag.tail_is_far((0.0, 0.0, 0.0), (2.0, 0.0, 0.0), 1.15)
    assert not yag.tail_is_far((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 1.15)
    assert not yag.tail_is_far(None, (2.0, 0.0, 0.0), 1.15)
    assert not yag.tail_is_far((0.0, 0.0, 0.0), None, 1.15)


def test_fresh_plan_ends_are_its_first_and_last_points():
    ends = fresh_plan_ends(_plan((3.0, 1.0), stamp_s=99.0), NOW_S)
    assert ends == ((3.0, 1.0, 0.0), (GOAL[0], GOAL[1], 0.0))


@pytest.mark.parametrize(
    "plan",
    [
        None,
        types.SimpleNamespace(header=types.SimpleNamespace(frame_id="map", stamp=None), poses=[_pose_stamped(0.0, 0.0)]),
        types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id="map", stamp=types.SimpleNamespace(sec=100, nanosec=0)), poses=[]
        ),
        _plan((3.0, 1.0), frame="odom"),
        _plan((3.0, 1.0), stamp_s=NOW_S - PLAN_STALE_S - 0.1),  # замер
        _plan((3.0, 1.0), stamp_s=NOW_S + PLAN_STALE_S + 0.1),  # часы сима прыгнули назад
    ],
)
def test_plan_that_says_nothing_about_the_robot_has_no_ends(plan):
    assert fresh_plan_ends(plan, NOW_S) is None


# -- нода -----------------------------------------------------------------------------------------


def test_idle_node_does_not_listen(node_params):
    """Нет живого FollowPath — слушателя нет с самого старта (в покое это 19 % ядра)."""
    node_params["nav2_params_file"] = str(NAV2)
    node = FollowPathWatchdogNode()
    yaw = node._yaw
    yaw._tf2 = _Listeners(yaw._buffer)
    assert yaw._tf_listener is None
    for _ in range(20):
        yaw._tick()
    assert yaw._tf2.created == []
    assert yaw._tf_listener is None


def test_far_from_the_tail_of_a_fresh_plan_no_listener_and_no_lookup(watchdog):
    yaw = watchdog._yaw
    lookups = []
    yaw._buffer.lookup_transform = lambda *args: lookups.append(args)
    yaw._on_plan(_plan(_start_at(yaw._listen_range + 0.01)))
    for _ in range(20):
        yaw._tick()
    assert yaw._tf2.created == []
    assert lookups == []
    assert _yaw_twists(watchdog) == []


def test_near_the_tail_the_listener_is_created_once_on_a_cleared_buffer(watchdog):
    yaw = watchdog._yaw
    yaw._on_plan(_plan(_start_at(yaw._listen_range - 0.01)))
    for _ in range(20):
        yaw._tick()
    assert len(yaw._tf2.created) == 1
    assert yaw._tf2.created[0].cleared_before == 1, "буфер чистится до создания слушателя"
    assert yaw._buffer.clear.call_count == 1


def test_approach_still_engages_inside_the_window(watchdog):
    """У цели всё как раньше: план короткий, поза в окне, курс не тот — подъезд идёт."""
    yaw = watchdog._yaw
    inside = (GOAL[0] - 0.19, GOAL[1] - 0.13, math.radians(28.5))
    yaw._buffer.lookup_transform = lambda *args: _tf(inside)
    yaw._on_plan(_plan((inside[0], inside[1])))
    yaw._tick()
    assert len(yaw._tf2.created) == 1
    assert yaw._hold == pytest.approx(GOAL)
    assert len(_yaw_twists(watchdog)) == 1


def test_frozen_plan_keeps_the_old_behaviour_and_listens(watchdog):
    """План замер (у цели так и бывает) — где робот, он не говорит: слушаем, как до правки."""
    yaw = watchdog._yaw
    yaw._on_plan(_plan(_start_at(5.0), stamp_s=NOW_S - PLAN_STALE_S - 0.5))
    yaw._tick()
    assert len(yaw._tf2.created) == 1


def test_no_plan_yet_listens(watchdog):
    watchdog._yaw._tick()
    assert len(watchdog._yaw._tf2.created) == 1


def test_hold_keeps_listening_even_if_a_new_plan_starts_far(watchdog):
    """Цель удержана — поза нужна каждый такт, что бы ни говорил план."""
    yaw = watchdog._yaw
    inside = (GOAL[0] - 0.19, GOAL[1] - 0.13, math.radians(28.5))
    yaw._buffer.lookup_transform = lambda *args: _tf(inside)
    yaw._on_plan(_plan((inside[0], inside[1])))
    yaw._tick()
    assert yaw._hold is not None
    yaw._on_plan(_plan(_start_at(5.0)))
    yaw._tick()
    assert yaw._tf_listener is not None
    assert _destroyed(watchdog) == []


def test_finished_follow_path_drops_both_listener_subscriptions(watchdog):
    yaw = watchdog._yaw
    yaw._on_plan(_plan(_start_at(0.5)))
    yaw._tick()
    listener = yaw._tf2.created[0]
    _status(watchdog, FOLLOW_STATUS_TOPIC, fo.STATUS_SUCCEEDED)
    yaw._tick()
    assert yaw._tf_listener is None
    assert _destroyed(watchdog) == [listener.tf_sub, listener.tf_static_sub]


def test_next_goal_gets_a_fresh_listener_and_a_cleared_buffer(watchdog):
    """Вторая цель: слушатель новый, буфер снова очищен — поза с прошлой цели не сойдёт за нынешнюю."""
    yaw = watchdog._yaw
    yaw._on_plan(_plan(_start_at(0.5)))
    yaw._tick()
    _status(watchdog, FOLLOW_STATUS_TOPIC, fo.STATUS_SUCCEEDED)
    yaw._tick()
    _status(watchdog, FOLLOW_STATUS_TOPIC, fo.STATUS_EXECUTING)
    yaw._on_plan(_plan(_start_at(5.0)))
    yaw._tick()
    assert len(yaw._tf2.created) == 1, "далеко от новой цели — не слушаем"
    yaw._on_plan(_plan(_start_at(0.5)))
    yaw._tick()
    assert len(yaw._tf2.created) == 2
    assert yaw._tf2.created[1].cleared_before == 2


def test_listener_is_not_toggled_on_the_boundary(watchdog):
    """Уже слушаем — планы чуть дальше порога слушателя не снимают; снимает только запас гистерезиса."""
    yaw = watchdog._yaw
    yaw._on_plan(_plan(_start_at(yaw._listen_range - 0.01)))
    yaw._tick()
    for distance in (yaw._listen_range + 0.05, yaw._listen_range - 0.05, yaw._listen_range + 0.3):
        yaw._on_plan(_plan(_start_at(distance)))
        yaw._tick()
    assert len(yaw._tf2.created) == 1
    assert _destroyed(watchdog) == []
    yaw._on_plan(_plan(_start_at(yaw._listen_range + yag.LISTEN_HYSTERESIS_M + 0.01)))
    yaw._tick()
    assert yaw._tf_listener is None
    assert len(_destroyed(watchdog)) == 2
