"""Финальный подъезд слушает TF только у цели (#5301).

Слушатель TF в Python разбирает каждое сообщение ``/tf``: на роботе их 109 в секунду, и
``followpath_watchdog_node`` тратил на это 19 % ядра Main Pi в покое и 30 % в движении (HIL
Depot 09.12). Поза нужна только там, где возможен захват цели, — внутри ``xy_goal_tolerance``.

«Далеко» нода узнаёт без позы: план считается один раз на цель (#4682) и начинается в позе
робота, пройденное даёт колёсная одометрия. Первая версия ждала свежий план раз в секунду — в
HIL за проход из 13 целей у ``/plan`` оказалось 13 штампов, и слушатель жил всю цель.

Тесты держат: вдали слушателя нет; у цели, без плана, без свежей одометрии и во время удержания
он есть, как раньше; включённый заново слушатель не видит старой позы.
"""

import math
import types
from pathlib import Path

import pytest
import yaml

from rob_box_nav_common.follow_path_halt import YAW_AT_GOAL_CMD_VEL_TOPIC
from rob_box_nav_common.message_gate import MessageGate
from rob_box_teleop import followpath_orphan as fo
from rob_box_teleop import yaw_at_goal as yag
from rob_box_teleop.followpath_watchdog_node import FOLLOW_STATUS_TOPIC, PARENT_STATUS_TOPICS, FollowPathWatchdogNode
from rob_box_teleop.yaw_at_goal_node import ODOM_TOPIC, plan_ends

REPO = Path(__file__).resolve().parents[3]
NAV2 = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
_TO_POSE = PARENT_STATUS_TOPICS[0][1]

GOAL = (-1.0, 4.5, 0.0)
NOW_S = 100.0
LEAD_S = yag.ODOM_SAMPLE_PERIOD_S + yag.ODOM_FRESH_S + yag.TF_WARMUP_S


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


def _odom(x: float, y: float, speed: float = 0.0, turn: float = 0.0):
    """Колёсная одометрия: свой кадр, начало не совпадает с картой."""
    twist = types.SimpleNamespace(linear=types.SimpleNamespace(x=speed, y=0.0), angular=types.SimpleNamespace(z=turn))
    return types.SimpleNamespace(
        pose=types.SimpleNamespace(pose=types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=y, z=0.0))),
        twist=types.SimpleNamespace(twist=twist),
    )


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


ODOM_ORIGIN = (7.0, -3.0)  # одометрия на момент прихода плана


@pytest.fixture
def watchdog(node_params):
    """Живые родитель и FollowPath, свежая одометрия; поза по TF — в 5 м от цели."""
    node_params["nav2_params_file"] = str(NAV2)
    node = FollowPathWatchdogNode()
    yaw = node._yaw
    node.clock = {"t": NOW_S}
    yaw._now = lambda: node.clock["t"]
    yaw._tf2 = _Listeners(yaw._buffer)
    yaw._buffer.clear.reset_mock()
    yaw._buffer.lookup_transform = lambda *args: _tf((GOAL[0] - 5.0, GOAL[1], 0.0))
    yaw._on_odom(_odom(*ODOM_ORIGIN))
    _status(node, _TO_POSE, fo.STATUS_EXECUTING)
    _status(node, FOLLOW_STATUS_TOPIC, fo.STATUS_EXECUTING)
    return node


def _drive(node, travelled_m: float, speed: float = 0.0):
    """Робот проехал столько от начала плана: свежий замер одометрии."""
    node._yaw._on_odom(_odom(ODOM_ORIGIN[0] + travelled_m, ODOM_ORIGIN[1], speed))


def _range(node) -> float:
    yaw = node._yaw
    return yag.listen_range_m(yaw._xy, yaw._max_v)


def _yaw_twists(node):
    return {topic: pub.messages for topic, pub in node.publishers}[YAW_AT_GOAL_CMD_VEL_TOPIC]


def _destroyed(node):
    return node.__dict__.get("destroyed_subscriptions", [])


# -- расчёт ---------------------------------------------------------------------------------------


def test_listen_range_gives_the_robot_no_time_to_reach_the_window_unseen():
    """Порог из боевого yaml: на полной скорости за время «оценили → поза есть» в окно не войти."""
    xy, _yaw, _omega, speed = _tolerances()
    range_m = yag.listen_range_m(xy, speed)
    assert range_m == pytest.approx(xy + speed * LEAD_S + yag.LISTEN_MARGIN_M)
    assert range_m - speed * LEAD_S > xy
    assert range_m == pytest.approx(1.20)  # 0.25 + 0.15 * 3 + 0.50 на сегодняшнем yaml


def test_listen_range_grows_with_speed():
    assert yag.listen_range_m(0.25, 0.30) - yag.listen_range_m(0.25, 0.15) == pytest.approx(0.15 * LEAD_S)


def test_remaining_is_start_to_tail_minus_travelled():
    assert yag.remaining_at_least_m((0.0, 0.0, 0.0), (5.0, 0.0, 0.0), 1.5) == pytest.approx(3.5)


def test_unknown_point_is_never_far():
    assert yag.remaining_at_least_m(None, (5.0, 0.0, 0.0), 0.0) == 0.0
    assert yag.remaining_at_least_m((0.0, 0.0, 0.0), None, 0.0) == 0.0


@pytest.mark.parametrize("bearing_deg", [0, 30, 90, 150, 180, 270])
def test_remaining_is_a_lower_bound_whichever_way_the_robot_went(bearing_deg):
    """Куда бы робот ни уехал на 2 м от начала плана, до хвоста не меньше оценки."""
    start, tail, travelled = (0.0, 0.0, 0.0), (5.0, 0.0, 0.0), 2.0
    bearing = math.radians(bearing_deg)
    robot = (travelled * math.cos(bearing), travelled * math.sin(bearing), 0.0)
    assert yag.pose_distance(robot, tail) >= yag.remaining_at_least_m(start, tail, travelled) - 1e-9


def test_plan_ends_are_its_first_and_last_points_whatever_its_age():
    """Возраст плана не важен: дерево считает его один раз на цель (#4682)."""
    ends = plan_ends(_plan((3.0, 1.0), stamp_s=NOW_S - 60.0))
    assert ends == ((3.0, 1.0, 0.0), (GOAL[0], GOAL[1], 0.0))


@pytest.mark.parametrize(
    "plan",
    [
        None,
        types.SimpleNamespace(header=types.SimpleNamespace(frame_id="map", stamp=None), poses=[]),
        _plan((3.0, 1.0), frame="odom"),
    ],
)
def test_empty_or_foreign_plan_has_no_ends(plan):
    assert plan_ends(plan) is None


# -- одометрия за воротами --------------------------------------------------------------------------


def test_odometry_is_behind_a_gate_with_a_queue_of_one(watchdog):
    """50 Гц поток не будит узел: очередь 1, группа — ворота, открыты со старта."""
    args, kwargs = watchdog.subscription_options[ODOM_TOPIC]
    assert args == (1,)
    assert kwargs["callback_group"] is watchdog._yaw._odom_gate
    assert isinstance(watchdog._yaw._odom_gate, MessageGate)


def test_gate_is_open_at_start_and_reopened_twice_a_second(node_params):
    node_params["nav2_params_file"] = str(NAV2)
    node = FollowPathWatchdogNode()
    gate = node._yaw._odom_gate
    assert gate.is_open, "первый замер — без ожидания"
    opened = 0
    for _ in range(20):  # 2 с при check_rate_hz=10
        gate.beginning_execution(None)  # исполнитель забрал сообщение, ворота закрыты
        node._yaw._tick()
        opened += gate.is_open
    assert opened == 4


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


def test_far_from_the_tail_no_listener_and_no_lookup(watchdog):
    yaw = watchdog._yaw
    lookups = []
    yaw._buffer.lookup_transform = lambda *args: lookups.append(args)
    yaw._on_plan(_plan(_start_at(5.0)))
    for _ in range(20):
        yaw._tick()
    assert yaw._tf2.created == []
    assert lookups == []
    assert _yaw_twists(watchdog) == []


def test_old_plan_stamp_does_not_bring_the_listener_back(watchdog):
    """HIL 09.12: план один на цель и к её концу старше минуты. Слушать из-за возраста нельзя."""
    yaw = watchdog._yaw
    yaw._on_plan(_plan(_start_at(5.0)))
    for elapsed in range(1, 40):
        watchdog.clock["t"] = NOW_S + elapsed
        _drive(watchdog, 0.05 * elapsed)  # едет, но до порога далеко
        yaw._tick()
    assert yaw._tf2.created == []


def test_listener_appears_when_the_robot_has_driven_close(watchdog):
    yaw = watchdog._yaw
    yaw._on_plan(_plan(_start_at(5.0)))
    _drive(watchdog, 5.0 - _range(watchdog) - 0.01)
    yaw._tick()
    assert yaw._tf2.created == []
    _drive(watchdog, 5.0 - _range(watchdog) + 0.01)
    for _ in range(10):
        yaw._tick()
    assert len(yaw._tf2.created) == 1
    assert yaw._tf2.created[0].cleared_before == 1, "буфер чистится до создания слушателя"
    assert yaw._buffer.clear.call_count == 1


def test_travel_is_a_straight_displacement_in_any_direction(watchdog):
    """Одометрия в своём кадре: считается смещение, а не координата."""
    yaw = watchdog._yaw
    yaw._on_plan(_plan(_start_at(5.0)))
    yaw._on_odom(_odom(ODOM_ORIGIN[0] - 2.4, ODOM_ORIGIN[1] + 3.2))  # 4 м по диагонали
    yaw._tick()
    assert len(yaw._tf2.created) == 1


def test_short_plan_listens_from_the_first_tick(watchdog):
    """Цель рядом (5-й рейс Depot, 0.9 м): слушаем сразу, как раньше."""
    yaw = watchdog._yaw
    yaw._on_plan(_plan(_start_at(0.9)))
    yaw._tick()
    assert len(yaw._tf2.created) == 1


def test_faster_robot_is_heard_from_further_away(watchdog):
    """Скорость по одометрии выше боевого yaml (оверлей, джойстик) — порог растёт вместе с ней."""
    yaw = watchdog._yaw
    yaw._on_plan(_plan(_start_at(5.0)))
    _drive(watchdog, 3.0, speed=yaw._max_v)  # осталось не меньше 2.0 м, порог 1.20
    yaw._tick()
    assert yaw._tf2.created == []
    _drive(watchdog, 3.0, speed=0.5)  # порог 0.25 + 0.5 * 3 + 0.5 = 2.25
    yaw._tick()
    assert len(yaw._tf2.created) == 1


def test_stale_odometry_listens_as_before(watchdog):
    """Одометрия встала — пройденное неизвестно: слушаем TF, как до правки."""
    yaw = watchdog._yaw
    yaw._on_plan(_plan(_start_at(5.0)))
    yaw._tick()
    assert yaw._tf2.created == []
    watchdog.clock["t"] = NOW_S + yag.ODOM_FRESH_S + 0.1
    yaw._tick()
    assert len(yaw._tf2.created) == 1


def test_plan_that_came_before_any_odometry_listens_as_before(node_params):
    node_params["nav2_params_file"] = str(NAV2)
    node = FollowPathWatchdogNode()
    yaw = node._yaw
    yaw._now = lambda: NOW_S
    yaw._tf2 = _Listeners(yaw._buffer)
    yaw._buffer.lookup_transform = lambda *args: _tf((GOAL[0] - 5.0, GOAL[1], 0.0))
    _status(node, _TO_POSE, fo.STATUS_EXECUTING)
    _status(node, FOLLOW_STATUS_TOPIC, fo.STATUS_EXECUTING)
    yaw._on_plan(_plan(_start_at(5.0)))  # опоры нет: одометрии ещё не было
    yaw._on_odom(_odom(*ODOM_ORIGIN))
    yaw._tick()
    assert len(yaw._tf2.created) == 1


def test_odometry_reset_errs_towards_listening(watchdog):
    """Контроллер перезапустился, одометрия прыгнула в ноль: «проехал» много — слушаем."""
    yaw = watchdog._yaw
    yaw._on_plan(_plan(_start_at(5.0)))
    yaw._on_odom(_odom(0.0, 0.0))  # прыжок на |ODOM_ORIGIN| = 7.6 м
    yaw._tick()
    assert len(yaw._tf2.created) == 1


def test_no_plan_yet_listens(watchdog):
    watchdog._yaw._tick()
    assert len(watchdog._yaw._tf2.created) == 1


def test_approach_still_engages_inside_the_window(watchdog):
    """У цели всё как раньше: поза в окне, курс не тот — подъезд идёт."""
    yaw = watchdog._yaw
    inside = (GOAL[0] - 0.19, GOAL[1] - 0.13, math.radians(28.5))
    yaw._buffer.lookup_transform = lambda *args: _tf(inside)
    yaw._on_plan(_plan(_start_at(5.0)))
    _drive(watchdog, 4.8)
    for _ in range(yag.ENGAGE_AFTER_TICKS):  # пол берётся, когда решение «ехать» продержалось (#5455)
        yaw._tick()
    assert len(yaw._tf2.created) == 1
    assert yaw._hold == pytest.approx(GOAL)
    assert len(_yaw_twists(watchdog)) == 1


def test_hold_keeps_listening_even_if_a_new_plan_starts_far(watchdog):
    """Цель удержана — поза нужна каждый такт, что бы ни говорила оценка."""
    yaw = watchdog._yaw
    inside = (GOAL[0] - 0.19, GOAL[1] - 0.13, math.radians(28.5))
    yaw._buffer.lookup_transform = lambda *args: _tf(inside)
    yaw._on_plan(_plan(_start_at(0.3)))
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
    yaw._on_plan(_plan(_start_at(5.0)))  # новая опора: одометрия на момент этого плана
    yaw._tick()
    assert len(yaw._tf2.created) == 1, "далеко от новой цели — не слушаем"
    _drive(watchdog, 4.5)
    yaw._tick()
    assert len(yaw._tf2.created) == 2
    assert yaw._tf2.created[1].cleared_before == 2


def test_listener_is_not_toggled_on_the_boundary(watchdog):
    """Уже слушаем — оценка чуть дальше порога слушателя не снимает; снимает только запас гистерезиса."""
    yaw = watchdog._yaw
    limit = _range(watchdog)
    yaw._on_plan(_plan(_start_at(5.0)))
    _drive(watchdog, 5.0 - limit + 0.01)
    yaw._tick()
    for remaining in (limit + 0.05, limit - 0.05, limit + 0.3):
        _drive(watchdog, 5.0 - remaining)
        yaw._tick()
    assert len(yaw._tf2.created) == 1
    assert _destroyed(watchdog) == []
    _drive(watchdog, 5.0 - limit - yag.LISTEN_HYSTERESIS_M - 0.01)
    yaw._tick()
    assert yaw._tf_listener is None
    assert len(_destroyed(watchdog)) == 2
