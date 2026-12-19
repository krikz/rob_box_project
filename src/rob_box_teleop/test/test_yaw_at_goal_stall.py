"""Финальный подъезд узнаёт упор и не толкает корпус в стоп защиты до потолка (#5536).

Стенд HIL 12.12.2026, мир ``building``, цель ``(4.6, 0.70, 90°)`` у стены коридора: точка цели лежит в зоне
стопа защиты корпуса. Подъезд взял пол в 0.25 м от точки и 24 с командовал ход 0.10 м/с при стоящих колёсах
(по истине сима корпус сместился на 0.005 м), потом потолок, 5 с тишины и новый захват — цель кончилась
таймаутом 90 с. Та же цель из другой позы принималась за 5.2 с: xy в допуске, не хватало одного доворота.

Модель шасси — та же, что в test_yaw_at_goal_turn_ramp.py: поворот вокруг задней оси в 0.144 м позади
``base_footprint``, ход вдоль носа.
"""

import math
import types
from pathlib import Path

import pytest

from rob_box_nav_common.follow_path_halt import YAW_AT_GOAL_CMD_VEL_TOPIC
from rob_box_teleop import followpath_orphan as fo
from rob_box_teleop import yaw_at_goal as yag
from rob_box_teleop.followpath_watchdog_node import (
    FOLLOW_STATUS_TOPIC,
    PARENT_STATUS_TOPICS,
    FollowPathWatchdogNode,
)
from rob_box_teleop.proximity import Thresholds

REPO = Path(__file__).resolve().parents[3]
NAV2 = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"

_XY = 0.25
_YAW = 0.22
_MAX_V = 0.15
_MAX_W = 0.6
_DT = 0.1  # check_rate_hz = 10
_PIVOT_BACK_M = 0.144
_STALL_TICKS = int(round(yag.STALL_AFTER_S / _DT))
PUSH = (yag.APPROACH_MAX_VX_M_S, 0.0)
STANDING = (0.0, 0.0)


# -- пороги ----------------------------------------------------------------------------------------


def test_wheels_stand_by_the_same_thresholds_the_guard_calls_moving():
    """Своих порогов «стоит» у подъезда нет: это пороги «в движении» защиты корпуса."""
    guard = Thresholds()
    assert yag.STALL_REST_V_M_S == guard.moving_v
    assert yag.STALL_REST_W_RAD_S == guard.moving_w


def test_stall_window_outlasts_the_shortest_stop_of_the_guard():
    """Защита держит стоп не меньше ``stop_hold_s`` и отпускает через ``release_s``: такой стоп — не упор."""
    guard = Thresholds()
    assert yag.STALL_AFTER_S >= guard.stop_hold_s + guard.release_s + 0.5
    assert yag.STALL_AFTER_S < yag.ENGAGE_TIME_CAP_S / 4.0


def test_command_counts_only_well_above_the_moving_thresholds():
    assert yag.STALL_CMD_V_M_S == pytest.approx(2.0 * yag.STALL_REST_V_M_S)
    assert yag.STALL_CMD_W_RAD_S == pytest.approx(2.0 * yag.STALL_REST_W_RAD_S)
    # Ход подъезда выше порога команды, иначе упор на ходу не был бы виден вовсе.
    assert yag.APPROACH_MAX_VX_M_S >= yag.STALL_CMD_V_M_S


# -- правило ---------------------------------------------------------------------------------------


def _feed(watch, samples, start=100.0):
    """Такты по 0.1 с: ``samples[i]`` — (команда, колёса). Ответ правила на каждом такте."""
    return [watch.stalled(start + _DT * index, command, wheels) for index, (command, wheels) in enumerate(samples)]


def test_stall_is_called_only_after_the_whole_window():
    verdicts = _feed(yag.StallWatch(), [(PUSH, STANDING)] * (_STALL_TICKS + 2))
    assert verdicts[:_STALL_TICKS] == [False] * _STALL_TICKS
    assert verdicts[_STALL_TICKS:] == [True, True]


def test_turn_in_place_that_the_wheels_do_not_follow_is_a_stall_too():
    verdicts = _feed(yag.StallWatch(), [((0.0, -0.42), (0.0, 0.05))] * (_STALL_TICKS + 1))
    assert verdicts[-1] is True and not any(verdicts[:-1])


@pytest.mark.parametrize(
    "interruption",
    [
        (PUSH, (0.05, 0.0)),  # колёса поехали
        (PUSH, (0.0, 0.15)),  # корпус повернулся
        ((0.04, 0.10), STANDING),  # команда у порога: шасси её исполнять не обязано
        (PUSH, None),  # свежего замера одометрии нет
    ],
)
def test_count_starts_over_when_wheels_move_command_fades_or_odometry_is_missing(interruption):
    samples = [(PUSH, STANDING)] * (_STALL_TICKS - 1) + [interruption] + [(PUSH, STANDING)] * _STALL_TICKS
    assert not any(_feed(yag.StallWatch(), samples))


def test_reset_starts_the_count_over():
    watch = yag.StallWatch()
    assert not any(_feed(watch, [(PUSH, STANDING)] * _STALL_TICKS))
    watch.reset()
    assert not any(_feed(watch, [(PUSH, STANDING)] * _STALL_TICKS, start=200.0))


# -- этап без хода -----------------------------------------------------------------------------------


def _move(pose, vx, omega, dt=_DT):
    x, y, yaw = pose
    pivot_x = x - _PIVOT_BACK_M * math.cos(yaw) + vx * dt * math.cos(yaw)
    pivot_y = y - _PIVOT_BACK_M * math.sin(yaw) + vx * dt * math.sin(yaw)
    yaw += omega * dt
    return pivot_x + _PIVOT_BACK_M * math.cos(yaw), pivot_y + _PIVOT_BACK_M * math.sin(yaw), yaw


def _finish_without_drive(pose, goal):
    """Этап с закрытым ходом до ``done``: поза, команды, причина последнего такта."""
    stage = yag.ApproachStage()
    stage.give_up_driving(goal)
    commands = []
    for _ in range(300):
        step = stage.step(pose, goal, _XY, _YAW, _MAX_V, _MAX_W)
        if step.done:
            return pose, commands, step.reason
        commands.append((step.vx, step.omega))
        pose = _move(pose, step.vx, step.omega)
    raise AssertionError("этап без хода не сошёлся за 30 с")


def test_stage_without_drive_takes_the_goal_course_where_it_stands():
    """Нос на точку в 0.24 м, курс цели поперёк: ход закрыт — доворот на месте и done, ни одного такта хода."""
    goal = (0.0, 0.0, math.radians(90.0))
    pose, commands, reason = _finish_without_drive((-0.24, 0.0, 0.0), goal)
    assert commands and all(vx == 0.0 for vx, _omega in commands)
    assert abs(yag.shortest_yaw(pose[2], goal[2])) <= _YAW - yag.FINISH_YAW_MARGIN_RAD
    assert reason == yag.COURSE_TAKEN_IN_PLACE


def test_stage_without_drive_does_not_return_into_the_window_either():
    """Курс уже цели, а поза вне окна: с ходом был бы «возврат в окно прямым ходом», без хода — done."""
    goal = (0.0, 0.0, 0.0)
    outside = (-0.30, 0.0, 0.0)
    with_drive = yag._finish_yaw(outside, goal, _XY, _YAW, _MAX_V, _MAX_W)
    assert with_drive.reason == "возврат в окно прямым ходом" and with_drive.vx > 0.0
    stage = yag.ApproachStage()
    stage.give_up_driving(goal)
    step = stage.step(outside, goal, _XY, _YAW, _MAX_V, _MAX_W)
    assert step.done and (step.vx, step.omega) == (0.0, 0.0)


def test_ban_on_driving_goes_away_with_the_goal():
    goal = (0.0, 0.0, 0.0)
    stage = yag.ApproachStage()
    stage.give_up_driving(goal)
    assert stage.no_drive and stage.finishing
    stage.forget()
    assert not stage.no_drive and not stage.finishing
    # Та же поза после forget — снова обычный подъезд с ходом.
    assert stage.step((-0.24, 0.0, 0.0), goal, _XY, _YAW, _MAX_V, _MAX_W).vx == pytest.approx(yag.APPROACH_MAX_VX_M_S)


def test_another_goal_lifts_the_ban():
    stage = yag.ApproachStage()
    stage.give_up_driving((0.0, 0.0, 0.0))
    step = stage.step((0.76, 0.0, 0.0), (1.0, 0.0, 0.0), _XY, _YAW, _MAX_V, _MAX_W)
    assert step.vx == pytest.approx(yag.APPROACH_MAX_VX_M_S) and not stage.no_drive


# -- нода ------------------------------------------------------------------------------------------

_TO_POSE = PARENT_STATUS_TOPICS[0][1]
NOW_S = 100.0
NODE_GOAL = (-1.0, 4.5, 0.0)
# Нос на точку, до неё 0.20 м, курс цели уже взят: решение — ход 0.10 м/с.
DRIVING_IN = (NODE_GOAL[0] - 0.20, NODE_GOAL[1], 0.0)
# У точки, нос на 120° от курса цели: решение — доворот на месте.
AT_POINT_FACING_AWAY = (NODE_GOAL[0] - 0.05, NODE_GOAL[1], math.radians(120.0))
_SILENT_TICKS = yag.ENGAGE_AFTER_TICKS - 1


def _quat(yaw: float):
    return types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def _plan(start_xy, tail=NODE_GOAL, stamp_s=NOW_S):
    def stamped(x, y, yaw=0.0):
        position = types.SimpleNamespace(x=x, y=y, z=0.0)
        return types.SimpleNamespace(pose=types.SimpleNamespace(position=position, orientation=_quat(yaw)))

    sec, nsec = divmod(int(round(stamp_s * 1e9)), 1_000_000_000)
    header = types.SimpleNamespace(frame_id="map", stamp=types.SimpleNamespace(sec=sec, nanosec=nsec))
    return types.SimpleNamespace(header=header, poses=[stamped(*start_xy), stamped(*tail)])


def _odom(drive: float = 0.0, turn: float = 0.0):
    twist = types.SimpleNamespace(linear=types.SimpleNamespace(x=drive, y=0.0), angular=types.SimpleNamespace(z=turn))
    position = types.SimpleNamespace(x=7.0, y=-3.0, z=0.0)
    return types.SimpleNamespace(
        pose=types.SimpleNamespace(pose=types.SimpleNamespace(position=position)),
        twist=types.SimpleNamespace(twist=twist),
    )


def _tf(pose):
    x, y, yaw = pose
    translation = types.SimpleNamespace(x=x, y=y, z=0.0)
    return types.SimpleNamespace(transform=types.SimpleNamespace(translation=translation, rotation=_quat(yaw)))


def _status(node, topic, code, goal=1, stamp_s=100):
    goal_info = types.SimpleNamespace(
        goal_id=types.SimpleNamespace(uuid=bytes([goal]) * 16), stamp=types.SimpleNamespace(sec=stamp_s, nanosec=0)
    )
    msg = types.SimpleNamespace(status_list=[types.SimpleNamespace(goal_info=goal_info, status=code)])
    for subscribed_topic, callback in node.subscriptions:
        if subscribed_topic == topic:
            callback(msg)


def _commands(node):
    twists = {topic: pub.messages for topic, pub in node.publishers}[YAW_AT_GOAL_CMD_VEL_TOPIC]
    return [(twist.linear.x, twist.angular.z) for twist in twists]


def _warnings(node):
    return [str(call.args[0]) for call in node.get_logger().warning.call_args_list]


def _stand(node, pose):
    node.pose = pose
    node._yaw._buffer.lookup_transform = lambda *args: _tf(node.pose)


def _tick(node, ticks=1, wheels="held"):
    """Такты ноды по 0.1 с с колёсной одометрией перед каждым.

    ``wheels``: ``"held"`` — команду перебивает стоп (колёса и корпус стоят); ``"follow"`` — шасси исполняет
    последнюю команду подъезда, поза едет по модели; ``None`` — одометрии нет.
    """
    for _ in range(ticks):
        node.clock["t"] += _DT
        commands = _commands(node)
        fresh = len(commands) > node.seen
        node.seen = len(commands)
        if wheels == "follow":
            vx, omega = commands[-1] if fresh else (0.0, 0.0)
            node.pose = _move(node.pose, vx, omega)
            node._yaw._on_odom(_odom(vx, omega))
        elif wheels == "held":
            node._yaw._on_odom(_odom(0.0, 0.0))
        node._yaw._tick()


@pytest.fixture
def watchdog(node_params):
    """Живые родитель и FollowPath; поза по TF — нос на точку в 0.20 м; план короткий."""
    node_params["nav2_params_file"] = str(NAV2)
    node = FollowPathWatchdogNode()
    yaw = node._yaw
    node.clock = {"t": NOW_S}
    node.seen = 0
    yaw._now = lambda: node.clock["t"]
    yaw._tf2 = types.SimpleNamespace(
        TransformListener=lambda buffer, owner: types.SimpleNamespace(tf_sub=object(), tf_static_sub=object())
    )
    _stand(node, DRIVING_IN)
    _status(node, _TO_POSE, fo.STATUS_EXECUTING)
    _status(node, FOLLOW_STATUS_TOPIC, fo.STATUS_EXECUTING)
    yaw._on_plan(_plan((NODE_GOAL[0] - 0.3, NODE_GOAL[1])))
    return node


def _pushing_ticks(node):
    return sum(1 for vx, _wz in _commands(node) if abs(vx) >= yag.STALL_CMD_V_M_S)


def test_push_into_a_held_stop_ends_in_seconds_not_at_the_ceiling(watchdog):
    """Колёса стоят под нашей командой: через срок упора ход снят, цель отдана checker'у, потолка нет."""
    _tick(watchdog, 80)  # 8 с: без правила подъезд толкал бы все 8 и ещё 17 до потолка
    commands = _commands(watchdog)
    assert _pushing_ticks(watchdog) <= _STALL_TICKS + 2
    assert commands[-1] == (0.0, 0.0)
    assert [message for message in _warnings(watchdog) if "#5536 упор на ходу" in message]
    assert not [message for message in _warnings(watchdog) if "потолок" in message]
    assert watchdog._yaw._floor is False
    # Курс цели уже взят: хвост для подъезда закрыт, за следующие 10 с — ни одной команды.
    assert watchdog._yaw._dead is not None
    before = len(commands)
    _tick(watchdog, 100)
    assert len(_commands(watchdog)) == before


def test_after_the_stall_on_the_drive_the_goal_course_is_taken_in_place(watchdog):
    """Курс цели поперёк носа: после упора на ходу — доворот на месте (его шасси исполняет) и done."""
    across = (NODE_GOAL[0], NODE_GOAL[1], math.radians(90.0))
    watchdog._yaw._on_plan(_plan((NODE_GOAL[0] - 0.3, NODE_GOAL[1]), tail=across))
    _tick(watchdog, _SILENT_TICKS + _STALL_TICKS + 6)
    assert [message for message in _warnings(watchdog) if "#5536 упор на ходу" in message]
    stalled_at = len(_commands(watchdog))
    _tick(watchdog, 80, wheels="follow")
    after = _commands(watchdog)[stalled_at:]
    # Ход сходит к нулю торможением и больше не командуется; курс доворачивается на месте.
    assert all(abs(vx) <= yag.APPROACH_MAX_VX_M_S and vx >= 0.0 for vx, _wz in after)
    assert [vx for vx, _wz in after[3:]] == [0.0] * (len(after) - 3)
    assert max(wz for _vx, wz in after) > yag.STALL_CMD_W_RAD_S
    assert abs(yag.shortest_yaw(watchdog.pose[2], across[2])) <= _YAW
    assert watchdog._yaw._floor is False and after[-1] == (0.0, 0.0)


def test_after_the_course_is_taken_in_place_the_approach_does_not_come_back(watchdog):
    """Стенд HIL 12.12.2026, курс цели вдоль стены: checker цель не принял, DWB увёл нос обратно к точке —
    и подъезд снова брал курс, шесть кругов за 80 с. Один заход после упора, дальше решают контроллер и дерево."""
    across = (NODE_GOAL[0], NODE_GOAL[1], math.radians(90.0))
    watchdog._yaw._on_plan(_plan((NODE_GOAL[0] - 0.3, NODE_GOAL[1]), tail=across))
    _tick(watchdog, _SILENT_TICKS + _STALL_TICKS + 6)
    _tick(watchdog, 80, wheels="follow")
    assert watchdog._yaw._floor is False and watchdog._yaw._dead is not None
    # Контроллер увёл нос обратно, поза в окне, курс цели снова далеко.
    _stand(watchdog, (NODE_GOAL[0] - 0.20, NODE_GOAL[1], 0.0))
    before = len(_commands(watchdog))
    _tick(watchdog, 150, wheels="follow")
    assert len(_commands(watchdog)) == before


def test_stop_shorter_than_the_window_is_not_a_stall(watchdog):
    """Защита подержала стоп 2 с и отпустила: подъезд едет дальше, упора нет."""
    _tick(watchdog, _SILENT_TICKS + 5 + 20)
    _tick(watchdog, 6, wheels="follow")
    assert not _warnings(watchdog)
    assert _commands(watchdog)[-1][0] == pytest.approx(yag.APPROACH_MAX_VX_M_S)
    assert watchdog._yaw._blocked is None


def test_stall_on_the_turn_closes_the_goal_until_the_trip_ends(watchdog):
    """Стоп держит и доворот: один спуск к нулю, и этот хвост подъезд больше не берёт — ни через кулдаун, ни позже."""
    _stand(watchdog, AT_POINT_FACING_AWAY)
    _tick(watchdog, _SILENT_TICKS + _STALL_TICKS + 20)
    assert [message for message in _warnings(watchdog) if "#5536 упор на довороте" in message]
    commands = _commands(watchdog)
    assert commands[-1] == (0.0, 0.0) and watchdog._yaw._floor is False
    _tick(watchdog, int((yag.REENGAGE_COOLDOWN_S + 10.0) / _DT))
    assert len(_commands(watchdog)) == len(commands)
    assert watchdog._yaw._hold is None


def test_stall_is_remembered_across_a_recovery_and_dropped_with_the_trip(watchdog):
    """FollowPath сорван и начат заново (recovery) — тот же хвост берётся без хода. Поездка кончилась — память снята."""
    yaw = watchdog._yaw
    _tick(watchdog, _SILENT_TICKS + _STALL_TICKS + 12)
    assert yaw._blocked is not None
    pushed = _pushing_ticks(watchdog)
    # Recovery: FollowPath сорван, родитель жив.
    _status(watchdog, FOLLOW_STATUS_TOPIC, fo.STATUS_ABORTED)
    _tick(watchdog, 20)
    assert yaw._blocked is not None
    _status(watchdog, FOLLOW_STATUS_TOPIC, fo.STATUS_EXECUTING, goal=2, stamp_s=101)
    _tick(watchdog, 50)
    assert _pushing_ticks(watchdog) == pushed
    # Поездка кончилась: родитель и FollowPath доехали.
    _status(watchdog, FOLLOW_STATUS_TOPIC, fo.STATUS_SUCCEEDED, goal=2, stamp_s=101)
    _status(watchdog, _TO_POSE, fo.STATUS_SUCCEEDED)
    _tick(watchdog, 5)
    assert yaw._blocked is None and yaw._dead is None
    # Следующая поездка к той же точке снова подъезжает ходом.
    _status(watchdog, _TO_POSE, fo.STATUS_EXECUTING, goal=3, stamp_s=102)
    _status(watchdog, FOLLOW_STATUS_TOPIC, fo.STATUS_EXECUTING, goal=4, stamp_s=102)
    yaw._on_plan(_plan((NODE_GOAL[0] - 0.3, NODE_GOAL[1]), stamp_s=watchdog.clock["t"]))
    _tick(watchdog, _SILENT_TICKS + 8, wheels="follow")
    assert _pushing_ticks(watchdog) > pushed


def test_without_odometry_there_is_no_verdict(watchdog):
    """Свежей колёсной одометрии нет — об упоре сказать нечего: подъезд ведёт себя как до правки."""
    _tick(watchdog, _SILENT_TICKS + _STALL_TICKS + 30, wheels=None)
    assert not _warnings(watchdog)
    assert _commands(watchdog)[-1][0] == pytest.approx(yag.APPROACH_MAX_VX_M_S)
