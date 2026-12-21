"""Команда курса финального подъезда меняется не быстрее углового ускорения DWB (#5297, п. 2).

HIL Depot 09.12.2026: между этапами подъезда команда ``angular.z`` за один такт сменилась с −0.6 на
+0.6 рад/с, ``icp_odometry`` потерял кадр, оценка курса ушла на 10.6° и не вернулась до конца
прохода. После #5299 тот случай (повторный вход в окно задом) идёт с курса цели, но сам скачок
остался: решение считается заново каждый такт, и на стыке «доворот на точку» → «доворот к курсу
цели» знак меняется сразу. По модели ниже так начинаются 176 стартовых поз окна из 2880.

Модель — та же, что в test_yaw_at_goal_return.py: поворот вокруг задней оси в 0.144 м позади
``base_footprint``, ход вдоль носа.
"""

import math
import types
from pathlib import Path

import pytest
import yaml

from rob_box_nav_common.follow_path_halt import YAW_AT_GOAL_CMD_VEL_TOPIC
from rob_box_teleop import followpath_orphan as fo
from rob_box_teleop import yaw_at_goal as yag
from rob_box_teleop.followpath_watchdog_node import FOLLOW_STATUS_TOPIC, PARENT_STATUS_TOPICS, FollowPathWatchdogNode

REPO = Path(__file__).resolve().parents[3]
NAV2 = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
CONTROLLERS = REPO / "docker" / "main" / "config" / "controllers" / "controller_manager.yaml"

# Допуски боевого checker'а и скорости FollowPath (nav2_params.yaml).
_XY = 0.25
_YAW = 0.22
_MAX_V = 0.15
_MAX_W = 0.6
_ACCEL = 1.0  # FollowPath.acc_lim_theta
_DT = 0.1  # check_rate_hz = 10
_HORIZON_S = 30.0
_PIVOT_BACK_M = 0.144

GOAL = (0.0, 0.0, 0.0)
# Поза в окне, до точки 0.12 м: нос сначала идёт на точку (по часовой), заметание заносит позу
# в 0.10 м, этап защёлкивается, и доворот к курсу цели идёт против часовой.
FLIP_START = (0.12, 0.0, math.radians(-120.0))


def test_turn_accel_stays_within_chassis_limiter():
    """Предел подъезда не выше ограничителя ``diff_drive_controller`` — иначе шасси отстаёт от команды.

    Колёсная одометрия ``open_loop`` интегрирует команду до ограничителя. Стенд HIL 11.12.2026, код до
    правки: разворот −0.6 → +0.6 рад/с за такт ограничитель 3.0 рад/с² растянул на 0.4 с, одометрия за
    это время ушла от корпуса на 8–12° (худшие 0.3 с — 14.4°), а ``icp_odometry`` берёт её начальным
    приближением. С пределом 1.0 рад/с² ограничитель не срабатывает: худшие 0.3 с — 4.2°, и те от Nav2.
    """
    nav2 = yaml.safe_load(NAV2.read_text(encoding="utf-8"))
    chassis = yaml.safe_load(CONTROLLERS.read_text(encoding="utf-8"))["diff_drive_controller"]["ros__parameters"]
    # diff_drive_controller 6.x (#6302): флагов has_*_limits нет — предел включён, раз задан числом.
    assert yag.turn_accel_from_nav2(nav2) == pytest.approx(_ACCEL)
    assert _ACCEL <= float(chassis["angular.z.max_acceleration"])
    assert _ACCEL <= abs(float(chassis["angular.z.max_deceleration"]))


def _move(pose, vx, omega, dt=_DT):
    """Такт шасси: ход вдоль носа, поворот вокруг задней оси."""
    x, y, yaw = pose
    pivot_x = x - _PIVOT_BACK_M * math.cos(yaw) + vx * dt * math.cos(yaw)
    pivot_y = y - _PIVOT_BACK_M * math.sin(yaw) + vx * dt * math.sin(yaw)
    yaw += omega * dt
    return pivot_x + _PIVOT_BACK_M * math.cos(yaw), pivot_y + _PIVOT_BACK_M * math.sin(yaw), yaw


def _run(pose, ramp=None):
    """Замкнутый цикл до ``done``: (поза, [(команда курса, причина)], done, время)."""
    stage = yag.ApproachStage()
    commands, elapsed, done = [], 0.0, False
    while elapsed < _HORIZON_S:
        step = stage.step(pose, GOAL, _XY, _YAW, _MAX_V, _MAX_W)
        assert step is not None
        if step.done:
            done = True
            break
        omega = step.omega if ramp is None else ramp.step(step.omega)
        commands.append((omega, step.reason))
        pose = _move(pose, step.vx, omega)
        elapsed += _DT
    return pose, commands, done, elapsed


def _largest_change(commands, first=0.0):
    omegas = [first] + [omega for omega, _reason in commands]
    return max(abs(current - previous) for previous, current in zip(omegas, omegas[1:]))


def _ramp(measured=None):
    ramp = yag.TurnRamp(_ACCEL, _DT)
    ramp.start(measured)
    return ramp


# -- расчёт ---------------------------------------------------------------------------------------


def test_slew_moves_towards_the_wanted_value_by_no_more_than_the_limit():
    assert yag.slew(0.0, 0.6, 1.0, 0.1) == pytest.approx(0.1)
    assert yag.slew(0.55, 0.6, 1.0, 0.1) == pytest.approx(0.6)
    assert yag.slew(0.6, -0.6, 1.0, 0.1) == pytest.approx(0.5)
    assert yag.slew(-0.6, 0.6, 1.0, 0.1) == pytest.approx(-0.5)
    assert yag.slew(0.3, 0.3, 1.0, 0.1) == pytest.approx(0.3)


def test_turn_accel_is_the_one_dwb_itself_drives_with():
    """Предел — из боевого yaml, тот же ключ, что у контроллера: своей константы у ноды нет."""
    doc = yaml.safe_load(NAV2.read_text(encoding="utf-8"))
    follow_path = doc["controller_server"]["ros__parameters"]["FollowPath"]
    assert yag.turn_accel_from_nav2(doc) == pytest.approx(float(follow_path["acc_lim_theta"]))
    assert yag.turn_accel_from_nav2(doc) == pytest.approx(_ACCEL)
    # Торможение у контроллера не слабее разгона: ограничитель не просит того, чего DWB не делает сам.
    assert abs(float(follow_path["decel_lim_theta"])) >= yag.turn_accel_from_nav2(doc)


@pytest.mark.parametrize("value", [None, "быстро", 0.0, -1.0])
def test_turn_accel_refuses_a_missing_or_non_positive_limit(value):
    doc = yaml.safe_load(NAV2.read_text(encoding="utf-8"))
    follow_path = doc["controller_server"]["ros__parameters"]["FollowPath"]
    if value is None:
        del follow_path["acc_lim_theta"]
    else:
        follow_path["acc_lim_theta"] = value
    with pytest.raises(ValueError):
        yag.turn_accel_from_nav2(doc)


def test_turn_accel_refuses_a_foreign_controller():
    doc = yaml.safe_load(NAV2.read_text(encoding="utf-8"))
    doc["controller_server"]["ros__parameters"]["FollowPath"]["plugin"] = "nav2_mppi_controller::MPPIController"
    with pytest.raises(ValueError):
        yag.turn_accel_from_nav2(doc)


@pytest.mark.parametrize("accel, dt", [(0.0, 0.1), (-1.0, 0.1), (1.0, 0.0)])
def test_ramp_refuses_a_non_positive_limit_or_tick(accel, dt):
    with pytest.raises(ValueError):
        yag.TurnRamp(accel, dt)


def test_ramp_starts_from_the_rate_the_chassis_already_turns_with():
    """Контроллер крутил по часовой, подъезд хочет против: команда идёт от −0.5 к +0.6 по 0.1 за такт."""
    ramp = _ramp(measured=-0.5)
    commands = [ramp.step(0.6) for _ in range(12)]
    assert commands[:6] == pytest.approx([-0.4, -0.3, -0.2, -0.1, 0.0, 0.1])
    assert commands[-1] == pytest.approx(0.6)
    assert max(abs(b - a) for a, b in zip([-0.5] + commands, commands)) == pytest.approx(0.1)


def test_ramp_without_a_measurement_starts_from_rest():
    ramp = _ramp(measured=None)
    assert [ramp.step(-0.6) for _ in range(3)] == pytest.approx([-0.1, -0.2, -0.3])


# -- замкнутый цикл ---------------------------------------------------------------------------------


def test_decision_alone_reverses_the_turn_at_full_speed_in_one_tick():
    """Без ограничителя: три такта −0.6 «на точку», следующим тактом +0.6 «к курсу цели»."""
    _pose, commands, done, _elapsed = _run(FLIP_START)
    assert done
    flips = [
        index
        for index, ((previous, _a), (current, _b)) in enumerate(zip(commands, commands[1:]))
        if previous * current < 0.0 and min(abs(previous), abs(current)) >= 0.4
    ]
    assert len(flips) == 1
    before, after = commands[flips[0]], commands[flips[0] + 1]
    assert before == (pytest.approx(-_MAX_W), "доворот на точку")
    assert after == (pytest.approx(_MAX_W), "доворот к курсу цели")
    assert _largest_change(commands) == pytest.approx(2 * _MAX_W)


def test_ramped_turn_changes_by_the_limit_at_most_and_still_arrives():
    pose, commands, done, elapsed = _run(FLIP_START, _ramp())
    assert done, f"не сошлось за {elapsed:.1f} с"
    assert _largest_change(commands) <= _ACCEL * _DT + 1e-9
    assert abs(yag.shortest_yaw(pose[2], GOAL[2])) <= _YAW - yag.FINISH_YAW_MARGIN_RAD
    assert yag.pose_distance(pose, GOAL) <= _XY - yag.RETURN_XY_MARGIN_M + 1e-6
    # Цена: разворот команды растянут на 1.2 с вместо одного такта.
    _pose, _commands, _done, bare = _run(FLIP_START)
    assert elapsed - bare == pytest.approx(1.5, abs=0.3)


def test_ramp_costs_under_two_seconds_across_the_whole_window():
    """Сетка стартовых поз окна: с ограничителем сходятся все, медленнее — не больше чем на 1.7 с."""
    slowest = 0.0
    for distance in (0.05, 0.12, 0.18, 0.24):
        for around_deg in range(0, 360, 30):
            for yaw_deg in range(-180, 180, 30):
                around = math.radians(around_deg)
                start = (distance * math.cos(around), distance * math.sin(around), math.radians(yaw_deg))
                _p0, _c0, bare_done, bare = _run(start)
                pose, commands, done, elapsed = _run(start, _ramp())
                assert bare_done and done, (distance, around_deg, yaw_deg)
                if commands:
                    assert _largest_change(commands) <= _ACCEL * _DT + 1e-9
                assert abs(yag.shortest_yaw(pose[2], GOAL[2])) <= _YAW - yag.FINISH_YAW_MARGIN_RAD
                slowest = max(slowest, elapsed - bare)
    assert slowest <= 1.7


# -- нода -----------------------------------------------------------------------------------------

_TO_POSE = PARENT_STATUS_TOPICS[0][1]
NOW_S = 100.0
NODE_GOAL = (-1.0, 4.5, 0.0)
# У самой точки (0.05 м), нос на 120° от курса цели: решение сразу хочет −0.6 рад/с.
AT_POINT_FACING_AWAY = (NODE_GOAL[0] - 0.05, NODE_GOAL[1], math.radians(120.0))


def _quat(yaw: float):
    return types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def _plan(start_xy, tail=NODE_GOAL, stamp_s=NOW_S):
    def stamped(x, y, yaw=0.0):
        position = types.SimpleNamespace(x=x, y=y, z=0.0)
        return types.SimpleNamespace(pose=types.SimpleNamespace(position=position, orientation=_quat(yaw)))

    sec, nsec = divmod(int(round(stamp_s * 1e9)), 1_000_000_000)
    header = types.SimpleNamespace(frame_id="map", stamp=types.SimpleNamespace(sec=sec, nanosec=nsec))
    return types.SimpleNamespace(header=header, poses=[stamped(*start_xy), stamped(*tail)])


def _odom(turn: float):
    twist = types.SimpleNamespace(linear=types.SimpleNamespace(x=0.0, y=0.0), angular=types.SimpleNamespace(z=turn))
    position = types.SimpleNamespace(x=7.0, y=-3.0, z=0.0)
    return types.SimpleNamespace(
        pose=types.SimpleNamespace(pose=types.SimpleNamespace(position=position)),
        twist=types.SimpleNamespace(twist=twist),
    )


def _tf(pose):
    x, y, yaw = pose
    translation = types.SimpleNamespace(x=x, y=y, z=0.0)
    return types.SimpleNamespace(transform=types.SimpleNamespace(translation=translation, rotation=_quat(yaw)))


def _status(node, topic, code):
    goal_info = types.SimpleNamespace(
        goal_id=types.SimpleNamespace(uuid=bytes([1]) * 16), stamp=types.SimpleNamespace(sec=100, nanosec=0)
    )
    msg = types.SimpleNamespace(status_list=[types.SimpleNamespace(goal_info=goal_info, status=code)])
    for subscribed_topic, callback in node.subscriptions:
        if subscribed_topic == topic:
            callback(msg)


def _turn_commands(node):
    twists = {topic: pub.messages for topic, pub in node.publishers}[YAW_AT_GOAL_CMD_VEL_TOPIC]
    return [twist.angular.z for twist in twists]


@pytest.fixture
def watchdog(node_params):
    """Живые родитель и FollowPath; поза по TF — у точки цели, нос в сторону; план короткий."""
    node_params["nav2_params_file"] = str(NAV2)
    node = FollowPathWatchdogNode()
    yaw = node._yaw
    node.clock = {"t": NOW_S}
    yaw._now = lambda: node.clock["t"]
    yaw._tf2 = types.SimpleNamespace(
        TransformListener=lambda buffer, owner: types.SimpleNamespace(tf_sub=object(), tf_static_sub=object())
    )
    yaw._buffer.lookup_transform = lambda *args: _tf(AT_POINT_FACING_AWAY)
    _status(node, _TO_POSE, fo.STATUS_EXECUTING)
    _status(node, FOLLOW_STATUS_TOPIC, fo.STATUS_EXECUTING)
    yaw._on_plan(_plan((NODE_GOAL[0] - 0.3, NODE_GOAL[1])))
    return node


def test_node_reads_the_limit_from_the_params_file(watchdog):
    assert watchdog._yaw._turn_accel == pytest.approx(_ACCEL)


# Пол нода берёт, когда решение «ехать» продержалось ENGAGE_AFTER_TICKS тактов (#5455): до команды — столько молчания.
_SILENT_TICKS = yag.ENGAGE_AFTER_TICKS - 1


def test_node_takes_the_floor_from_the_turn_rate_of_the_chassis(watchdog):
    """Контроллер довернул корпус на +0.5 рад/с, подъезд хочет −0.6: первые команды +0.4, +0.3, +0.2."""
    yaw = watchdog._yaw
    yaw._on_odom(_odom(turn=0.5))
    for _ in range(_SILENT_TICKS + 3):
        yaw._tick()
    assert _turn_commands(watchdog) == pytest.approx([0.4, 0.3, 0.2])


def test_ramp_starts_from_the_rate_measured_when_the_floor_is_taken(watchdog):
    """За такты ожидания контроллер успел разогнать корпус: отсчёт — от скорости на такте захвата, не на первом."""
    yaw = watchdog._yaw
    yaw._on_odom(_odom(turn=0.1))
    for _ in range(_SILENT_TICKS):
        yaw._tick()
    assert _turn_commands(watchdog) == []
    yaw._on_odom(_odom(turn=0.5))
    yaw._tick()
    assert _turn_commands(watchdog) == pytest.approx([0.4])


def test_node_without_fresh_odometry_starts_from_rest(watchdog):
    yaw = watchdog._yaw
    yaw._on_odom(_odom(turn=0.5))
    watchdog.clock["t"] += yag.ODOM_FRESH_S + 0.5  # замер устарел
    yaw._on_plan(_plan((NODE_GOAL[0] - 0.3, NODE_GOAL[1]), stamp_s=watchdog.clock["t"]))
    for _ in range(_SILENT_TICKS + 3):
        yaw._tick()
    assert _turn_commands(watchdog) == pytest.approx([-0.1, -0.2, -0.3])


def test_node_restarts_the_ramp_each_time_it_takes_the_floor(watchdog):
    """Пол сняли на ходу (FollowPath закончился) и взяли снова: отсчёт — от новой скорости шасси.

    Снятие — спуск тем же пределом (#5482): −0.3 → 0 за три такта, а не один ноль (доворот упирается в
    max_vel_theta 0.3, #6783).
    """
    yaw = watchdog._yaw
    yaw._on_odom(_odom(turn=0.0))
    for _ in range(_SILENT_TICKS + 4):
        yaw._tick()
    _status(watchdog, FOLLOW_STATUS_TOPIC, fo.STATUS_SUCCEEDED)
    for _ in range(6):
        yaw._tick()
    assert _turn_commands(watchdog) == pytest.approx([-0.1, -0.2, -0.3, -0.3, -0.2, -0.1, 0.0])
    assert yaw._floor is False
    _status(watchdog, FOLLOW_STATUS_TOPIC, fo.STATUS_EXECUTING)
    yaw._on_odom(_odom(turn=0.2))
    for _ in range(_SILENT_TICKS + 1):
        yaw._tick()
    assert _turn_commands(watchdog)[-1] == pytest.approx(0.1)


def test_node_samples_odometry_every_tick_once_it_listens_for_the_pose(watchdog):
    """Вдали одометрия идёт из-за ворот раз в полсекунды; у цели — каждый такт, чтобы старт был от свежей скорости."""
    yaw = watchdog._yaw
    opened = []
    yaw._odom_gate = types.SimpleNamespace(open=lambda: opened.append(yaw._ticks))
    yaw._tick()  # слушатель появляется в этом такте
    assert yaw._tf_listener is not None
    before = len(opened)
    for _ in range(10):
        yaw._tick()
    assert len(opened) - before == 10
