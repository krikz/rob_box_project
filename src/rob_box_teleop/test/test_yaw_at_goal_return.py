"""Возврат в окно после доворота и вход с курса цели (#5297).

HIL Depot 09.12.2026, правда Gazebo. Шасси вращается вокруг задней оси, 0.144 м позади
``base_footprint`` (docs/research/2026-11-05-nav2-hil-tuning.md §10). Доворот на 138° вынес позу
с 0.084 на 0.354 м от цели; до правки нода на этом довела курс, сказала ``done`` и замолчала, а
DWB защёлкнут — 24 с стояния до «Failed to make progress» (M1, M4, R5: 21 случай из 24 за ночь).

Модель ниже — та же кинематика: поворот вокруг задней оси, ход вдоль носа. Позы — из
``route.log`` прохода ``v12_2nd`` и ``ab2`` той ночи.
"""

import math

import pytest

from rob_box_teleop import yaw_at_goal as yag

# Допуски боевого checker'а и скорости FollowPath (nav2_params.yaml).
_XY = 0.25
_YAW = 0.22
_MAX_V = 0.15
_MAX_W = 0.6
_DT = 0.1  # check_rate_hz = 10
_HORIZON_S = 20.0
# Центр вращения сим-шасси в системе корпуса: (−0.144, 0), задняя ось.
_PIVOT_BACK_M = 0.144

# R5, цель (−4.0, −3.0, 0°).
R5_GOAL = (-4.0, -3.0, 0.0)
# sim 1312: первый захват, нос на точке.
R5_FIRST_CAPTURE = (-3.801, -2.875, math.radians(-153.8))
# sim 1314: у точки (0.084 м), до курса цели 138°.
R5_AT_POINT = (-3.917, -2.985, math.radians(-137.7))
# sim 1319: курс доведён, поза в 0.354 м — здесь нода замолчала.
R5_THROWN = (-3.667, -2.881, math.radians(3.2))
# sim 1344.4: DWB сдал назад, поза снова в окне, точка позади.
R5_REENTRY = (-3.781, -2.904, math.radians(-14.5))
# ab2, M1, цель (−3.7, 4.0, 0°), sim 915.0: поза вошла в окно боком.
M1_GOAL = (-3.7, 4.0, 0.0)
M1_REENTRY = (-3.533, 3.834, math.radians(21.2))

_FINISH = {"доворот к курсу цели", "возврат в окно прямым ходом"}


def _move(pose, vx, omega, dt=_DT):
    """Такт шасси: ход вдоль носа, поворот вокруг задней оси."""
    x, y, yaw = pose
    pivot_x = x - _PIVOT_BACK_M * math.cos(yaw) + vx * dt * math.cos(yaw)
    pivot_y = y - _PIVOT_BACK_M * math.sin(yaw) + vx * dt * math.sin(yaw)
    yaw += omega * dt
    return (
        pivot_x + _PIVOT_BACK_M * math.cos(yaw),
        pivot_y + _PIVOT_BACK_M * math.sin(yaw),
        yaw,
    )


def _run(pose, goal, stage=None):
    """Замкнутый цикл до ``done``. Возвращает (поза, шаги, done, время)."""
    stage = stage or yag.ApproachStage()
    steps = []
    elapsed = 0.0
    done = False
    while elapsed < _HORIZON_S:
        step = stage.step(pose, goal, _XY, _YAW, _MAX_V, _MAX_W)
        assert step is not None
        if step.done:
            done = True
            break
        steps.append((pose, step))
        pose = _move(pose, step.vx, step.omega)
        elapsed += _DT
    return pose, steps, done, elapsed


def _full_speed_reversals(steps):
    """Сколько раз команда курса за такт сменила знак на полной скорости."""
    omegas = [step.omega for _, step in steps]
    return sum(
        1
        for previous, current in zip(omegas, omegas[1:])
        if previous * current < 0.0 and min(abs(previous), abs(current)) >= 0.4
    )


def test_model_reproduces_the_measured_sweep():
    """Модель сходится с правдой: доворот на 138° уносит позу с 0.084 на ~0.35 м."""
    pose = R5_AT_POINT
    assert yag.pose_distance(pose, R5_GOAL) == pytest.approx(0.084, abs=0.002)
    while abs(yag.shortest_yaw(pose[2], R5_GOAL[2])) > 0.01:
        pose = _move(
            pose, 0.0, min(_MAX_W, abs(yag.shortest_yaw(pose[2], R5_GOAL[2])) / _DT)
        )
    assert yag.pose_distance(pose, R5_GOAL) == pytest.approx(
        yag.pose_distance(R5_THROWN, R5_GOAL), abs=0.02
    )
    assert yag.pose_distance(pose, R5_GOAL) > _XY


def test_turn_that_throws_the_pose_out_is_followed_by_a_straight_return():
    """R5: доворот вынес позу из окна — нода не молчит, а возвращает её прямым ходом."""
    pose, steps, done, elapsed = _run(R5_AT_POINT, R5_GOAL)
    reasons = [step.reason for _, step in steps]
    assert done, f"не сошлось за {elapsed:.1f} с: {reasons[-3:]}"
    assert elapsed <= 12.0
    assert set(reasons) == _FINISH
    # Сначала весь доворот, потом весь возврат: к курсу этап не возвращается.
    first_return = reasons.index("возврат в окно прямым ходом")
    assert set(reasons[:first_return]) == {"доворот к курсу цели"}
    assert set(reasons[first_return:]) == {"возврат в окно прямым ходом"}
    # Доворот действительно вынес позу наружу — до правки здесь был done.
    thrown_pose, _ = steps[first_return]
    assert yag.pose_distance(thrown_pose, R5_GOAL) > _XY
    assert (
        abs(yag.shortest_yaw(thrown_pose[2], R5_GOAL[2]))
        <= _YAW - yag.FINISH_YAW_MARGIN_RAD
    )
    # Центр вращения позади: снос вперёд по курсу цели, возврат — задним ходом.
    assert all(step.vx < 0.0 for _, step in steps[first_return:])
    assert yag.pose_distance(pose, R5_GOAL) <= _XY - yag.RETURN_XY_MARGIN_M + 1e-6
    assert (
        abs(yag.shortest_yaw(pose[2], R5_GOAL[2])) <= _YAW - yag.FINISH_YAW_MARGIN_RAD
    )
    assert _full_speed_reversals(steps) == 0


def test_return_drives_no_faster_than_the_approach_and_holds_the_course():
    xy, yaw = _XY, _YAW
    stage = yag.ApproachStage()
    stage.step(R5_AT_POINT, R5_GOAL, xy, yaw, _MAX_V, _MAX_W)
    assert stage.finishing
    step = stage.step(R5_THROWN, R5_GOAL, xy, yaw, _MAX_V, _MAX_W)
    dyaw = yag.shortest_yaw(R5_THROWN[2], R5_GOAL[2])
    assert step == yag.Approach(
        -yag.APPROACH_MAX_VX_M_S, dyaw, False, "возврат в окно прямым ходом"
    )
    slower = stage.step(R5_THROWN, R5_GOAL, xy, yaw, 0.05, _MAX_W)
    assert slower.vx == pytest.approx(-0.05)
    # Цель впереди — тот же ход, но вперёд.
    behind = (R5_GOAL[0] - 0.33, R5_GOAL[1] + 0.10, 0.0)
    assert stage.step(behind, R5_GOAL, xy, yaw, _MAX_V, _MAX_W).vx == pytest.approx(
        yag.APPROACH_MAX_VX_M_S
    )


def test_return_stops_when_only_the_side_offset_is_left():
    """Боковое смещение прямым ходом не убрать: стоп, а не круг ради него."""
    stage = yag.ApproachStage()
    stage.step(R5_AT_POINT, R5_GOAL, _XY, _YAW, _MAX_V, _MAX_W)
    side = (R5_GOAL[0] + 0.01, R5_GOAL[1] + 0.23, 0.0)
    assert yag.pose_distance(side, R5_GOAL) > _XY - yag.RETURN_XY_MARGIN_M
    step = stage.step(side, R5_GOAL, _XY, _YAW, _MAX_V, _MAX_W)
    assert step == yag.Approach(0.0, 0.0, True, "цель в допуске")
    assert not stage.finishing


def test_reentry_with_the_point_behind_starts_from_the_course():
    """R5, повторный вход: точка позади, курс почти цели — без доворота на точку и без реверса.

    До правки: доворот на точку −0.6 рад/с на 80°, дуга занесла позу в 0.07 м, этап
    защёлкнулся, и команда за такт стала +0.6 рад/с — на этом реверсе icp_odometry
    потерял кадр.
    """
    assert abs(yag.bearing_to(R5_REENTRY, R5_GOAL)) > math.radians(120.0)
    stage = yag.ApproachStage()
    first = stage.step(R5_REENTRY, R5_GOAL, _XY, _YAW, _MAX_V, _MAX_W)
    assert stage.finishing
    assert first.reason == "доворот к курсу цели" and first.vx == 0.0
    pose, steps, done, elapsed = _run(R5_REENTRY, R5_GOAL)
    reasons = [step.reason for _, step in steps]
    assert done and elapsed <= 6.0
    assert set(reasons) == _FINISH
    assert _full_speed_reversals(steps) == 0
    assert yag.pose_distance(pose, R5_GOAL) <= _XY - yag.RETURN_XY_MARGIN_M + 1e-6


def test_reentry_sideways_starts_from_the_course():
    """ab2, M1: поза вошла в окно боком с курсом 21° — доворот 21° и ход, а не 80° туда и обратно.

    Боковое смещение прямым ходом не убрать, а доворот вокруг задней оси его ещё добавил:
    было 0.166 м, стало 0.226. Финал внутри окна checker'а, но запас меньше, чем у R5.
    """
    assert abs(yag.cross_from_goal_line(M1_REENTRY, M1_GOAL)) == pytest.approx(
        0.166, abs=0.001
    )
    pose, steps, done, elapsed = _run(M1_REENTRY, M1_GOAL)
    reasons = [step.reason for _, step in steps]
    assert done and elapsed <= 6.0
    assert reasons[0] == "доворот к курсу цели"
    assert set(reasons) == _FINISH
    assert _full_speed_reversals(steps) == 0
    along, _ = yag.goal_in_body(pose, M1_GOAL)
    assert abs(along) <= yag.RETURN_ALONG_EPS_M + 0.01
    assert yag.pose_distance(pose, M1_GOAL) <= _XY - 0.02
    turned = sum(abs(step.omega) * _DT for _, step in steps)
    assert turned <= math.radians(35.0)


def test_course_first_only_from_inside_the_checker_window():
    """Удержанная цель живёт до радиуса побега; вход с курса — только из окна checker'а."""
    goal = (0.0, 0.0, 0.0)
    outside = (0.40, 0.0, 0.05)  # точка позади, курс цели, боковое ноль — но 0.40 м
    assert yag.pose_distance(outside, goal) > _XY
    stage = yag.ApproachStage()
    step = stage.step(outside, goal, _XY, _YAW, _MAX_V, _MAX_W)
    assert not stage.finishing
    assert step.reason == "доворот на точку"
    inside = (0.24, 0.0, 0.05)
    step = stage.step(inside, goal, _XY, _YAW, _MAX_V, _MAX_W)
    assert stage.finishing
    assert step.reason == "возврат в окно прямым ходом" and step.vx < 0.0


def test_first_arrival_still_drives_to_the_point():
    """Первый подъезд: нос на точке, до курса цели дальше — прежний порядок, сначала точка."""
    stage = yag.ApproachStage()
    step = stage.step(R5_FIRST_CAPTURE, R5_GOAL, _XY, _YAW, _MAX_V, _MAX_W)
    assert not stage.finishing
    assert step.reason == "подъезд к точке" and step.vx > 0.0


def test_course_first_is_refused_when_the_side_offset_is_outside_the_window():
    """Курс ближе точки, но вбок 0.23 м: прямой ход в окно не приведёт — сначала точка."""
    goal = (0.0, 0.0, 0.0)
    pose = (0.05, 0.23, 0.1)
    assert yag.pose_distance(pose, goal) <= _XY
    assert abs(yag.shortest_yaw(pose[2], goal[2])) < abs(yag.bearing_to(pose, goal))
    assert abs(yag.cross_from_goal_line(pose, goal)) > _XY - yag.RETURN_XY_MARGIN_M
    stage = yag.ApproachStage()
    step = stage.step(pose, goal, _XY, _YAW, _MAX_V, _MAX_W)
    assert not stage.finishing
    assert step.reason == "доворот на точку"


def test_goal_in_body_and_cross_from_goal_line():
    pose = (1.0, 2.0, math.radians(90.0))
    along, left = yag.goal_in_body(pose, (1.0, 2.5, 0.0))
    assert along == pytest.approx(0.5) and left == pytest.approx(0.0)
    along, left = yag.goal_in_body(pose, (0.7, 2.0, 0.0))
    assert along == pytest.approx(0.0, abs=1e-9) and left == pytest.approx(0.3)
    # Курс цели +x: поза левее прямой цели — плюс, правее — минус, вдоль прямой — ноль.
    assert yag.cross_from_goal_line((5.0, 0.2, 1.0), (0.0, 0.0, 0.0)) == pytest.approx(
        0.2
    )
    assert yag.cross_from_goal_line((5.0, -0.2, 1.0), (0.0, 0.0, 0.0)) == pytest.approx(
        -0.2
    )
    assert yag.cross_from_goal_line(
        (0.0, 0.3, 0.0), (0.0, 0.0, math.radians(90.0))
    ) == pytest.approx(0.0, abs=1e-9)
