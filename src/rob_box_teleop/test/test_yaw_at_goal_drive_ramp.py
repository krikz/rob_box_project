"""Финальный подъезд ведёт ход через ограничитель и отдаёт пол спуском, а не одним нулём (#5482).

Стенд HIL 11.12.2026, сглаживатель Nav2 в цепочке команды (#5455): от Nav2 скачков хода на колёсах нет
(наибольший шаг 0.045 м/с), а подъезд даёт 32 и 37 скачков ≥ 0.05 м/с за проход Depot — берёт пол командой
0.10 м/с сразу и снимает одним нулём. Второй остаток — хвост торможения сглаживателя после снятия пола:
до 0.24 рад/с на ~0.2 с у 4 подъездов из 9 на коротких целях. Третий (чистый сим 12.12.2026, цели подряд) —
ступенька до 0.45 рад/с, когда пол возвращается к Nav2, который уже едет к следующей цели.

Модель шасси — та же, что в test_yaw_at_goal_turn_ramp.py: поворот вокруг задней оси в 0.144 м позади
``base_footprint``, ход вдоль носа.
"""

import math
import types
from pathlib import Path

import pytest
import yaml

from rob_box_nav_common.follow_path_halt import NAV_CMD_VEL_TOPIC, YAW_AT_GOAL_CMD_VEL_TOPIC
from rob_box_teleop import followpath_orphan as fo
from rob_box_teleop import yaw_at_goal as yag
from rob_box_teleop.followpath_watchdog_node import (
    CUT_SHORT,
    FOLLOW_STATUS_TOPIC,
    PARENT_STATUS_TOPICS,
    FollowPathWatchdogNode,
    latest_status,
)

REPO = Path(__file__).resolve().parents[3]
NAV2 = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
CONTROLLERS = REPO / "docker" / "main" / "config" / "controllers" / "controller_manager.yaml"

_XY = 0.25
_YAW = 0.22
_MAX_V = 0.15
_MAX_W = 0.6
_TURN_ACCEL = 1.0  # FollowPath.acc_lim_theta
_ACCEL = 0.2  # velocity_smoother.max_accel[0]
_DECEL = 0.5  # |velocity_smoother.max_decel[0]|
_DT = 0.1  # check_rate_hz = 10
_UP = _ACCEL * _DT  # наибольший шаг разгона за такт, м/с
_DOWN = _DECEL * _DT  # наибольший шаг торможения за такт, м/с
_HORIZON_S = 30.0
_PIVOT_BACK_M = 0.144
GOAL = (0.0, 0.0, 0.0)


def _nav2():
    return yaml.safe_load(NAV2.read_text(encoding="utf-8"))


# -- пределы ---------------------------------------------------------------------------------------


def test_drive_limits_are_the_ones_the_smoother_drives_nav2_with():
    """Своей константы у подъезда нет: разгон и торможение — из блока сглаживателя боевого yaml."""
    doc = _nav2()
    smoother = doc["velocity_smoother"]["ros__parameters"]
    accel, decel = yag.drive_accel_from_nav2(doc)
    assert accel == pytest.approx(float(smoother["max_accel"][0])) == pytest.approx(_ACCEL)
    assert decel == pytest.approx(abs(float(smoother["max_decel"][0]))) == pytest.approx(_DECEL)


def test_drive_limits_stay_within_the_chassis_limiter():
    """Выше ограничителя ``diff_drive_controller`` нельзя: одометрия open_loop интегрирует команду до него."""
    chassis = yaml.safe_load(CONTROLLERS.read_text(encoding="utf-8"))["diff_drive_controller"]["ros__parameters"]
    accel, decel = yag.drive_accel_from_nav2(_nav2())
    # diff_drive_controller 6.x (#6302): флагов has_*_limits нет, торможение шасси — max_deceleration (<= 0).
    assert accel <= float(chassis["linear.x.max_acceleration"])
    assert decel <= abs(float(chassis["linear.x.max_deceleration"]))


@pytest.mark.parametrize("key", ["max_accel", "max_decel"])
@pytest.mark.parametrize("value", [None, [], "быстро", ["быстро", 0.0, 1.0], [0.0, 0.0, 1.0]])
def test_drive_limits_refuse_a_missing_or_empty_limit(key, value):
    doc = _nav2()
    smoother = doc["velocity_smoother"]["ros__parameters"]
    if value is None:
        del smoother[key]
    else:
        smoother[key] = value
    with pytest.raises(ValueError):
        yag.drive_accel_from_nav2(doc)


def test_drive_limits_refuse_a_file_without_the_smoother():
    doc = _nav2()
    del doc["velocity_smoother"]
    with pytest.raises(ValueError):
        yag.drive_accel_from_nav2(doc)


def test_rest_thresholds_are_the_dead_zone_of_the_smoother():
    """Ниже мёртвой зоны сглаживатель шлёт ноль: «поток стоит» — та же граница, не своя."""
    dead_zone = _nav2()["velocity_smoother"]["ros__parameters"]["deadband_velocity"]
    assert yag.STREAM_REST_V_M_S == pytest.approx(float(dead_zone[0]))
    assert yag.STREAM_REST_W_RAD_S == pytest.approx(float(dead_zone[2]))


def test_handover_cap_covers_our_descent_and_the_longest_ramp_of_the_smoother():
    """Спуск подъезда с полной угловой скорости плюс самый долгий разгон или торможение сглаживателя — в срок."""
    doc = _nav2()
    smoother = doc["velocity_smoother"]["ros__parameters"]
    turn = float(smoother["max_velocity"][2]) / abs(float(smoother["max_decel"][2]))
    drive = float(smoother["max_velocity"][0]) / float(smoother["max_accel"][0])
    descent = _MAX_W / yag.turn_accel_from_nav2(doc)
    assert descent + max(turn, drive) <= yag.HANDOVER_CAP_S


def test_floor_stays_ours_for_as_long_as_the_mux_holds_our_input():
    """twist_mux отдаёт пол через timeout входа подъезда после последнего сообщения: столько тактов нода и ждёт."""
    mux_file = REPO / "docker" / "main" / "config" / "twist_mux" / "twist_mux.yaml"
    mux = yaml.safe_load(mux_file.read_text(encoding="utf-8"))
    timeout_s = float(mux["twist_mux"]["ros__parameters"]["topics"]["yaw_at_goal"]["timeout"])
    assert yag.HANDOVER_MUX_TICKS * _DT == pytest.approx(timeout_s)


def test_steady_thresholds_are_half_a_step_of_the_smoother_per_tick():
    accel, _decel = yag.drive_accel_from_nav2(_nav2())
    assert yag.STREAM_STEADY_V_M_S == pytest.approx(accel * _DT / 2.0)
    assert yag.STREAM_STEADY_W_RAD_S == pytest.approx(yag.turn_accel_from_nav2(_nav2()) * _DT / 2.0)


# -- расчёт ----------------------------------------------------------------------------------------


def _series(ramp, wanted, ticks):
    return [ramp.step(wanted) for _ in range(ticks)]


def _drive(measured=None):
    ramp = yag.DriveRamp(_ACCEL, _DECEL, _DT)
    ramp.start(measured)
    return ramp


def test_speed_is_gained_slower_than_it_is_shed():
    ramp = _drive()
    assert _series(ramp, 0.10, 6) == pytest.approx([0.02, 0.04, 0.06, 0.08, 0.10, 0.10])
    assert _series(ramp, 0.0, 3) == pytest.approx([0.05, 0.0, 0.0])


def test_reverse_goes_through_a_stop_first():
    """Вперёд 0.10 → назад 0.10: сначала сброс до нуля, набор в другую сторону — со следующего такта."""
    ramp = _drive(measured=0.10)
    assert _series(ramp, -0.10, 5) == pytest.approx([0.05, 0.0, -0.02, -0.04, -0.06])


def test_backwards_speed_is_limited_the_same_way():
    ramp = _drive()
    assert _series(ramp, -0.10, 3) == pytest.approx([-0.02, -0.04, -0.06])
    assert _series(ramp, 0.0, 2) == pytest.approx([-0.01, 0.0])


def test_slowing_down_to_a_smaller_speed_stops_at_it():
    ramp = _drive(measured=0.10)
    assert _series(ramp, 0.04, 3) == pytest.approx([0.05, 0.04, 0.04])


def test_drive_ramp_starts_from_the_speed_the_chassis_already_drives_with():
    """Сглаживатель ещё тормозит робота с 0.08 м/с: команда идёт от неё, а не от нуля и не сразу 0.10."""
    assert _series(_drive(measured=0.08), 0.10, 2) == pytest.approx([0.10, 0.10])
    assert _series(_drive(measured=0.08), 0.0, 3) == pytest.approx([0.03, 0.0, 0.0])
    assert _series(_drive(measured=None), 0.10, 1) == pytest.approx([0.02])


@pytest.mark.parametrize("accel, decel, dt", [(0.0, 0.5, 0.1), (0.2, 0.0, 0.1), (0.2, -0.5, 0.1), (0.2, 0.5, 0.0)])
def test_drive_ramp_refuses_a_non_positive_limit_or_tick(accel, decel, dt):
    with pytest.raises(ValueError):
        yag.DriveRamp(accel, decel, dt)


def test_stream_at_rest_is_inside_the_dead_zone_on_both_axes():
    assert yag.stream_at_rest(0.0, 0.0)
    assert yag.stream_at_rest(0.02, -0.05)
    assert not yag.stream_at_rest(0.03, 0.0)
    assert not yag.stream_at_rest(0.0, -0.06)


def test_stream_decays_when_nothing_grows_and_something_falls():
    assert yag.stream_decaying((0.0, 0.4), (0.0, 0.3))
    assert yag.stream_decaying((0.10, -0.2), (0.05, -0.2))
    assert yag.stream_decaying((0.10, -0.4), (0.05, -0.3))
    # Та же команда — защёлкнутый контроллер, а не остаток торможения.
    assert not yag.stream_decaying((0.0, 0.6), (0.0, 0.6))
    # Курс гаснет, а ход растёт — Nav2 уже едет к следующей цели.
    assert not yag.stream_decaying((0.0, 0.3), (0.02, 0.2))
    assert not yag.stream_decaying((0.0, 0.1), (0.0, -0.2))
    # Шум чисел и сдвиг меньше половины шага сглаживателя — не затухание: хвост гаснет по 0.05 м/с и 0.1 рад/с за такт.
    assert not yag.stream_decaying((0.0, -0.6000000000000001), (0.0, -0.6))
    assert not yag.stream_decaying((0.15, 0.30), (0.14, 0.28))


def test_stream_is_steady_when_it_moves_less_than_half_a_step():
    assert yag.stream_steady((0.15, 0.60), (0.15, 0.60))
    assert yag.stream_steady((0.15, 0.30), (0.14, 0.26))
    assert not yag.stream_steady((0.10, 0.30), (0.12, 0.30))
    assert not yag.stream_steady((0.10, 0.30), (0.10, 0.40))


# -- отдача пола: чистая логика ------------------------------------------------------------------------


def _handover(vx=0.0, omega=0.0):
    """Отдача пола с команды подъезда ``(vx, omega)``: ограничители стоят на ней, как в ноде в такт снятия."""
    drive, turn = yag.DriveRamp(_ACCEL, _DECEL, _DT), yag.TurnRamp(_TURN_ACCEL, _DT)
    drive.start(vx)
    turn.start(omega)
    return yag.FloorHandover(drive, turn)


def _play(handover, stream, nav_live=False, start=100.0):
    """Такты отдачи пола по 0.1 с: ``stream[i]`` — команда Nav2 перед тактом (``None`` — новой нет).

    Возвращает опубликованные команды и пояснение последнего такта. ``nav_live`` — одно значение или по такту.
    """
    published, sample, how = [], None, ""
    for index, command in enumerate(stream):
        now = start + _DT * (index + 1)
        if command is not None:
            sample = (command[0], command[1], now)
        live = nav_live[index] if isinstance(nav_live, (list, tuple)) else nav_live
        out, given, how = handover.step(now, sample, live)
        if out is not None:
            published.append(out)
        if given:
            break
    return published, how


def test_handover_with_nav2_silent_is_a_descent_and_one_zero():
    handover = _handover(vx=0.10)
    published, _how = _play(handover, [None] * 2)
    assert _flat(published) == pytest.approx(_flat([(0.05, 0.0), (0.0, 0.0)]))
    assert handover.active  # ноль сказан, но mux ещё держит наш вход
    more, how = _play(handover, [None] * 6, start=100.2)
    assert more == [] and how == "спуск до нуля"


def test_handover_holds_zero_over_the_tail_of_the_smoother():
    """FollowPath закончился, поток гаснет по 0.1 рад/с за такт — это хвост: на колёса он не проходит."""
    stream = [(0.0, 0.5), (0.0, 0.4), (0.0, 0.3), (0.0, 0.2), (0.0, 0.1), (0.0, 0.0), (0.0, 0.0)]
    published, how = _play(_handover(vx=0.10), stream)
    assert _flat(published) == pytest.approx(_flat([(0.05, 0.0)] + [(0.0, 0.0)] * 4))
    assert how.startswith("спуск до нуля, ноль держал 0.")


def test_goal_that_starts_right_after_our_zero_is_still_followed():
    """Чистый сим 12.12.2026: наш ноль, и через такт следующая цель уже крутит корпус. mux держит наш вход ещё
    0.2 с — раньше за это время сглаживатель набирал 0.30…0.40 рад/с, и колёса получали их ступенькой."""
    stream = [(0.0, 0.0), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0), (0.0, -0.1), (0.0, -0.2), (0.0, -0.3)]
    stream += [(0.0, -0.4), (0.0, -0.5), (0.0, -0.6), (0.0, -0.6), (0.0, -0.6)]
    published, how = _play(_handover(omega=0.3), stream, nav_live=True)
    turns = [omega for _vx, omega in published]
    # Спуск 0.3 → 0, ноль; такт тишины под таймаутом mux; новая команда Nav2 — и подъезд идёт за ней.
    assert turns == pytest.approx([0.2, 0.1, 0.0, -0.1, -0.2, -0.3, -0.4, -0.5, -0.6, -0.6])
    assert how == "команда сведена с потоком Nav2"


def test_goal_that_starts_after_the_mux_let_go_is_not_ours():
    """Два такта тишины после нуля — mux уже отдал пол Nav2: дальше поток идёт на колёса сам, подъезд молчит."""
    stream = [(0.0, 0.0)] * 5 + [(0.0, -0.1), (0.0, -0.2)]
    published, how = _play(_handover(omega=0.1), stream, nav_live=True)
    assert [omega for _vx, omega in published] == pytest.approx([0.0])
    assert how == "спуск до нуля"


def test_handover_follows_nav2_that_already_drives_and_ends_on_its_command():
    """Следующая цель: FollowPath жив, поток растёт до 0.6 рад/с и держится — команда идёт к нему и сходится."""
    stream = [(0.0, 0.1 * step) for step in range(1, 7)] + [(0.0, 0.6)] * 6
    published, how = _play(_handover(), stream, nav_live=True)
    turns = [omega for _vx, omega in published]
    assert how == "команда сведена с потоком Nav2"
    assert turns[-1] == pytest.approx(0.6)
    # Первые три такта за потоком не идём (контроллер мог ещё не принять прежнюю цель), дальше — по шагу за такт.
    assert yag.HANDOVER_FOLLOW_AFTER_TICKS == yag.ENGAGE_AFTER_TICKS == 3
    assert turns == pytest.approx([0.0, 0.0, 0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    assert max(abs(b - a) for a, b in zip([0.0] + turns, turns)) <= _TURN_ACCEL * _DT + 1e-9


def test_handover_does_not_stop_on_a_stream_that_still_changes():
    """Сошлись на такт, а поток ещё разгоняется: отдать пол сейчас — через 0.2 с таймаута mux будет ступенька."""
    stream = [(0.0, 0.2)] * 3 + [(0.0, 0.3), (0.0, 0.4), (0.0, 0.5), (0.0, 0.6)]
    handover = _handover()
    published, how = _play(handover, stream, nav_live=True)
    assert how == "веду команду к потоку Nav2"
    assert handover.active
    assert [omega for _vx, omega in published] == pytest.approx([0.0, 0.0, 0.0, 0.1, 0.2, 0.3, 0.4])


def test_handover_follows_a_slowing_stream_only_while_follow_path_is_live():
    """Тот же гаснущий поток: при живом FollowPath это команда контроллера (сбавил ход), без него — хвост."""
    stream = [(0.15, 0.3), (0.15, 0.3), (0.15, 0.3), (0.12, 0.2), (0.10, 0.1)]
    live, _how = _play(_handover(), stream, nav_live=True)
    tail, _how = _play(_handover(), stream, nav_live=False)
    assert live[-1][0] > 0.0 and live[-1][1] > 0.0
    assert all(command == (0.0, 0.0) for command in tail)


def test_handover_gives_recovery_the_floor_without_a_step():
    """FollowPath не жив, а поток растёт — дерево начало recovery (Spin): команда идёт к нему, а не ждёт нуля."""
    tail = [(0.0, 0.3), (0.0, 0.2), (0.0, 0.1)]
    stream = tail + [(0.0, -0.1 * step) for step in range(1, 7)] + [(0.0, -0.6)] * 4
    published, how = _play(_handover(), stream, nav_live=False)
    assert how == "команда сведена с потоком Nav2"
    assert list(published[-1]) == pytest.approx([0.0, -0.6])
    # Хвост прежней цели (0.3 → 0.1) под нулём, дальше — за разворотом recovery по шагу за такт.
    turns = [omega for _vx, omega in published]
    assert turns == pytest.approx([0.0, 0.0, 0.0, -0.1, -0.2, -0.3, -0.4, -0.5, -0.6, -0.6])


def test_handover_never_outlasts_the_cap():
    """Nav2 едет по пути и команда меняется каждый такт — сойтись не с чем: через HANDOVER_CAP_S пол отдан как есть."""
    stream = [(0.10, 0.2 if step % 2 else 0.4) for step in range(60)]
    published, how = _play(_handover(), stream, nav_live=True)
    assert how == "поток Nav2 не унялся за срок"
    assert len(published) * _DT == pytest.approx(yag.HANDOVER_CAP_S, abs=1.5 * _DT)
    assert all(_within_limits(a, b) for a, b in _drive_steps(published))


def test_handover_starts_over_after_reset():
    handover = _handover(vx=0.10)
    _play(handover, [None])
    assert handover.active
    handover.reset()
    assert not handover.active


# -- замкнутый цикл --------------------------------------------------------------------------------


def _move(pose, vx, omega, dt=_DT):
    x, y, yaw = pose
    pivot_x = x - _PIVOT_BACK_M * math.cos(yaw) + vx * dt * math.cos(yaw)
    pivot_y = y - _PIVOT_BACK_M * math.sin(yaw) + vx * dt * math.sin(yaw)
    yaw += omega * dt
    return pivot_x + _PIVOT_BACK_M * math.cos(yaw), pivot_y + _PIVOT_BACK_M * math.sin(yaw), yaw


def _run(pose, drive=None):
    """Замкнутый цикл до ``done`` и спуск до нуля после него: (поза, [(ход, курс)], done, время до done)."""
    stage = yag.ApproachStage()
    turn = yag.TurnRamp(_TURN_ACCEL, _DT)
    commands, elapsed, done = [], 0.0, False
    while elapsed < _HORIZON_S:
        step = stage.step(pose, GOAL, _XY, _YAW, _MAX_V, _MAX_W)
        assert step is not None
        if step.done:
            done = True
            break
        vx = step.vx if drive is None else drive.step(step.vx)
        omega = turn.step(step.omega)
        commands.append((vx, omega))
        pose = _move(pose, vx, omega)
        elapsed += _DT
    while drive is not None and commands and commands[-1] != (0.0, 0.0):
        commands.append((drive.step(0.0), turn.step(0.0)))
        pose = _move(pose, *commands[-1])
    return pose, commands, done, elapsed


def _drive_steps(commands, first=0.0):
    speeds = [first] + [vx for vx, _omega in commands]
    return list(zip(speeds, speeds[1:]))


def _within_limits(previous, current):
    if previous * current < 0.0 or abs(current) < abs(previous):
        return abs(current - previous) <= _DOWN + 1e-9
    return abs(current - previous) <= _UP + 1e-9


# Нос на точку, до неё 0.24 м: подъезд едет вперёд, у точки доворачивает на 90°.
STRAIGHT_IN = (-0.24, 0.0, 0.0)
GOAL_ACROSS = (0.0, 0.0, math.radians(90.0))


def test_decision_alone_steps_the_drive_by_the_whole_speed():
    """Без ограничителя: первый же такт 0.10 м/с и такт спустя после точки — ноль."""
    _pose, commands, done, _elapsed = _run(STRAIGHT_IN)
    assert done
    assert commands[0][0] == pytest.approx(yag.APPROACH_MAX_VX_M_S)
    assert max(abs(b - a) for a, b in _drive_steps(commands)) == pytest.approx(yag.APPROACH_MAX_VX_M_S)


def test_ramped_drive_has_no_step_above_the_limits_and_still_arrives():
    pose, commands, done, elapsed = _run(STRAIGHT_IN, _drive())
    assert done, f"не сошлось за {elapsed:.1f} с"
    assert all(_within_limits(a, b) for a, b in _drive_steps(commands))
    assert commands[-1] == (0.0, 0.0)
    assert yag.pose_distance(pose, GOAL) <= yag.APPROACH_TARGET_M
    # Цена разгона — меньше секунды на подъезд.
    _pose, _commands, _done, bare = _run(STRAIGHT_IN)
    assert 0.0 <= elapsed - bare <= 1.0


def test_ramped_drive_converges_across_the_whole_window():
    """Сетка стартовых поз окна (576): сходятся все, шаги хода в пределах, точность не хуже, чем без ограничителя.

    Вне окна checker'а подъезд кончался и раньше — когда остаётся одно боковое смещение, которое прямым ходом не
    убрать (12 поз сетки). С ограничителем хода таких не больше, а дистанция у остальных меняется в пределах сантиметра.
    """
    slowest, outside_bare, outside_ramped = 0.0, 0, 0
    for distance in (0.05, 0.12, 0.18, 0.24):
        for around_deg in range(0, 360, 30):
            for yaw_deg in range(-180, 180, 30):
                around = math.radians(around_deg)
                start = (distance * math.cos(around), distance * math.sin(around), math.radians(yaw_deg))
                bare_pose, _c0, bare_done, bare = _run(start)
                pose, commands, done, elapsed = _run(start, _drive())
                where = (distance, around_deg, yaw_deg)
                assert bare_done and done, where
                assert all(_within_limits(a, b) for a, b in _drive_steps(commands)), where
                # Курс после спуска — глубже допуска checker'а на тот же запас, с которым подъезд доворачивает.
                assert abs(yag.shortest_yaw(pose[2], GOAL[2])) <= _YAW - yag.FINISH_YAW_MARGIN_RAD, where
                assert yag.pose_distance(pose, GOAL) <= yag.pose_distance(bare_pose, GOAL) + 0.01, where
                outside_bare += yag.pose_distance(bare_pose, GOAL) > _XY
                outside_ramped += yag.pose_distance(pose, GOAL) > _XY
                slowest = max(slowest, elapsed - bare)
    assert outside_ramped <= outside_bare
    assert slowest <= 1.0


# -- сторож: оборвали или доехала ----------------------------------------------------------------------


def test_latest_status_is_the_one_of_the_goal_accepted_last():
    assert latest_status([]) is None
    goals = [("a", 10.0, fo.STATUS_ABORTED), ("b", 30.0, fo.STATUS_SUCCEEDED), ("c", 20.0, fo.STATUS_CANCELED)]
    assert latest_status(goals) == fo.STATUS_SUCCEEDED


def test_cut_short_is_cancel_or_abort_never_success():
    assert CUT_SHORT == {fo.STATUS_CANCELING, fo.STATUS_CANCELED, fo.STATUS_ABORTED}
    assert fo.STATUS_SUCCEEDED not in CUT_SHORT and not (CUT_SHORT & fo.FOLLOW_ACTIVE)


# -- нода ------------------------------------------------------------------------------------------

_TO_POSE = PARENT_STATUS_TOPICS[0][1]
NOW_S = 100.0
NODE_GOAL = (-1.0, 4.5, 0.0)
# Нос на точку, до неё 0.20 м: решение — ход 0.10 м/с без поворота.
DRIVING_IN = (NODE_GOAL[0] - 0.20, NODE_GOAL[1], 0.0)
# У точки, курс в допуске: done.
ARRIVED = (NODE_GOAL[0] - 0.05, NODE_GOAL[1], math.radians(2.0))
# У точки, нос на 120° от курса цели: решение — доворот −0.6 рад/с без хода.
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


def _twist(vx: float, wz: float):
    return types.SimpleNamespace(linear=types.SimpleNamespace(x=vx), angular=types.SimpleNamespace(z=wz))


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


def _flat(pairs):
    """Пары «ход, курс» одним списком чисел: ``pytest.approx`` вложенные структуры не сравнивает."""
    return [value for pair in pairs for value in pair]


def _descent(node):
    """Команды ноды после «полного хода»: спуск 0.10 → 0.05 → 0 без поворота."""
    commands = _commands(node)
    assert _flat(commands[:2]) == pytest.approx(_flat([(0.05, 0.0), (0.0, 0.0)]))
    return commands


def _stand(node, pose):
    node._yaw._buffer.lookup_transform = lambda *args: _tf(pose)


def _tick(node, ticks=1, nav=None):
    """Такты ноды по 0.1 с. ``nav`` — команды Nav2 в ``/cmd_vel``, по одной перед каждым тактом (``None`` — молчит)."""
    for index in range(ticks):
        node.clock["t"] += _DT
        if nav is not None and nav[index] is not None:
            node._yaw._on_nav_cmd(_twist(*nav[index]))
        node._yaw._tick()


@pytest.fixture
def watchdog(node_params):
    """Живые родитель и FollowPath; поза по TF — нос на точку в 0.20 м; план короткий, одометрия стоит."""
    node_params["nav2_params_file"] = str(NAV2)
    node = FollowPathWatchdogNode()
    yaw = node._yaw
    node.clock = {"t": NOW_S}
    yaw._now = lambda: node.clock["t"]
    yaw._tf2 = types.SimpleNamespace(
        TransformListener=lambda buffer, owner: types.SimpleNamespace(tf_sub=object(), tf_static_sub=object())
    )
    _stand(node, DRIVING_IN)
    _status(node, _TO_POSE, fo.STATUS_EXECUTING)
    _status(node, FOLLOW_STATUS_TOPIC, fo.STATUS_EXECUTING)
    yaw._on_plan(_plan((NODE_GOAL[0] - 0.3, NODE_GOAL[1])))
    return node


def _at_full_speed(node):
    """Пол взят, ход разогнан до потолка подъезда; команды до этого места из списка убраны."""
    _tick(node, _SILENT_TICKS + 5)
    assert list(_commands(node)[-1]) == pytest.approx([yag.APPROACH_MAX_VX_M_S, 0.0])
    {topic: pub for topic, pub in node.publishers}[YAW_AT_GOAL_CMD_VEL_TOPIC].messages.clear()


def test_node_reads_the_drive_limits_from_the_params_file(watchdog):
    assert [watchdog._yaw._drive_accel, watchdog._yaw._drive_decel] == pytest.approx([_ACCEL, _DECEL])


def test_node_gains_speed_by_the_limit_instead_of_one_step(watchdog):
    """Раньше первая же команда была 0.10 м/с. Теперь — пять тактов разгона с места."""
    _tick(watchdog, _SILENT_TICKS + 7)
    assert [vx for vx, _wz in _commands(watchdog)] == pytest.approx([0.02, 0.04, 0.06, 0.08, 0.10, 0.10, 0.10])


def test_node_takes_the_floor_from_the_speed_the_chassis_drives_with(watchdog):
    """Сглаживатель Nav2 ещё везёт робота на 0.08 м/с: подъезд продолжает с неё, а не с нуля."""
    yaw = watchdog._yaw
    for _ in range(_SILENT_TICKS + 2):
        yaw._on_odom(_odom(drive=0.08))
        _tick(watchdog)
    assert [vx for vx, _wz in _commands(watchdog)] == pytest.approx([0.10, 0.10])


def test_node_brakes_from_the_speed_of_the_chassis_when_it_only_has_to_turn(watchdog):
    """Пол взят на ходу 0.08 м/с, а решение — доворот на месте: ход гасится торможением, не одним нулём."""
    yaw = watchdog._yaw
    _stand(watchdog, AT_POINT_FACING_AWAY)
    for _ in range(_SILENT_TICKS + 3):
        yaw._on_odom(_odom(drive=0.08))
        _tick(watchdog)
    assert [vx for vx, _wz in _commands(watchdog)] == pytest.approx([0.03, 0.0, 0.0])
    assert [wz for _vx, wz in _commands(watchdog)] == pytest.approx([-0.1, -0.2, -0.3])


def test_arrival_is_a_descent_to_zero_then_silence(watchdog):
    """Доехали: 0.10 → 0.05 → 0 и тишина. Ноль ровно один, он последний."""
    _at_full_speed(watchdog)
    _stand(watchdog, ARRIVED)
    _tick(watchdog, 20)
    assert len(_descent(watchdog)) == 2
    assert watchdog._yaw._floor is False and watchdog._yaw._hold is None


def test_finished_follow_path_is_a_descent_too(watchdog):
    """Контроллер принял цель, пока подъезд ехал (FollowPath SUCCEEDED): тот же спуск, а не ступенька 0.10 → 0."""
    _at_full_speed(watchdog)
    _status(watchdog, FOLLOW_STATUS_TOPIC, fo.STATUS_SUCCEEDED)
    _tick(watchdog, 20)
    assert len(_descent(watchdog)) == 2
    assert watchdog._yaw._floor is False


def test_turn_winds_down_by_its_own_limit(watchdog):
    """Доворот упёрся в max_vel_theta 0.3 рад/с (#6783), FollowPath закончился: курс сходит по 0.1 рад/с за такт."""
    _stand(watchdog, AT_POINT_FACING_AWAY)
    _tick(watchdog, _SILENT_TICKS + 4)
    _status(watchdog, FOLLOW_STATUS_TOPIC, fo.STATUS_SUCCEEDED)
    _tick(watchdog, 20)
    assert [wz for _vx, wz in _commands(watchdog)] == pytest.approx([-0.1, -0.2, -0.3, -0.3, -0.2, -0.1, 0.0])
    assert watchdog._yaw._floor is False


@pytest.mark.parametrize("status", [fo.STATUS_ABORTED, fo.STATUS_CANCELING, fo.STATUS_CANCELED])
def test_cut_short_follow_path_gives_the_floor_back_with_one_zero_at_once(watchdog, status):
    """Срыв или отмена FollowPath: спуска и ожидания нет — пол сразу нужен recovery и «стоп»."""
    _at_full_speed(watchdog)
    _status(watchdog, FOLLOW_STATUS_TOPIC, status)
    _tick(watchdog, 20, nav=[(0.0, 0.4)] * 20)
    assert _commands(watchdog) == [(0.0, 0.0)]
    assert watchdog._yaw._floor is False


@pytest.mark.parametrize("status", [fo.STATUS_ABORTED, fo.STATUS_CANCELING, fo.STATUS_CANCELED])
def test_cut_short_parent_gives_the_floor_back_with_one_zero_at_once(watchdog, status):
    _at_full_speed(watchdog)
    _status(watchdog, _TO_POSE, status)
    _tick(watchdog, 20)
    assert _commands(watchdog) == [(0.0, 0.0)]


def test_newer_goal_decides_whether_the_trip_was_cut_short(watchdog):
    """Прошлую цель когда-то сорвали, нынешняя доехала: это не обрыв — спуск."""
    _at_full_speed(watchdog)
    for subscribed_topic, callback in watchdog.subscriptions:
        if subscribed_topic == FOLLOW_STATUS_TOPIC:
            old = types.SimpleNamespace(
                goal_id=types.SimpleNamespace(uuid=bytes([7]) * 16), stamp=types.SimpleNamespace(sec=50, nanosec=0)
            )
            new = types.SimpleNamespace(
                goal_id=types.SimpleNamespace(uuid=bytes([1]) * 16), stamp=types.SimpleNamespace(sec=100, nanosec=0)
            )
            callback(
                types.SimpleNamespace(
                    status_list=[
                        types.SimpleNamespace(goal_info=old, status=fo.STATUS_ABORTED),
                        types.SimpleNamespace(goal_info=new, status=fo.STATUS_SUCCEEDED),
                    ]
                )
            )
    _tick(watchdog, 20)
    assert len(_descent(watchdog)) == 2


def test_decision_back_during_the_descent_resumes_without_a_new_wait(watchdog):
    """Поза пропала на такт (TF) и вернулась: спуск начат, пол ещё наш — подъезд едет дальше с той же команды."""
    _at_full_speed(watchdog)
    watchdog._yaw._buffer.lookup_transform = lambda *args: (_ for _ in ()).throw(ValueError("нет TF"))
    _tick(watchdog)
    _stand(watchdog, DRIVING_IN)
    _tick(watchdog, 3)
    assert [vx for vx, _wz in _commands(watchdog)] == pytest.approx([0.05, 0.07, 0.09, 0.10])
    assert watchdog._yaw._floor is True


# -- отдача пола в ноде: хвост сглаживателя под нулём, едущему Nav2 — без ступеньки ---------------------------


def _arrive(node):
    """Цель в допуске, и контроллер её принял: поза у точки, FollowPath SUCCEEDED (поток дальше — хвост)."""
    _stand(node, ARRIVED)
    _status(node, FOLLOW_STATUS_TOPIC, fo.STATUS_SUCCEEDED)


def _zeros_after_descent(node):
    commands = _descent(node)
    assert all(command == (0.0, 0.0) for command in commands[1:])
    return len(commands) - 1


def test_zero_is_held_while_the_smoother_brakes_what_dwb_asked_under_our_floor(watchdog):
    """Стенд 11.12: после снятия пола на колёса проходил хвост торможения сглаживателя, до 0.24 рад/с.

    Поток гаснет по 0.1 рад/с за такт: 0.4 → 0.3 → 0.2 → 0.1 → 0. Нода держит ноль, пока он не встал.
    """
    _at_full_speed(watchdog)
    _arrive(watchdog)
    stream = [(0.0, 0.5), (0.0, 0.4), (0.0, 0.3), (0.0, 0.2), (0.0, 0.1), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0)]
    _tick(watchdog, len(stream), nav=stream)
    # Спуск занял такт (поток 0.5), ноль сказан при потоке 0.4 и держался при 0.3, 0.2, 0.1; на 0.0 — тишина.
    assert _zeros_after_descent(watchdog) == 4
    assert watchdog._yaw._floor is False


def test_floor_is_ours_while_the_zero_is_held(watchdog):
    _at_full_speed(watchdog)
    _arrive(watchdog)
    _tick(watchdog, 3, nav=[(0.0, 0.5), (0.0, 0.4), (0.0, 0.3)])
    assert watchdog._yaw._floor is True
    _tick(watchdog, 4, nav=[(0.0, 0.2), (0.0, 0.1), (0.0, 0.0), (0.0, 0.0)])
    assert watchdog._yaw._floor is False


def test_next_goal_that_already_drives_gets_the_floor_without_a_step(watchdog):
    """Цели подряд (чистый сим 12.12.2026): прежняя принята, следующая уже крутит корпус к пути.

    До правки пол возвращался через 0.2 с после нашего нуля, и на колёса шла ступенька 0 → 0.28…0.45 рад/с.
    Теперь команда идёт к потоку Nav2 по 0.1 рад/с за такт и последняя наша команда — та, что шлёт он сам.
    """
    _at_full_speed(watchdog)
    _arrive(watchdog)
    # Хвост прежней цели гаснет два такта, затем новая цель: FollowPath снова жив, план уходит далеко.
    _tick(watchdog, 2, nav=[(0.0, 0.2), (0.0, 0.1)])
    _status(watchdog, FOLLOW_STATUS_TOPIC, fo.STATUS_EXECUTING, goal=2, stamp_s=101)
    far = (NODE_GOAL[0] + 6.0, NODE_GOAL[1])
    watchdog._yaw._on_odom(_odom())
    start = (NODE_GOAL[0], NODE_GOAL[1])
    watchdog._yaw._on_plan(_plan(start, tail=(far[0], far[1], 0.0), stamp_s=watchdog.clock["t"]))
    stream = [(0.0, -0.1 * step) for step in range(1, 7)] + [(0.0, -0.6)] * 6
    for sample in stream:
        watchdog._yaw._on_odom(_odom())
        _tick(watchdog, 1, nav=[sample])
    commands = _commands(watchdog)
    turns = [wz for _vx, wz in commands]
    assert watchdog._yaw._floor is False
    assert list(commands[-1]) == pytest.approx([0.0, -0.6])  # последняя команда подъезда — команда Nav2
    assert max(abs(b - a) for a, b in zip(turns, turns[1:])) <= _TURN_ACCEL * _DT + 1e-9
    assert all(_within_limits(a, b) for a, b in _drive_steps(commands, first=yag.APPROACH_MAX_VX_M_S))


def test_latched_controller_gets_the_floor_back_without_a_step(watchdog):
    """Подъезд довёл курс, а контроллер цель не принял и крутит своё 0.6 рад/с: пол ему — сведением, не нулём."""
    _at_full_speed(watchdog)
    _stand(watchdog, ARRIVED)  # FollowPath по-прежнему EXECUTING
    _tick(watchdog, 12, nav=[(0.0, 0.6)] * 12)
    turns = [wz for _vx, wz in _commands(watchdog)]
    # Три такта контроллеру на то, чтобы принять цель; не принял — команда идёт к его потоку.
    assert turns == pytest.approx([0.0, 0.0, 0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    assert watchdog._yaw._floor is False


def test_silent_stream_is_nothing_to_wait_for(watchdog):
    """Сообщений в /cmd_vel больше нет (сглаживатель встал и замолчал): последний замер не держит пол."""
    _at_full_speed(watchdog)
    _arrive(watchdog)
    _tick(watchdog, 8, nav=[(0.0, 0.5), (0.0, 0.4), None, None, None, None, None, None])
    assert _zeros_after_descent(watchdog) == 1
    assert watchdog._yaw._floor is False


def test_stream_at_rest_from_the_start_costs_one_zero(watchdog):
    _at_full_speed(watchdog)
    _arrive(watchdog)
    _tick(watchdog, 8, nav=[(0.0, 0.0)] * 8)
    assert _zeros_after_descent(watchdog) == 1


def test_floor_is_not_held_longer_than_the_cap(watchdog):
    """Контроллер цель не принял и дёргает команду каждый такт — сойтись не с чем: через HANDOVER_CAP_S пол отдан,
    в журнале — предупреждение."""
    _at_full_speed(watchdog)
    _stand(watchdog, ARRIVED)  # FollowPath по-прежнему EXECUTING
    stream = [(0.0, 0.2 if index % 2 else 0.4) for index in range(40)]
    _tick(watchdog, len(stream), nav=stream)
    commands = _commands(watchdog)
    assert len(commands) * _DT == pytest.approx(yag.HANDOVER_CAP_S, abs=1.5 * _DT)
    assert watchdog._yaw._floor is False
    warnings = [call.args[0] for call in watchdog.get_logger().warning.call_args_list]
    assert any("#5482" in line and "не унялся" in line for line in warnings)


def test_stale_sample_from_before_the_approach_is_not_a_stream(watchdog):
    """Замер старше STREAM_FRESH_S — не поток: его могли оставить с прошлого подъезда."""
    yaw = watchdog._yaw
    yaw._on_nav_cmd(_twist(0.0, 0.6))
    _at_full_speed(watchdog)
    assert watchdog.clock["t"] - yaw._nav_cmd[2] > yag.STREAM_FRESH_S
    _arrive(watchdog)
    _tick(watchdog, 8)
    assert _zeros_after_descent(watchdog) == 1


# -- поток Nav2 — из-за ворот, только пока пол у подъезда ---------------------------------------------


def test_nav_stream_is_behind_a_gate_with_a_queue_of_one(watchdog):
    args, kwargs = watchdog.subscription_options[NAV_CMD_VEL_TOPIC]
    assert args == (1,)
    assert kwargs["callback_group"] is watchdog._yaw._nav_gate
    assert watchdog._yaw._nav_gate.is_open is False


def test_nav_gate_opens_every_tick_while_the_floor_is_ours_and_never_otherwise(watchdog):
    yaw = watchdog._yaw
    opened = []
    yaw._nav_gate = types.SimpleNamespace(open=lambda: opened.append(watchdog.clock["t"]))
    _tick(watchdog, _SILENT_TICKS)
    assert opened == []  # пол ещё не наш
    _tick(watchdog, 6)
    assert len(opened) == 5  # пол взят первым из шести тактов, ворота — со следующего
    _stand(watchdog, ARRIVED)
    _tick(watchdog, 20)
    assert yaw._floor is False
    settled = len(opened)
    _tick(watchdog, 10)
    assert len(opened) == settled  # пол отдан — поток Nav2 узел больше не будит
