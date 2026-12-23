"""Стоп по пути остановки (#7016): быстрее 0.3 м/с и на крутой дуге сторож тормозит раньше постоянных порогов.

Заезды ниже — расчёт, а не замер: ``ride`` повторяет цепочку робота (лидар 10 Гц, такт сторожа 20 Гц, ограничитель
diff_drive_controller, отклик колеса 0.07 с), как она намерена 21.12.2026 на прямой до 0.2 м/с и на развороте до
1.0 рад/с (#6733, #6783). Что быстрее — сверить на полу рулеткой.
"""

import math
from collections import deque
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
import yaml

from rob_box_teleop import proximity as px

REPO = Path(__file__).resolve().parents[3]
CONTROLLERS = REPO / "docker" / "main" / "config" / "controllers" / "controller_manager.yaml"

#: Корпус и ось разворота на роботе (nav2_params.yaml) и та же рама с осью Gazebo — у задних колёс.
BODY = px.Body(-0.3036, 0.3064, -0.3025, 0.3025, -0.02)
SIM_BODY = replace(BODY, rotation_center_x=-0.146)
TH = px.Thresholds()
#: Только постоянные пороги, как до #7016.
CONSTANT = replace(TH, free_reach_m=100.0)


def line(x0, y0, x1, y1, step=0.02):
    """Стена от точки до точки."""
    count = int(round(math.hypot(x1 - x0, y1 - y0) / step)) + 1
    return np.column_stack((np.linspace(x0, x1, count), np.linspace(y0, y1, count)))


def wall_ahead(gap, v=1.0):
    """Стена поперёк хода в ``gap`` от носа, при ``v`` < 0 — от кормы."""
    x = BODY.x_max + gap if v > 0.0 else BODY.x_min - gap
    return line(x, -1.5, x, 1.5)


def wall_beside(gap, side):
    """Стена вдоль борта: ``side`` 1 — слева, -1 — справа."""
    y = side * (BODY.y_max + gap)
    return line(-2.0, y, 3.0, y)


def in_robot_frame(world, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    d = world - (x, y)
    return np.column_stack((c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]))


def zone_now(points, v, w=0.0, th=TH, body=BODY):
    return px.classify(px.nearest_threat(body, points, v, w, th), th)


# -- порог на прямой ----------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    "v,limit",
    [(0.05, 0.20), (0.15, 0.20), (0.3, 0.20), (0.35, 0.230), (0.4, 0.267), (0.5, 0.349), (0.8, 0.662), (1.0, 0.926)],
)
def test_forward_stop_grows_with_speed_above_03(v, limit):
    """До 0.3 м/с порог прежний, быстрее — путь остановки с запасом 5 см; назад — то же, что вперёд."""
    assert px.forward_stop(v, TH) == pytest.approx(limit, abs=1e-3)
    for speed in (v, -v):
        assert zone_now(wall_ahead(limit - 0.005, speed), speed) == px.ZONE_STOP
        assert zone_now(wall_ahead(limit + 0.005, speed), speed) != px.ZONE_STOP


def test_stop_travel_is_reaction_plus_braking():
    path, turn = px.stop_travel(-0.5, 1.0, TH)
    assert path == pytest.approx(0.5 * 0.32 + 0.25 / 1.8)
    assert turn == pytest.approx(0.32 + 1.0 / 5.4)


def test_controller_brakes_at_least_as_hard_as_the_guard_expects():
    """Торможение и потолок скорости берутся из настроек колёс: ослабят тормоз или поднимут потолок — тест напомнит."""
    limits = yaml.safe_load(CONTROLLERS.read_text(encoding="utf-8"))["diff_drive_controller"]["ros__parameters"]
    assert TH.brake_mps2 <= -limits["linear.x.max_deceleration"]
    assert TH.turn_brake_radps2 <= -limits["angular.z.max_deceleration"]
    assert (TH.top_speed_mps, TH.top_turn_radps) == (limits["linear.x.max_velocity"], limits["angular.z.max_velocity"])


@pytest.mark.parametrize(
    "wrong",
    [
        {"reaction_s": -0.1},
        {"free_reach_m": -0.1},
        {"free_reach_m": float("nan")},
        {"brake_mps2": 0.0},
        {"turn_brake_radps2": -1.0},
        {"top_speed_mps": 0.0},
        {"top_turn_radps": float("nan")},
        {"brake_margin_m": -0.01},
        {"brake_margin_m": 0.2},
    ],
)
def test_thresholds_reject_a_meaningless_stop_path(wrong):
    with pytest.raises(ValueError):
        px.Thresholds(**wrong)


# -- езда Nav2 и разворот на месте — как были ------------------------------------------------------------------


@pytest.mark.parametrize("body", [BODY, SIM_BODY])
@pytest.mark.parametrize(
    "v,w", [(0.15, 0.0), (0.15, 0.3), (0.15, -0.3), (-0.1, 0.3), (0.0, 0.3), (0.0, 1.0), (0.02, -2.0)]
)
def test_nav2_driving_and_spinning_in_place_keep_the_constant_thresholds(body, v, w):
    """0.15 м/с с 0.3 рад/с (DWB и Spin) и разворот на месте: ответ сторожа тот же, что без правила, — на роботе и в
    симе. Проверено на стенах со всех сторон, от касания до 0.5 м."""
    rng = np.random.default_rng(7016)
    for _ in range(200):
        points = rng.uniform((-0.9, -0.9), (0.9, 0.9), (40, 2))
        assert px.nearest_threat(body, points, v, w, TH) == px.nearest_threat(body, points, v, w, CONSTANT)


def test_nav2_speeds_are_inside_the_free_reach():
    for body in (BODY, SIM_BODY):
        assert px.stop_reach(body, 0.15, 0.3, TH) <= TH.free_reach_m
    assert px.stop_reach(BODY, 0.25, 0.3, TH) > TH.free_reach_m


def test_margin_grows_from_zero_so_that_there_is_no_jump_at_the_free_reach():
    assert px.stop_margin(TH.free_reach_m, TH) == 0.0
    assert px.stop_margin(TH.free_reach_m + 0.02, TH) == pytest.approx(0.02)
    assert px.stop_margin(1.0, TH) == TH.brake_margin_m


# -- геометрия: стоит только то, что корпус заденет ---------------------------------------------------------------


@pytest.mark.parametrize("v", [0.3, 0.5, 0.8, 1.0, -0.6])
@pytest.mark.parametrize("offset,yaw_deg", [(0.0, 0.0), (0.05, 0.0), (-0.03, 2.0)])
def test_fast_drive_through_the_090_doorway_never_stops(v, offset, yaw_deg):
    """Проём 0.90 м (самый узкий, решение Шифу 05.11): косяки в стороне от пути, стоп по ним не нужен и на 1 м/с."""
    door = np.vstack((line(1.0, 0.45, 1.0, 2.5), line(1.0, -2.5, 1.0, -0.45), line(1.0, 0.45, 1.1, 0.45)))
    zones = {zone_now(in_robot_frame(door, x, offset, math.radians(yaw_deg)), v) for x in np.arange(-0.6, 2.2, 0.02)}
    assert px.ZONE_STOP not in zones


def test_arc_stops_for_what_the_corner_will_hit_and_not_for_its_mirror_twin():
    """0.5 м/с влево с 1.0 рад/с: левый угол к остановке придёт в (0.41, 0.50). Точка рядом с ним в 0.23 м от корпуса —
    стоп, такая же справа — нет: корпус от неё уходит. Постоянные пороги не видели обеих."""
    hit, twin = [(0.42, 0.50), (0.43, 0.50)], [(0.42, -0.50), (0.43, -0.50)]
    assert BODY.gap(*hit[0]) > TH.stop_m
    assert zone_now(np.array(hit), 0.5, 1.0, CONSTANT) == px.ZONE_WARN
    assert zone_now(np.array(hit), 0.5, 1.0) == px.ZONE_STOP
    assert zone_now(np.array(twin), 0.5, 1.0) != px.ZONE_STOP
    assert zone_now(np.array(twin), 0.5, -1.0) == px.ZONE_STOP


def test_straight_ahead_the_rest_is_the_gap_minus_the_travel():
    points = np.array([(BODY.x_max + 0.5, 0.0), (BODY.x_max + 0.32, 0.2), (BODY.x_max + 0.25, 0.0), (0.0, 0.40)])
    gap = np.array([0.5, 0.32, 0.25, 0.0975])
    travel = px.stop_travel(0.5, 0.0, TH)[0]
    left = px.left_after_stop(BODY, points, gap, 0.5, 0.0, TH)
    assert left[:3] == pytest.approx(gap[:3] - travel)  # третью корпус накроет — меньше нуля
    assert left[3] == pytest.approx(0.0975)  # борт проходит мимо


def test_poses_end_where_the_wheels_stop():
    """Последняя поза — весь путь остановки; на дуге ось едет по окружности ``v/w``, пока оба тормозят поровну."""
    x, y, yaw = px.stop_poses(BODY, 0.9, 0.0, TH)
    assert (x[0], y[0], yaw[0]) == (BODY.rotation_center_x, 0.0, 0.0)
    assert x[-1] - x[0] == pytest.approx(px.stop_travel(0.9, 0.0, TH)[0])
    v, w = 0.3, -0.9  # торможение 0.9 и 2.7: останавливаются вместе
    x, y, yaw = px.stop_poses(BODY, v, w, TH)
    assert yaw[-1] == pytest.approx(-px.stop_travel(v, w, TH)[1])
    centre = (BODY.rotation_center_x, v / w)
    assert np.hypot(x - centre[0], y - centre[1]) == pytest.approx(np.full(len(x), abs(v / w)), abs=1e-3)


def test_poses_keep_the_speed_until_the_stop_arrives_and_brake_after_it():
    """0.9 м/с: 0.32 с корпус едет как ехал, потом секунду тормозит на 0.9 м/с²."""
    x, _, _ = px.stop_poses(BODY, 0.9, 0.0, TH)
    t = np.linspace(0.0, 1.32, len(x))
    assert x - x[0] == pytest.approx(0.9 * t - 0.45 * np.maximum(t - 0.32, 0.0) ** 2)


@pytest.mark.parametrize("v,w", [(0.05, 2.0), (1.0, 0.1)])
def test_poses_last_until_both_the_drive_and_the_turn_have_stopped(v, w):
    x, y, yaw = px.stop_poses(BODY, v, w, TH)
    path, turn = px.stop_travel(v, w, TH)
    assert yaw[-1] == pytest.approx(turn)
    assert np.hypot(np.diff(x), np.diff(y)).sum() == pytest.approx(path)


@pytest.mark.parametrize("body", [BODY, SIM_BODY])
def test_swing_radius_reaches_the_corner_farthest_from_the_axis(body):
    corners = [(x, y) for x in (body.x_min, body.x_max) for y in (body.y_min, body.y_max)]
    assert body.swing_radius == max(math.hypot(x - body.rotation_center_x, y) for x, y in corners)


def rest_by_outline(body, points, v, w):
    """Наименьшее расстояние от точек до корпуса за торможение, посчитанное иначе, чем в стороже: контур точками через
    4 мм ставится в каждую позу. ``nan`` — корпус точку накрыл (она слева от всех четырёх сторон)."""
    corners = np.array(
        [(body.x_min, body.y_min), (body.x_max, body.y_min), (body.x_max, body.y_max), (body.x_min, body.y_max)]
    )
    outline = np.vstack([line(*a, *b, step=0.004) for a, b in zip(corners, np.roll(corners, -1, axis=0))])
    rest, covered = np.full(len(points), math.inf), np.zeros(len(points), dtype=bool)
    for x, y, yaw in zip(*px.stop_poses(body, v, w, TH)):
        turn = np.array([(math.cos(yaw), math.sin(yaw)), (-math.sin(yaw), math.cos(yaw))])
        hull, sides = ((some - (body.rotation_center_x, 0.0)) @ turn + (x, y) for some in (outline, corners))
        rest = np.minimum(rest, np.hypot(*(points[:, None] - hull).transpose(2, 0, 1)).min(axis=1))
        along, to = np.roll(sides, -1, axis=0) - sides, points[:, None] - sides
        covered |= np.all(along[:, 0] * to[:, :, 1] - along[:, 1] * to[:, :, 0] > 0.0, axis=1)
    return np.where(covered, math.nan, rest)


@pytest.mark.parametrize("body", [BODY, SIM_BODY])
@pytest.mark.parametrize("v,w", [(0.6, 1.0), (0.3, -2.0), (-0.5, 1.5), (0.8, 0.0)])
def test_rest_after_the_stop_matches_the_outline_driven_through_the_poses(body, v, w):
    points = np.random.default_rng(7016).uniform(-1.1, 1.1, (300, 2))
    gap = np.array([body.gap(x, y) for x, y in points])
    points, gap = points[gap > 0.0], gap[gap > 0.0]
    left, rest = px.left_after_stop(body, points, gap, v, w, TH), rest_by_outline(body, points, v, w)
    covered, reach = np.isnan(rest), px.stop_reach(body, v, w, TH)
    near = (gap - reach < TH.brake_margin_m + TH.release_margin_m) & ~covered
    assert covered.sum() > 10 and near.sum() > 10
    assert left[near] == pytest.approx(rest[near], abs=1e-3)
    assert np.all(left[covered] <= 0.0)
    assert np.all(left[~near] <= np.nan_to_num(rest[~near], nan=0.0))  # дальним — оценка снизу


def test_point_the_hull_passes_by_does_not_hold_the_stop():
    """До точки 0.38 м, почти путь остановки с 0.5 м/с, но она в 0.28 м сбоку от пути: стоп отпускается."""
    beside = np.array([(BODY.x_max + 0.25, BODY.y_max + 0.28), (BODY.x_max + 0.26, BODY.y_max + 0.28)])
    threat = px.nearest_threat(BODY, beside, 0.5, 0.0, TH)
    assert px.classify(threat, TH, TH.release_margin_m) != px.ZONE_STOP


def test_one_ghost_ray_on_the_stop_path_is_no_stop():
    ghost = np.array([(BODY.x_max + 0.3, 0.0), (BODY.x_max + 2.0, 0.0)])
    assert zone_now(ghost, 0.5) != px.ZONE_STOP


# -- скорость, с которой корпус встретит стоп ----------------------------------------------------------------------


@pytest.mark.parametrize(
    "vel,cmd,expected",
    [
        ((0.2, 0.0), None, (0.2, 0.0)),
        ((0.2, 0.0), (0.1, 0.0), (0.2, 0.0)),  # велят медленнее — тормозить с нынешней
        ((0.2, 0.5), (-1.0, -2.0), (0.2, 0.5)),  # велят обратно — тоже
        ((0.2, 0.0), (1.0, 2.0), (0.2 + 0.288, 0.864)),  # разгон, пока стоп идёт до колёс
        ((0.9, 0.0), (1.0, 0.0), (1.0, 0.0)),  # не быстрее команды
        ((-0.2, 0.0), (-1.0, 0.0), (-0.488, 0.0)),
        ((0.0, 0.0), (-1.0, 0.0), (-0.288, 0.0)),
    ],
)
def test_speed_ahead_counts_the_push_of_the_command(vel, cmd, expected):
    assert px.speed_ahead(vel, cmd, TH) == pytest.approx(expected)


def test_accelerating_robot_stops_earlier_than_a_cruising_one():
    points = wall_ahead(0.30)
    assert px.classify(px.assess(BODY, points, (0.3, 0.0), (0.3, 0.0), False, TH), TH) == px.ZONE_WARN
    assert px.classify(px.assess(BODY, points, (0.3, 0.0), (1.0, 0.0), False, TH), TH) == px.ZONE_STOP


def test_helmet_command_beyond_the_controller_limit_does_not_stretch_the_zone():
    """Шлем просит до 2.0 м/с и 3.0 рад/с, колёса получают 1.0 и 2.0. Одометрия — правда, её потолок не режет."""
    assert px.capped((2.0, -3.0), TH) == (1.0, -2.0)
    assert px.capped((-2.0, 0.5), TH) == (-1.0, 0.5)
    points = wall_ahead(1.0)
    held = [px.assess(BODY, points, (0.0, 0.0), (v, 0.0), True, TH).slack for v in (1.0, 2.0)]
    assert held[0] == held[1] == pytest.approx(1.0 - 0.926, abs=1e-3)
    fast = px.assess(BODY, points, (1.2, 0.0), None, False, TH)
    assert fast.stop_speed == (1.2, 0.0) and fast.slack < 0.0


def test_threat_tells_which_speed_asked_for_the_stop():
    """``stop_speed`` — только у стопа по пути остановки: с него нода пишет путь в журнал."""
    assert px.nearest_threat(BODY, wall_ahead(0.3), 0.5, 0.0, TH).stop_speed == (0.5, 0.0)
    assert px.nearest_threat(BODY, wall_ahead(0.15), 0.15, 0.0, TH).stop_speed is None
    both = px.nearest_threat(BODY, wall_ahead(0.3), 0.15, 0.0, TH).worse(
        px.nearest_threat(BODY, wall_ahead(0.3), 0.5, 0.0, TH)
    )
    assert both.stop_speed == (0.5, 0.0)


# -- удержание: полный стик держит, ослабленный подпускает -----------------------------------------------------------


def test_held_stop_lets_go_when_the_stick_is_eased_and_not_while_it_is_full():
    """Робот встал в 0.5 м от стены. Полный стик снова разогнал бы его — стоп держится; 0.3 м/с — можно ещё ближе."""
    points, tracker = wall_ahead(0.5), px.ZoneTracker(TH)
    tracker.update(0.0, px.assess(BODY, points, (0.7, 0.0), (1.0, 0.0), False, TH))
    assert tracker.stopping
    now = 0.0
    for cmd, seconds, held in (((1.0, 0.0), 5.0, True), ((0.3, 0.0), 1.0, False)):
        for _ in range(round(seconds / 0.05)):
            now += 0.05
            tracker.update(now, px.assess(BODY, points, (0.0, 0.0), cmd, tracker.stopping, TH))
        assert tracker.stopping is held


def test_stop_path_releases_with_the_same_margin_as_the_constant_threshold():
    limit = px.forward_stop(0.5, TH)
    for extra, zone in ((TH.release_margin_m - 0.01, px.ZONE_STOP), (TH.release_margin_m + 0.01, px.ZONE_WARN)):
        threat = px.nearest_threat(BODY, wall_ahead(limit + extra), 0.5, 0.0, TH)
        assert px.classify(threat, TH, TH.release_margin_m) == zone


# -- заезды: робот до стены не доезжает ----------------------------------------------------------------------------

DT = 0.01
#: В шагах ``DT``: контроллер 50 Гц, такт сторожа 20 Гц, оборот лидара 10 Гц, отклик колеса 0.07 с.
CONTROL, TICK, SCAN, WHEEL_LAG = 2, 5, 10, 7
#: Сдвиги лидара и такта сторожа: стоп приходит то сразу, то через полный период.
PHASES = ((0, 0), (3, 2), (7, 4))


def ramp(now, target, limit):
    step = limit * CONTROL * DT
    return now + max(-step, min(step, target - now))


def rolled(pose, v, w):
    """Поза через ``DT``: ось разворота едет вдоль курса, корпус крутится вокруг неё."""
    x, y, yaw = pose
    axis, turned, course = BODY.rotation_center_x, yaw + w * DT, yaw + w * DT / 2.0
    return (
        x + axis * (math.cos(yaw) - math.cos(turned)) + v * DT * math.cos(course),
        y + axis * (math.sin(yaw) - math.sin(turned)) + v * DT * math.sin(course),
        turned,
    )


def ride(world, cmd, start=(0.0, 0.0), th=TH, seconds=3.0, phase=(0, 0)):
    """Водитель держит ``cmd``, колёса уже идут со скоростью ``start``. Вернуть наименьший зазор до ``world`` за
    заезд, м (0 — касание), и сколько раз сторож сказал «стоп». Сторож видит предыдущий оборот лидара."""
    pose, limited, wheels = (0.0, 0.0, 0.0), start, deque([start] * WHEEL_LAG)
    scans, tracker = deque([in_robot_frame(world, *pose)] * 2, maxlen=2), px.ZoneTracker(th)
    nearest, stops = math.inf, 0
    for k in range(round(seconds / DT)):
        seen = in_robot_frame(world, *pose)
        off = np.maximum(np.maximum((BODY.x_min, BODY.y_min) - seen, seen - (BODY.x_max, BODY.y_max)), 0.0)
        nearest = min(nearest, float(np.hypot(off[:, 0], off[:, 1]).min()))
        if nearest == 0.0:
            break
        if (k + phase[0]) % SCAN == 0:
            scans.append(seen)
        if (k + phase[1]) % TICK == 0:
            changed = tracker.update(k * DT, px.assess(BODY, scans[0], limited, cmd, tracker.stopping, th))
            stops += changed is not None and changed.zone == px.ZONE_STOP
        if k % CONTROL == 0:
            wanted = (0.0, 0.0) if tracker.stopping else px.capped(cmd, th)
            limited = (ramp(limited[0], wanted[0], 1.0), ramp(limited[1], wanted[1], 3.0))
        wheels.append(limited)
        pose = rolled(pose, *wheels.popleft())
    return nearest, stops


@pytest.mark.parametrize("v", [0.3, 0.4, 0.5, 0.6, 0.8, 1.0, -0.5, -1.0])
def test_robot_never_touches_the_wall_it_drives_at(v):
    for phase in PHASES:
        gap, stops = ride(wall_ahead(0.3 + abs(v), v), (v, 0.0), start=(v, 0.0), phase=phase)
        assert stops == 1 and gap > 0.05


@pytest.mark.parametrize("v", [0.5, 1.0])
def test_the_same_ride_hits_the_wall_with_constant_thresholds(v):
    """Проверка самой модели: дефект #7016 она показывает."""
    assert min(ride(wall_ahead(0.3 + v), (v, 0.0), (v, 0.0), CONSTANT, phase=phase)[0] for phase in PHASES) == 0.0


@pytest.mark.parametrize("room", [0.25, 0.3, 0.5, 0.8, 1.2])
def test_full_stick_from_standstill_never_reaches_the_wall(room):
    """Теснота: стик вперёд до упора в ``room`` метрах от стены. Ближе порога для полного хода робот встаёт и ждёт."""
    for phase in PHASES:
        gap, stops = ride(wall_ahead(room), (1.0, 0.0), phase=phase)
        assert stops == 1 and gap > 0.05


@pytest.mark.parametrize("v,w", [(0.05, 1.0), (0.1, 2.0), (0.2, 1.5), (0.3, 0.6), (0.3, 2.0), (0.6, 1.0), (-0.3, 1.5)])
def test_turning_beside_a_wall_never_touches_it(v, w):
    """Рядом со стеной стик вперёд с поворотом: и угол, что идёт к стене, и корма, которую заносит, её не достают."""
    for room in (0.04, 0.10, 0.16, 0.22, 0.28, 0.34, 0.40):
        for side in (1, -1):
            assert ride(wall_beside(room, side), (v, w), phase=(5, 2))[0] > 0.0
