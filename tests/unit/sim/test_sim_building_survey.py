"""Съёмка карты этажа перед заездом по точкам (#4468, решение Шифу 08.12): маршрут, руление, вердикты.

Без ROS и стенда: маршрут и зазор — по геометрии ``building_floor``, руление — на кинематической модели
(тележка с центром вращения на задней оси и задержкой команды), вердикты — на синтетических событиях и
снимке карты.
"""

from __future__ import annotations

import math
import os
import shutil
import subprocess
from pathlib import Path

import pytest
from rob_box_sim.geometry2d import Pose2D, clearance, wrap_angle

from rob_box_sim import building_floor as bf
from rob_box_sim import building_run as br
from rob_box_sim import building_survey as bs
from rob_box_sim import view_plan as vp

REPO = Path(__file__).resolve().parents[3]


# ── маршрут ──────────────────────────────────────────────────────────────────────────────────


def test_route_passes_every_named_point_and_ends_home():
    """Съёмка проходит через каждую точку этажа: по снятой карте потом едут именно к ним."""
    legs = bs.survey_route()
    ends = {(round(leg.x, 3), round(leg.y, 3)) for leg in legs} | {(0.0, 0.0)}
    for p in bf.named_points():
        assert (round(p.x, 3), round(p.y, 3)) in ends, p.name
    assert (legs[-1].x, legs[-1].y, legs[-1].yaw) == (0.0, 0.0, 0.0)  # замыкание петли: назад в холл, курс спавна


def test_route_enters_every_door():
    """В каждую дверь этажа съёмка въезжает или выезжает по оси проёма: отрезок вдоль Y на x центра двери."""
    legs = bs.survey_route()
    pts = [(0.0, 0.0)] + [(leg.x, leg.y) for leg in legs]
    crossings = set()
    for (ax, ay), (bx, by), leg in zip(pts, pts[1:], legs):
        if ax > bf.CORRIDOR_X0 and abs(ax - bx) < 1e-9 and ay * by <= 0 and abs(ay - by) > bf.CORRIDOR_AXIS:
            crossings.add((round(ax, 3), 1.0 if max(ay, by) > 0 else -1.0))
            assert leg.slow, leg.name  # через дверь — медленно
    for room in bf.ROOMS:
        sign = 1.0 if room.side == "north" else -1.0
        for door in bf.room_doors(room):
            assert (round(door.center, 3), sign) in crossings, door.name


def test_route_goes_east_then_returns():
    """Комнаты — с запада на восток; откат назад — только к первой двери соседней комнаты напротив."""
    xs = [leg.x for leg in bs.survey_route() if leg.name.endswith("_axis")]
    back = [a - b for a, b in zip(xs, xs[1:]) if a > b]
    assert sum(back) <= 6.0, back
    assert max(xs) == pytest.approx(bf.X_EAST - 3.0)  # двери последних кабинетов (206 и 212) — в 3 м от торца


def leg_clearances(legs):
    worst = {}
    boxes = bf.floor_boxes()
    for name, pose in bs.route_poses(legs):
        worst[name] = min(worst.get(name, math.inf), clearance(pose, boxes, search_radius=1.5))
    return worst


def test_route_clearance_doors_on_axis_and_rooms_with_margin():
    """Зазор корпуса на всём маршруте, с разворотами вокруг центра вращения: в двери — ровно по оси проёма,
    в комнатах и холле — не меньше 0.15 м (боковой стоп защиты 0.08 м, стоп на развороте 0.10 м)."""
    legs = bs.survey_route()
    worst = leg_clearances(legs)
    gap, where = bs.route_clearance(legs)
    assert gap == pytest.approx(min(worst.values())) and worst[where] == pytest.approx(gap)
    assert gap > 0.15, (gap, where)
    for room in bf.ROOMS:
        doors = bf.room_doors(room)
        assert worst[f"{room.id}_in"] == pytest.approx((doors[0].width - 0.605) / 2, abs=0.003)
        # выезд начинается разворотом у точки кабинета: он может быть теснее двери (лестница: марш в 0.8 м)
        assert 0.15 < worst[f"{room.id}_out"] <= (doors[-1].width - 0.605) / 2 + 0.003


def test_route_poses_turn_around_pivot():
    """Корпус разворачивается вокруг центра вращения: вершина ломаной — его место, base_footprint — впереди."""
    legs = [bs.Leg("a", 1.0, 0.0), bs.Leg("b", 1.0, 1.0, yaw=math.pi)]
    centred = [p for _, p in bs.route_poses(legs, step_m=0.5, step_rad=math.radians(45), pivot_m=0.0)]
    assert centred[0] == Pose2D(0.0, 0.0, 0.0)
    yaws_at_corner = [round(p.yaw, 3) for p in centred if (p.x, p.y) == (1.0, 0.0)]
    assert yaws_at_corner == [0.0, 0.0, round(math.pi / 4, 3), round(math.pi / 2, 3)]
    assert centred[-1].x == 1.0 and centred[-1].y == 1.0 and abs(centred[-1].yaw) == pytest.approx(math.pi)
    # задняя ось: на старте корпус в (0, 0), ось — в PIVOT_M за ним; у вершины корпус — на дуге вокруг неё
    rear = [p for _, p in bs.route_poses(legs, step_m=0.5, step_rad=math.radians(45))]
    assert (rear[0].x, rear[0].y) == pytest.approx((0.0, 0.0))
    for p in rear:
        px, py = bs.pivot_of(p)
        on_a = abs(py) < 1e-9 and -bs.PIVOT_M - 1e-9 <= px <= 1.0 + 1e-9
        on_b = abs(px - 1.0) < 1e-9 and -1e-9 <= py <= 1.0 + 1e-9
        assert on_a or on_b, p
    assert (rear[-1].x, rear[-1].y) == pytest.approx((1.0 - bs.PIVOT_M, 1.0))  # курс π: корпус западнее оси


def test_length_and_estimate():
    legs = bs.survey_route()
    length = bs.route_length(legs)
    assert 380.0 < length < 480.0
    est = bs.estimate_s(legs)
    drive = bs.Drive()
    assert length / drive.v_max < est < length / drive.v_slow + 600.0
    assert bs.estimate_s(legs, bs.Drive(v_max=0.15, v_slow=0.10)) > est


# ── объезд зон: точки обзора ─────────────────────────────────────────────────────────────────


def test_zone_plans_see_every_room_and_hall():
    """С маршрута лидар видит всё свободное место холла и комнат; не видно только щели у лестничного марша."""
    plans = bs.zone_plans()
    assert set(plans) == {"hall"} | {r.id for r in bf.ROOMS}
    for name, plan in plans.items():
        assert plan.tight_turns == 0, name
        assert plan.seen_after >= plan.seen_before
        share = plan.seen_after / plan.cells
        assert share >= (0.8 if name == "stairs" else 0.98), (name, share)
    seen = sum(p.seen_after for p in plans.values())
    cells = sum(p.cells for p in plans.values())
    assert seen / cells > 0.99
    # с оси двери за мебелью остаются тени: без объезда комнаты не снять (первая съёмка 08.12)
    assert sum(p.seen_before for p in plans.values()) / cells < 0.9


def test_zone_vertices_keep_turn_clearance():
    """Вершины объезда стоят с запасом разворота: вокруг центра вращения свободно turn_clear_m."""
    spec = vp.ViewSpec()
    plans = bs.zone_plans()
    hall_items = [bs._rect(b) for b in bf.HALL_ITEMS]
    for vertex in plans["hall"].vertices:
        assert vp.clear_of(vertex, bs.hall_zone(), hall_items) >= spec.turn_clear_m - 1e-6, vertex
    for room in bf.ROOMS:
        items = [bs._rect(b) for b in bf.room_items(room)]
        for vertex in plans[room.id].vertices:
            assert vp.clear_of(vertex, bs.room_zone(room), items) >= spec.turn_clear_m - 1e-6, (room.id, vertex)


def test_identical_rooms_get_identical_detours():
    """Двенадцать одинаковых кабинетов объезжаются одинаково (с точностью до сдвига и отражения)."""
    plans = bs.zone_plans()
    shapes = set()
    for room in bf.ROOMS:
        if not room.id.startswith("room_"):
            continue
        sign = 1.0 if room.side == "north" else -1.0
        shapes.add(tuple((round(x - room.x0, 3), round(sign * y, 3)) for x, y in plans[room.id].vertices))
    assert len(shapes) == 1 and len(next(iter(shapes))) >= 2


def test_two_door_rooms_leave_through_second_door():
    legs = {leg.name: leg for leg in bs.survey_route()}
    for room in bf.ROOMS:
        doors = bf.room_doors(room)
        out = legs[f"{room.id}_out"]
        assert out.x == pytest.approx(doors[-1].center) and out.y == 0.0
        if len(doors) > 1:
            assert legs[f"{room.id}_across"].x == pytest.approx(doors[-1].center)
            assert f"{room.id}_back" not in legs


# ── руление ──────────────────────────────────────────────────────────────────────────────────


def drive_route(legs, pivot=bs.PIVOT_M, delay_steps=2, dt=0.05, boxes=None):
    """Проехать маршрут на тележке: центр вращения — в ``pivot`` за корпусом, команда доходит с задержкой."""
    px, py, yaw = -pivot, 0.0, 0.0
    here, t = (px, py), 0.0
    worst_cross, worst_gap = 0.0, math.inf
    queue = [(0.0, 0.0)] * delay_steps

    def base():
        return Pose2D(px + pivot * math.cos(yaw), py + pivot * math.sin(yaw), yaw)

    for leg in legs:
        run, steps = bs.LegRun(leg, here, t, base()), 0
        while run.passed is None:
            queue.append(run.command(t, base()))
            vx, wz = queue.pop(0)
            px, py, yaw = px + vx * math.cos(yaw) * dt, py + vx * math.sin(yaw) * dt, wrap_angle(yaw + wz * dt)
            t += dt
            steps += 1
            assert steps < 40000, f"{leg.name}: не доехал"
            if boxes is not None:
                worst_gap = min(worst_gap, clearance(base(), boxes, search_radius=1.5))
        assert run.passed and run.retries == 0, leg.name
        worst_cross = max(worst_cross, run.cross_max_m)
        here = (leg.x, leg.y)
    return base(), t, worst_cross, worst_gap


def test_steer_drives_whole_route_without_touching_walls():
    """Вся съёмка на тележке с задней осью вращения и задержкой команды 0.1 с: доехал домой, с линии не
    ушёл, стен не коснулся."""
    legs = bs.survey_route()
    pose, t, cross, gap = drive_route(legs, boxes=bf.floor_boxes())
    home = bs.pivot_of(pose)
    assert math.hypot(*home) < 0.06 and abs(pose.yaw) < 0.06
    assert cross < 0.07
    assert gap > 0.13  # выше порогов защиты: 0.08 м сбоку, 0.10 м на развороте
    assert bs.estimate_s(legs) < t < 1.4 * bs.estimate_s(legs)  # оценка — нижняя, и не в разы


def test_steer_tolerates_wrong_pivot():
    """Центр вращения живого робота не мерен. Если он в центре корпуса, а руление считает заднюю ось,
    корпус всё равно проходит двери и комнаты без касания."""
    legs = bs.survey_route()
    upto = next(i for i, leg in enumerate(legs) if leg.name == "room_201_out") + 1  # холл, западное крыло, кабинет
    _, _, cross, gap = drive_route(legs[:upto], pivot=0.0, boxes=bf.floor_boxes())
    assert gap > 0.12 and cross < 0.2


def test_steer_turns_in_place_before_driving():
    centred = bs.Drive(pivot_m=0.0)
    cmd = bs.steer(Pose2D(0.0, 0.0, 0.0), (0.0, 0.0), (0.0, 2.0), turning=False, drive=centred)
    assert cmd.turning and cmd.vx == 0.0 and cmd.wz > 0.0 and not cmd.done
    # почти довернулся, но разворот ещё не закончен — на месте, без рывка вперёд
    almost = bs.steer(Pose2D(0.0, 0.0, math.pi / 2 - 0.2), (0.0, 0.0), (0.0, 2.0), turning=True, drive=centred)
    assert almost.turning and almost.vx == 0.0
    go = bs.steer(Pose2D(0.0, 0.0, math.pi / 2), (0.0, 0.0), (0.0, 2.0), turning=True, drive=centred)
    assert not go.turning and go.vx == pytest.approx(centred.v_max)


def test_steer_slow_legs_and_arrival():
    drive = bs.Drive(pivot_m=0.0)
    slow = bs.steer(Pose2D(0.0, 0.0, 0.0), (0.0, 0.0), (3.0, 0.0), False, slow=True, drive=drive)
    assert slow.vx == pytest.approx(drive.v_slow)
    near = bs.steer(Pose2D(2.9, 0.0, 0.0), (0.0, 0.0), (3.0, 0.0), False, drive=drive)
    assert drive.v_min <= near.vx < drive.v_max  # сброс скорости у конца отрезка
    done = bs.steer(Pose2D(2.97, 0.01, 0.0), (0.0, 0.0), (3.0, 0.0), False, drive=drive)
    assert done.done and done.vx == 0.0 and done.wz == 0.0
    assert done.along == pytest.approx(2.97) and done.cross == pytest.approx(0.01)


def test_steer_leads_the_pivot_not_the_base():
    """По линии идёт центр вращения: отрезок кончается, когда в вершину пришла задняя ось, а корпус
    заехал за вершину на PIVOT_M; после разворота на месте корпус стоит на новом отрезке."""
    drive = bs.Drive()
    not_yet = bs.steer(Pose2D(3.0, 0.0, 0.0), (0.0, 0.0), (3.0, 0.0), False, drive=drive)
    assert not not_yet.done and not_yet.along == pytest.approx(3.0 - bs.PIVOT_M)
    arrived = bs.steer(Pose2D(3.0 + bs.PIVOT_M, 0.0, 0.0), (0.0, 0.0), (3.0, 0.0), False, drive=drive)
    assert arrived.done
    # разворот на 90° вокруг оси в вершине (3, 0): корпус в (3, PIVOT_M) — на линии следующего отрезка
    after_turn = bs.steer(Pose2D(3.0, bs.PIVOT_M, math.pi / 2), (3.0, 0.0), (3.0, 2.0), True, drive=drive)
    assert not after_turn.turning and after_turn.cross == pytest.approx(0.0, abs=1e-9)
    assert after_turn.along == pytest.approx(0.0, abs=1e-9)


def test_steer_returns_to_line():
    """Робот слева от линии: рулит вправо (к линии), боковой уход считается со знаком."""
    cmd = bs.steer(Pose2D(1.0, 0.1, 0.0), (0.0, 0.0), (5.0, 0.0), False, drive=bs.Drive(pivot_m=0.0))
    assert cmd.cross == pytest.approx(0.1) and cmd.wz < 0.0 and cmd.vx > 0.0


def test_stall_policy_releases_then_gives_up():
    """Корпус встал — «оператор» отпускает стик и пробует снова, после трёх повторов прерывает съёмку."""
    stall = bs.StallPolicy()
    here = Pose2D(1.0, 1.0, 3.1)
    assert not stall.moved(here, Pose2D(1.01, 1.0, 3.1))
    assert stall.moved(here, Pose2D(1.05, 1.0, 3.1))
    assert stall.moved(here, Pose2D(1.0, 1.0, 3.14))
    assert not stall.moved(here, Pose2D(1.0, 1.0, 3.1 - 2 * math.pi + 0.01))  # тот же курс через ±π
    assert not stall.stalled(7.9) and stall.stalled(8.1)
    assert [stall.give_up(k) for k in (1, 3, 4)] == [False, False, True]


def stand_still(run, pose, start=0.0, dt=0.05, until=80.0):
    """Корпус не двигается с места: команды стенда и момент каждого повтора."""
    commands, retries, t = [], [], start
    while run.passed is None and t < until:
        before = run.retries
        commands.append((t, run.command(t, pose)))
        if run.retries > before:
            retries.append(t)
        t += dt
    return commands, retries


def test_leg_run_releases_the_stick_and_tries_again():
    """Корпус упёрся: 8 с толкает, 2.5 с стик отпущен, снова толкает — и так до последнего повтора."""
    pose, stall = Pose2D(0.0, 0.0, 0.0), bs.StallPolicy()
    run = bs.LegRun(bs.Leg("wall", 3.0, 0.0), (0.0, 0.0), 0.0, pose)
    commands, retries = stand_still(run, pose)
    assert run.passed is False and run.retries == stall.retries + 1
    cycle = stall.stall_s + stall.release_s
    assert retries == pytest.approx([stall.stall_s + k * cycle for k in range(4)], abs=0.3)
    for t, (vx, wz) in commands:
        waiting = any(begun <= t < begun + stall.release_s for begun in retries)
        assert (vx, wz) == (0.0, 0.0) if waiting else vx > 0.0, t
    assert run.command(100.0, pose) == (0.0, 0.0)  # отрезок брошен — стик больше не жмём


def test_leg_run_counts_standing_from_the_last_move():
    """Едет медленно, но едет: сдвиг больше ``move_m`` начинает отсчёт заново, повторов нет."""
    run, x = bs.LegRun(bs.Leg("far", 5.0, 0.0), (0.0, 0.0), 0.0, Pose2D(0.0, 0.0, 0.0)), 0.0
    for k in range(600):
        x += 0.0003  # 6 мм/с: 0.03 м за 5 с
        assert run.command(k * 0.05, Pose2D(x, 0.0, 0.0))[0] > 0.0
    assert run.retries == 0 and run.passed is None


def test_leg_run_turns_to_the_leg_course_at_the_end():
    """Линия пройдена — доворот на месте в курс отрезка; без курса отрезок кончается сразу."""
    at_end = Pose2D(3.0 + bs.PIVOT_M, 0.0, 0.0)
    plain = bs.LegRun(bs.Leg("plain", 3.0, 0.0), (0.0, 0.0), 0.0, at_end)
    assert plain.command(0.0, at_end) == (0.0, 0.0) and plain.passed is True
    turned = bs.LegRun(bs.Leg("home", 3.0, 0.0, yaw=1.0), (0.0, 0.0), 0.0, at_end)
    vx, wz = turned.command(0.0, at_end)
    assert vx == 0.0 and wz > 0.0 and turned.passed is None
    # на довороте центр корпуса уходит с линии: к линии отрезка руление не возвращается
    aside = Pose2D(3.0, 0.2, 0.5)
    vx, wz = turned.command(0.05, aside)
    assert vx == 0.0 and wz > 0.0
    assert turned.command(0.10, Pose2D(3.0, 0.2, 0.99)) == (0.0, 0.0) and turned.passed is True


def test_leg_run_cross_ignores_turning_in_place():
    """Боковой уход меряется на ходу: пока корпус разворачивается, он стоит боком к новой линии."""
    aside = Pose2D(0.3, 0.0, 0.0)
    run = bs.LegRun(bs.Leg("up", 0.0, 3.0), (0.0, 0.0), 0.0, aside, bs.Drive(pivot_m=0.0))
    assert run.command(0.0, aside)[0] == 0.0
    assert run.cross_max_m == 0.0
    assert run.command(0.05, Pose2D(0.1, 0.5, math.atan2(0.4, -0.1)))[0] > 0.0  # довернулся на точку прицеливания
    assert run.cross_max_m == pytest.approx(0.1)


def test_turn_to_shortest_way_and_done():
    wz, done = bs.turn_to(math.radians(170), math.radians(-170))
    assert wz > 0.0 and not done  # через 180°, а не назад через ноль
    assert bs.turn_to(0.5, 0.52) == (0.0, True)
    assert abs(bs.turn_to(0.0, 0.1)[0]) >= bs.Drive().w_min


# ── вердикты ─────────────────────────────────────────────────────────────────────────────────


def ev(event, sim, **kv):
    return br.event_line(event, sim, **kv)


def survey_lines(done=70, total=70, ok=1, stall=False):
    lines = [
        ev("SEG_START", 0.0, name="map", kind="map"),
        ev("SURVEY_START", 1.0, legs=total, length_m=237.1, est_s=1265.0, x=0.0, y=0.0),
        ev("SURVEY_LEG", 30.0, i=1, name="hall_north", ok=1, dur_s=29.0, cross_max_m=0.021, x=-2.0, y=4.0, em=0),
        ev("SURVEY_LEG", 90.0, i=2, name="dept_103_in", ok=int(not stall), dur_s=40.0, cross_max_m=0.047,
           x=19.07, y=1.6, em=int(stall)),
    ]  # fmt: skip
    if ok is not None:
        lines.append(
            ev("SURVEY_END", 1400.0, ok=ok, legs=total, done=done, path_m=236.4, dur_s=1399.0, em=int(stall), retries=0)
        )
    lines.append(ev("SEG_END", 1410.0, name="map"))
    return lines


def verdicts(lines, grid=None):
    events = br.parse_events(lines)
    return {v.block: v for v in br.evaluate(events, br.parse_goal_ends(lines), [], map_grid=grid)}


def test_survey_verdict_pass_with_facts():
    v = verdicts(survey_lines())["map"]
    assert v.status == br.PASS
    line = v.line()
    assert line.startswith("VERDICT #4468 map PASS: съёмка: пройдено отрезков 70/70 (100 %)")
    assert "путь 236 м за 23.3 мин" in line and "стопов защиты 0" in line
    assert "боковой уход от линии макс 0.05 м (dept_103_in)" in line


def test_survey_verdict_fail_when_stuck_or_cut_short():
    stuck = verdicts(survey_lines(done=1, ok=0, stall=True))["map"]
    assert stuck.status == br.FAIL
    assert "пройдено отрезков 1/70" in stuck.line() and "встал на отрезке dept_103_in @(19.070,1.600)" in stuck.line()
    cut = verdicts(survey_lines(ok=None))["map"]  # шаг убит: SURVEY_END нет
    assert cut.status == br.FAIL and "не закончилась" in cut.line()
    # «ok=1» при неполном счёте отрезков не засчитывается: судит счёт, а не флаг
    assert verdicts(survey_lines(done=69, ok=1))["map"].status == br.FAIL


def test_map_block_without_survey_is_judged_by_goals():
    """Прежний объезд целями (BUILDING_MAP_DRIVE=goals): судит «доехал», съёмочный вердикт не подменяет."""
    lines = [ev("SEG_START", 0.0, name="map", kind="map"), ev("SEG_END", 10.0, name="map")]
    v = verdicts(lines)["map"]
    assert v.status == br.NOT_TRIGGERED and "целей не было" in v.line()
    assert br.survey_verdict([]).status == br.NOT_TRIGGERED


def floor_snapshot(res=0.05, unknown_rooms=(), unknown_deeper_than=None):
    """Снимок «идеальной» карты этажа: стены и мебель заняты, остальное внутри этажа свободно.

    ``unknown_rooms`` — комнаты, которые не сняты вовсе; ``unknown_deeper_than`` — во всех комнатах не снято
    всё дальше стольких метров от оси коридора (тени за мебелью, как у съёмки только до точки кабинета).
    """
    grid = br.floor_grid(res=res, pad=1.0)
    data = grid["data"]
    for r, row in enumerate(data):
        y = grid["origin_y"] + (r + 0.5) * res
        for c, v in enumerate(row):
            x = grid["origin_x"] + (c + 0.5) * res
            inside = bf.VESTIBULE_X0 < x < bf.X_EAST and abs(y) < bf.Y_OUT
            if not inside:
                row[c] = -1
            if unknown_deeper_than is not None and x > bf.CORRIDOR_X0 and abs(y) > unknown_deeper_than:
                row[c] = -1
            for room in unknown_rooms:
                if room.x0 < x < room.x1 and (y > bf.CORRIDOR_AXIS) == (room.side == "north") and abs(y) > 1.3:
                    row[c] = -1
    return grid


def test_map_cover_pass_on_full_floor():
    v = br.map_cover_verdict(floor_snapshot())
    assert v.status == br.PASS, v.line()
    assert "снято 100.0 % свободной площади этажа" in v.line()
    assert "точек на снятой свободной карте 24/24 (100 %)" in v.line()


def test_map_cover_fails_on_room_not_surveyed():
    dean = next(r for r in bf.ROOMS if r.id == "dean")
    v = br.map_cover_verdict(floor_snapshot(unknown_rooms=(dean,)))
    assert v.status == br.FAIL and "не покрыты: dean:unknown" in v.line()
    assert "23/24" in v.line()
    assert "меньше всего снято: dean " in v.line()


def test_map_cover_fails_on_shadows_even_when_every_point_is_free():
    """Первая съёмка 08.12: все 24 точки на карте, а за мебелью серые клинья — карта снята не до конца."""
    v = br.map_cover_verdict(floor_snapshot(unknown_deeper_than=4.5))
    assert v.status == br.FAIL, v.line()
    assert "точек на снятой свободной карте 24/24 (100 %)" in v.line()
    share = float(v.line().split("снято ")[1].split(" %")[0])
    assert 55.0 < share < 95.0


def test_floor_coverage_counts_zones():
    seen, total, zones = br.floor_coverage(floor_snapshot())
    assert seen == total and 700.0 < total * 0.01 < 880.0  # этаж 58 × 15 м без стен и мебели
    assert set(zones) == {"hall", "corridor"} | {r.id for r in bf.ROOMS}
    assert sum(b for _, b in zones.values()) == total
    dean = next(r for r in bf.ROOMS if r.id == "dean")
    seen2, _, zones2 = br.floor_coverage(floor_snapshot(unknown_rooms=(dean,)))
    assert zones2["dean"][0] < 0.05 * zones2["dean"][1] and zones2["library"] == zones["library"]
    assert total - seen2 == zones["dean"][1] - zones2["dean"][0]


def test_point_cover_kinds():
    grid = floor_snapshot()
    assert br.point_cover(grid, 20.0, 0.0) == "free"
    assert br.point_cover(grid, 20.0, bf.CORRIDOR_AXIS - 0.2) == "occupied"  # корпус в стене коридора
    assert br.point_cover(grid, 60.0, 0.0) == "outside"
    assert br.point_cover(grid, bf.X_EAST + 0.5, 0.0) == "unknown"  # за наружной стеной не снято
    assert br.map_cover_verdict(None).status == br.NOT_TRIGGERED


def test_load_map_grid_prefers_saved_map(tmp_path):
    np = pytest.importorskip("numpy")
    assert br.load_map_grid(tmp_path) is None
    maps = tmp_path / "maprec_map" / "maps"
    maps.mkdir(parents=True)
    for t, value in ((1.0, 0), (2.0, 100)):
        np.savez_compressed(
            maps / f"map_{int(t * 1000):09d}.npz", t=t, resolution=0.05, origin_x=-1.0, origin_y=-2.0,
            data=np.full((4, 6), value, dtype=np.int8),
        )  # fmt: skip
    last = br.load_map_grid(tmp_path)
    assert (last["t"], last["data"][0][0], last["source"]) == (2.0, 100, "map_000002000.npz")
    np.savez_compressed(
        tmp_path / "saved_map.npz", t=9.0, resolution=0.05, origin_x=-1.0, origin_y=-2.0,
        data=np.zeros((4, 6), dtype=np.int8),
    )  # fmt: skip
    saved = br.load_map_grid(tmp_path)
    assert (saved["t"], saved["source"], len(saved["data"]), len(saved["data"][0])) == (9.0, "saved_map.npz", 4, 6)
    assert br.point_cover(saved, -0.9, -1.9, br.Criteria(cover_m=0.0)) == "free"


# ── оркестр ──────────────────────────────────────────────────────────────────────────────────


def test_run_building_surveys_before_goals_by_default():
    """Порядок — решение Шифу 08.12: по умолчанию блок map — съёмка, цели Nav2 по неснятой карте — только по флагу."""
    text = (REPO / "scripts/hil/building/run_building.sh").read_text(encoding="utf-8")
    assert ': "${BUILDING_MAP_DRIVE:=survey}"' in text
    block = text[text.index("block_map() {") : text.index("block_route() {")]  # noqa: E203
    assert block.index("step survey survey") < block.index("step explore goto")
    assert block.index("tool finish_mapping") < block.index("restart_stack restart_after_map")
    assert block.index("restart_stack restart_after_map") < block.index("step mapshot mapshot saved_map")


def test_run_building_waits_for_rtabmap_before_touching_the_robot():
    """После рестарта оркестр ждёт первого обновления rtabmap и только потом поворачивает робота.

    Позу из базы узел привязывает к первому обработанному кадру. Прогон l03b 10.12.2026: поворот шага probe
    начался на 1.4 с раньше кадра — ошибка курса 24° на весь маршрут, доехал 1 из 24 (карта без меток).
    """
    text = (REPO / "scripts/hil/building/run_building.sh").read_text(encoding="utf-8")
    start = text.index("restart_stack() {")
    function = text[start : text.index("\n}\n", start)]  # noqa: E203
    assert function.index("hil.sh\" restart") < function.index("mark restart_end") < function.index("step wait_loc wait_loc")
    # каждый рестарт в блоках идёт через restart_stack, и следом — шаг, который трогает робота
    for block in ("block_map() {", "block_loc() {"):
        body = text[text.index(block) :]  # noqa: E203
        body = body[: body.index("\n}\n")]
        assert body.index("restart_stack ") < body.index("step probe probe")
    step = (REPO / "scripts/hil/video/building_step.py").read_text(encoding="utf-8")
    assert 'elif a.cmd == "wait_loc":' in step and "rc = wait_loc(n)" in step


def test_run_building_strips_carriage_returns_from_the_planner(tmp_path):
    """Оператор на Windows: python печатает CRLF, а ``read`` оставляет ``\\r`` в последнем поле строки.

    Курс «-24.5\\r» шаг ``teleport`` читал как ключ argparse («unrecognized arguments») и падал, положительный
    курс ``float()`` переваривал. Блок ``loc`` 09.12: три старта из шести прошли без телепорта.
    """
    text = (REPO / "scripts/hil/building/run_building.sh").read_text(encoding="utf-8")
    start = text.index("br() {")
    function = text[start : text.index("\n}\n", start) + 3]  # noqa: E203
    fake_python = tmp_path / "fake_python.sh"
    fake_python.write_text("#!/bin/sh\nprintf '21.26 0.14 -24.5\\r\\n40.95 -4.27 102.6\\r\\n'\n", encoding="utf-8", newline="\n")
    fake_python.chmod(0o755)
    harness = "\n".join(
        [
            "set -euo pipefail",
            "REPO_ROOT=/nonexistent",
            "PYSEP=:",
            "pypath() { printf '%s' \"$1\"; }",
            f"PY='{fake_python.as_posix()}'",
            function,
            "while read -r x y yaw; do printf '[%s]' \"$yaw\"; done < <(br starts)",
        ]
    )
    result = subprocess.run([_bash(), "-c", harness], capture_output=True, text=True, check=False)
    assert result.returncode == 0, result.stderr
    assert result.stdout == "[-24.5][102.6]"


def _bash() -> str:
    """bash для проверки оркестра. Под Windows «bash» из System32 — это WSL с другой файловой системой,
    поэтому берём тот, что несёт Git for Windows: он же исполняет run_building.sh у оператора."""
    if os.name != "nt":
        return "bash"
    git = Path(shutil.which("git") or "").resolve()
    for root in git.parents[1:3]:
        for relative in ("bin/bash.exe", "usr/bin/bash.exe"):
            if (root / relative).is_file():
                return str(root / relative)
    pytest.skip("рядом с git.exe нет bash из Git for Windows")


def test_cli_survey_line(capsys):
    assert br.main(["survey"]) == 0
    line = capsys.readouterr().out.strip()
    assert line == br.survey_summary()
    assert line.startswith(f"SURVEY legs={len(bs.survey_route())} ") and "min_clearance_m=0.1" in line


def test_plan_estimate_counts_survey_not_goal_tour():
    est = br.plan_estimate(6)
    assert est["survey_m"] == pytest.approx(bs.route_length(bs.survey_route()), abs=0.1)
    assert est["map"] == pytest.approx((bs.estimate_s(bs.survey_route()) + 135.0) / 60.0, abs=0.1)
