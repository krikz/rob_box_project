"""Прогон здания (#4468, шаг 2): план прогона, разбор лога шагов и вердикт «доехал» — без ROS и стенда.

Локализационные вердикты (нашёл себя, скачки, дрейф) — в test_sim_building_loc.py: им нужен loc_metrics (#4568).
"""

from __future__ import annotations

import builtins
import json
import math
import py_compile
import re
from pathlib import Path

import pytest
from rob_box_sim.geometry2d import Pose2D, clearance

from rob_box_sim import building_floor as bf
from rob_box_sim import building_run as br

REPO = Path(__file__).resolve().parents[3]


def route_accept_xy() -> float:
    """Планка приёмки Depot из scripts/hil/video/route.py. Модуль тянет rclpy — число читается из текста."""
    text = (REPO / "scripts/hil/video/route.py").read_text(encoding="utf-8")
    return float(re.search(r"^ACCEPT_XY_TOLERANCE = ([0-9.]+)$", text, flags=re.MULTILINE).group(1))


# ── план ─────────────────────────────────────────────────────────────────────────────────────


def test_explore_tour_visits_every_point_once_and_returns_home():
    tour = br.explore_tour()
    names = [p.name for p in bf.named_points()]
    assert tour[-1] == br.HOME
    assert sorted(tour[:-1]) == sorted(n for n in names if n != br.HOME)
    assert len(set(tour[:-1])) == len(tour) - 1


def test_explore_tour_goes_east_without_doubling_back():
    """Ближайший сосед по коридору: x целей растёт (кроме холла в начале и возврата) — объезд, а не зигзаг."""
    pts = br.points_by_name()
    xs = [pts[n].x for n in br.explore_tour()[:-1] if pts[n].x >= bf.CORRIDOR_X0]
    back = sum(max(0.0, a - b) for a, b in zip(xs, xs[1:]))
    assert back <= 2.0, xs  # отступ назад не больше одного шага (конец коридора между 205/211 и 206/212)


def test_tour_files_names_match_goals_yaml():
    """Имена тура — те же, что route.py прочтёт из building.goals.yaml."""
    import yaml

    doc = yaml.safe_load((REPO / "src/rob_box_sim/worlds/building.goals.yaml").read_text(encoding="utf-8"))
    assert set(br.explore_tour()) <= {g["name"] for g in doc["goals"]}


def test_corridor_cost_rooms_and_hall():
    pts = br.points_by_name()
    a, b = pts["room_201"], pts["room_207"]  # напротив через коридор
    assert br.corridor_cost(a, b) == pytest.approx(abs(a.y) + abs(b.y))
    h, e = pts["hall"], pts["entrance"]  # оба в холле — по прямой
    assert br.corridor_cost(h, e) == pytest.approx(math.hypot(h.x - e.x, h.y - e.y))
    assert br.corridor_cost(h, a) == pytest.approx(br.corridor_cost(a, h))


def test_nearest_point():
    assert br.nearest_point(15.0, -3.0) == "dean"
    assert br.nearest_point(50.0, 0.2) == "corridor_end"


def test_similar_span_is_east_wing():
    assert br.similar_span() == (28.0, 52.0)
    assert br.in_similar(40.0) and not br.in_similar(10.0)


def test_random_starts_free_spread_and_deterministic():
    starts = br.random_starts(8, seed=7)
    assert starts == br.random_starts(8, seed=7)
    assert starts != br.random_starts(8, seed=8)
    boxes = bf.floor_boxes()
    lo, _ = br.similar_span()
    for i, p in enumerate(starts):
        assert clearance(p, boxes) >= 0.35
        assert (p.x >= lo) == (i % 2 == 1), (i, p)  # чётные — запад, нечётные — одинаковое крыло
        assert bf.X_WEST < p.x < bf.X_EAST and abs(p.y) < bf.Y_OUT
        assert math.hypot(p.x, p.y) >= 6.0  # не у начала map: там «нашёл себя» даром
    for i, p in enumerate(starts):
        for q in starts[i + 1 :]:  # noqa: E203
            assert p.distance_to(q) >= 6.0


def test_random_starts_impossible_raises():
    with pytest.raises(ValueError):
        br.random_starts(3, min_clear=50.0)


def test_similar_target_shifts_two_rooms_inside_wing():
    p = br.similar_target(37.0, 0.0, 0.0, 2)
    assert (p.x, p.y) == (45.0, 0.0)
    q = br.similar_target(49.0, 0.0, 0.0, 2)  # на восток некуда — на запад
    assert q.x == 41.0
    with pytest.raises(ValueError):
        br.similar_target(10.0, 0.0, 0.0, 2)  # не в одинаковом крыле


def test_kidnaps_reference_known_points():
    pts = br.points_by_name()
    for k in br.KIDNAPS:
        assert k.approach in pts and k.goal in pts
        assert (k.to is None) != (k.similar == 0)
        if k.similar:
            assert br.in_similar(pts[k.approach].x)
        else:
            assert clearance(Pose2D(k.to[0], k.to[1], math.radians(k.to[2])), bf.floor_boxes()) > 0.3


def test_set_pose_request():
    req = br.set_pose_request("rob_box", 1.0, -2.0, math.pi / 2)
    assert req.startswith('name: "rob_box", position: {x: 1.0000, y: -2.0000, z: 0.050}')
    assert "orientation: {z: 0.707107, w: 0.707107}" in req


def test_plan_estimate_adds_up():
    est = br.plan_estimate(6, voice=3)
    assert est["goals"] == len(br.explore_tour())
    assert est["tour_m"] == pytest.approx(br.tour_length(br.explore_tour()), abs=0.1)
    assert est["total"] == pytest.approx(est["map"] + est["route"] + est["loc"] + est["voice"], abs=0.3)
    assert est["voice"] == pytest.approx(15.0)
    assert br.plan_estimate(10)["loc"] > br.plan_estimate(5)["loc"]


def test_goal_timeout_grows_with_path_and_keeps_depot_floor():
    """Короткое плечо — те же 200 с, что у Depot; длинное — по длине пути: 46 м из холла за 200 с не проехать."""
    pts = br.points_by_name()
    dean = pts["dean"]
    assert br.goal_timeout_s(dean.x, dean.y + 1.0, "library") == br.GOAL_TIMEOUT_MIN_S
    far = br.goal_timeout_s(0.0, 0.0, "room_205")
    path = br.corridor_cost(pts["hall"], pts["room_205"])
    assert far == pytest.approx(path / br.Pace().speed_mps + br.Pace().per_goal_s) and far > 400.0
    home = br.goal_timeout_s(pts["room_212"].x, pts["room_212"].y, "hall")
    assert home > far  # возврат в холл из торца — самое длинное плечо объезда


def test_floor_grid_marks_walls_and_leaves_corridor_free():
    g = br.floor_grid(res=0.1)

    def cell(x, y):
        return g["data"][int((y - g["origin_y"]) / g["resolution"])][int((x - g["origin_x"]) / g["resolution"])]

    assert cell(20.0, 0.0) == 0  # коридор
    assert cell(20.0, bf.CORRIDOR_AXIS) == 100  # стена коридора
    assert cell(bf.X_EAST, 3.0) == 100  # внешняя стена


# ── лог шагов ────────────────────────────────────────────────────────────────────────────────

GOAL_END = (
    "12:00:01.000 GOAL_END {name} result={res} sim={sim} frame=-1 dur_sim={dur} err={err} em_episodes={em} "
    "recoveries={rec} gt=(1.0, 2.0, 90.0)"
)


def goal_end(name, res="STATUS_SUCCEEDED", sim=10.0, dur=30.0, err=0.2, em=0, rec=0):
    return GOAL_END.format(name=name, res=res, sim=sim, dur=dur, err=err, em=em, rec=rec)


def test_event_line_roundtrip():
    line = "12:00:00.000 " + br.event_line("SEG_START", 12.5, name="start_1", kind="start", x=1.25, label="a b")
    ev = br.parse_events([line, "мусор", "EVENT BROKEN без sim"])
    assert len(ev) == 1
    e = ev[0]
    assert (e.kind, e.sim, e.get("name"), e.num("x"), e.get("label")) == ("SEG_START", 12.5, "start_1", 1.25, "a_b")


def test_parse_goal_end_normalizes_status():
    g = br.parse_goal_ends([goal_end("dean", sim=99.5, err=0.31, em=2, rec=1), "GOAL_START dean"])[0]
    assert (g.name, g.outcome.result, g.sim, g.err_m, g.outcome.em_episodes, g.recoveries) == (
        "dean", "SUCCEEDED", 99.5, 0.31, 2, 1
    )  # fmt: skip
    assert br.parse_goal_ends([goal_end("x", res="TIMEOUT")])[0].outcome.result == "TIMEOUT"


def test_arrival_kinds():
    ok, far, failed = br.parse_goal_ends(
        [goal_end("a", err=0.3), goal_end("b", err=2.4), goal_end("c", res="STATUS_ABORTED", err=0.1)]
    )
    assert br.arrival(ok) == br.ARRIVED
    assert br.arrival(far) == br.FALSE_SUCCESS  # Nav2 «дошёл», а истина в 2.4 м
    # Планка — приёмка Depot, 0.32 м (допуск Nav2 0.25 м + ошибка оценки): 0.32 ещё «доехал», 0.33 — уже нет.
    assert br.Criteria().arrive_m == route_accept_xy() == 0.32
    on_bar, over_bar = br.parse_goal_ends([goal_end("a", err=0.32), goal_end("b", err=0.33)])
    assert br.arrival(on_bar) == br.ARRIVED
    assert br.arrival(over_bar) == br.FALSE_SUCCESS
    assert br.arrival(failed) == br.FAILED


def test_arrival_counts_outside_tolerance_as_nav2_success():
    """OUTSIDE_TOLERANCE ставит route.py, когда Nav2 вернул SUCCEEDED, а истина вне допуска его чекера
    (0.25 м / 0.22 рад). Для «доехал» это успех Nav2: судит arrive_m 0.32 м. Этаж 09.12: девять точек
    с ошибкой 0.25–0.27 м считались отказом — вердикт «доехал 15/24» при 24 закрытых целях."""
    near, far = br.parse_goal_ends(
        [goal_end("room_204", res="OUTSIDE_TOLERANCE", err=0.269), goal_end("lost", res="OUTSIDE_TOLERANCE", err=0.8)]
    )
    assert near.outcome.result == "OUTSIDE_TOLERANCE"
    assert br.arrival(near) == br.ARRIVED
    assert br.arrival(far) == br.FALSE_SUCCESS
    for status in ("STATUS_ABORTED", "STATUS_CANCELED", "TIMEOUT", "REJECTED", "INTERRUPTED"):
        assert br.arrival(br.parse_goal_ends([goal_end("x", res=status, err=0.1)])[0]) == br.FAILED, status


def test_segments_attach_goals_and_events_by_sim_time():
    lines = [
        br.event_line("SEG_START", 0.0, name="map", kind="map"),
        goal_end("reception", sim=40.0),
        br.event_line("SEG_END", 100.0, name="map"),
        br.event_line("SEG_START", 110.0, name="restart_after_map", kind="restart"),
        br.event_line("MARK", 130.0, name="restart_end"),
        goal_end("stray", sim=150.0),  # вне отрезка map
    ]
    segs = br.segments(br.parse_events(lines), br.parse_goal_ends(lines))
    assert [(s.name, s.kind, s.t0, s.t1) for s in segs] == [
        ("map", "map", 0.0, 100.0),
        ("restart_after_map", "restart", 110.0, 150.0),  # не закрыт — до последней записи
    ]
    assert [g.name for g in segs[0].goals] == ["reception"]
    assert segs[1].first("MARK", "restart_end").sim == 130.0


def test_route_verdict_pass_fail_and_facts():
    goals = br.parse_goal_ends([goal_end("a", dur=20.0, em=1), goal_end("b", dur=40.0, rec=2)])
    v = br.route_verdict("route", goals)
    assert v.status == br.PASS
    assert v.line().startswith("VERDICT #4468 route PASS: доехал 2/2 (100 %)")
    assert "стопов защиты 1, восстановлений 2" in v.line()
    bad = br.route_verdict("route", goals + br.parse_goal_ends([goal_end("c", err=3.0), goal_end("d", res="TIMEOUT")]))
    assert bad.status == br.FAIL
    assert "FALSE_SUCCESS: c(SUCCEEDED,3.00м)" in bad.line() and "FAILED: d(TIMEOUT" in bad.line()
    assert br.route_verdict("route", []).status == br.NOT_TRIGGERED


def test_route_verdict_names_points_outside_the_checker_tolerance():
    """Точка вне допуска чекера — не отказ маршрута, но в строке вердикта она названа: сколько, какие, до скольки."""
    goals = br.parse_goal_ends(
        [
            goal_end("dean", err=0.233),
            goal_end("dept_103", res="OUTSIDE_TOLERANCE", err=0.262),
            goal_end("room_204", res="OUTSIDE_TOLERANCE", err=0.269),
        ]
    )
    verdict = br.route_verdict("route", goals)
    assert verdict.status == br.PASS
    assert "доехал 3/3 (100 %)" in verdict.line()
    assert "вне допуска чекера Nav2 по истине: 2 (ошибка до 0.27 м): dept_103 room_204" in verdict.line()
    assert "FAILED" not in verdict.line()
    clean = br.route_verdict("route", goals[:1])
    assert "вне допуска" not in clean.line()



def _sample(t, truth_xy, est_xy):
    lm = br._loc()
    return lm.Sample(t, (truth_xy[0], truth_xy[1], 0.0), (est_xy[0], est_xy[1], 0.0))


def test_floor_arrival_by_map_pose_and_localization_line():
    """#6825, этаж 21.12: карта повёрнута на 0.12° — у южного кабинета истина 0.35 м от точки (FAIL по истине),
    а по карте робот встал на границе допуска чекера 0.25 м. «Доехал» — по карте, сдвиг карты — строкой локализации."""
    p = br.points_by_name()["room_210"]
    goals = br.parse_goal_ends([goal_end("room_210", res="OUTSIDE_TOLERANCE", sim=50.0, err=0.35)])
    assert br.route_verdict("route", goals).status == br.FAIL  # по истине, как раньше
    samples = [_sample(49.9, (p.x, p.y + 0.35), (p.x, p.y + 0.24)), _sample(55.0, (0.0, 0.0), (9.0, 9.0))]
    pose = br.goal_pose(goals[0], samples)
    assert pose.map_err_m == pytest.approx(0.24) and pose.loc_err_m == pytest.approx(0.11)
    assert br.route_verdict("route", goals, samples=samples).status == br.FAIL  # без ключа — по истине
    verdict = br.route_verdict("route", goals, br.Criteria(arrive_by_map=True), samples)
    assert verdict.status == br.PASS
    assert "у цели по карте: медиана 0.24, макс 0.24 м (планка 0.32)" in verdict.line()
    assert "локализация (карта − истина): медиана 0.11, макс 0.11 м (планка 0.25); по позе карты 1/1" in verdict.line()


def test_floor_arrival_fails_when_localization_is_off():
    """Робот «у точки» по карте, а истина в 0.4 м от оценки: Nav2 «дошёл», а робот не там."""
    p = br.points_by_name()["room_210"]
    goals = br.parse_goal_ends([goal_end("room_210", sim=50.0, err=0.5)])
    samples = [_sample(50.2, (p.x + 0.5, p.y), (p.x + 0.1, p.y))]
    verdict = br.route_verdict("route", goals, br.Criteria(arrive_by_map=True), samples)
    assert verdict.status == br.FAIL
    assert "FALSE_SUCCESS: room_210(SUCCEEDED,карта 0.10м,локализация 0.40м)" in verdict.line()


def test_floor_arrival_falls_back_to_truth_without_a_sample_or_point():
    """Нет замера рядом с GOAL_END (дальше goal_sample_s) или точки нет на этаже — судит истина, как раньше."""
    p = br.points_by_name()["room_210"]
    goals = br.parse_goal_ends([goal_end("room_210", sim=50.0, err=0.35), goal_end("nowhere", sim=60.0, err=0.1)])
    samples = [_sample(52.0, (p.x, p.y), (p.x, p.y)), _sample(60.0, (0.0, 0.0), (0.0, 0.0))]
    assert br.goal_pose(goals[0], samples) is None
    assert br.goal_pose(goals[1], samples) is None
    assert [br.arrival(g) for g in goals] == [br.FALSE_SUCCESS, br.ARRIVED]
    assert br.route_verdict("route", goals, br.Criteria(arrive_by_map=True), samples).status == br.FAIL


TOOLS_LOG = """2026-11-10T09:00:00Z TOOL start_mapping {"map_name": "здание"}
[live_check] /mcp/execute subscribers=1
{"tool_name": "start_mapping", "request_id": "r1", "result": {"success": true, "message": "Начинаю"}}
2026-11-10T09:40:00Z TOOL save_waypoint {"name": "деканат"}
{"tool_name": "save_waypoint", "request_id": "r2", "result": {"success": false, "error": "Позиция неизвестна"}}
2026-11-10T09:41:00Z TOOL save_waypoint {"name": "столовая"}
{"error": "таймаут 90s: нет /mcp/result для r3"}
TOOL_FAILED save_waypoint rc=2
2026-11-10T09:42:00Z TOOL list_waypoints {}
"""


def test_registry_verdict_from_tool_answers():
    res = br.parse_tool_results(TOOLS_LOG.splitlines())
    assert res == [
        ("start_mapping", True, "Начинаю"),
        ("save_waypoint", False, "Позиция неизвестна"),
        ("save_waypoint", False, "таймаут 90s: нет /mcp/result для r3"),
        ("list_waypoints", False, "ответа нет"),
    ]
    v = br.registry_verdict(res)
    assert v.status == br.FAIL and "save_waypoint 0/2" in v.line()
    assert br.registry_verdict(res[:1]).status == br.PASS
    assert br.registry_verdict([]).status == br.NOT_TRIGGERED


def test_loc_part_refuses_without_loc_metrics(monkeypatch):
    """Без loc_metrics (#4568) — понятный отказ, а не «посчитали как получится»."""
    real = builtins.__import__

    def fake(name, globals=None, locals=None, fromlist=(), level=0):
        if name == "rob_box_sim" and fromlist and "loc_metrics" in fromlist:
            raise ImportError("нет loc_metrics")
        return real(name, globals, locals, fromlist, level)

    monkeypatch.setattr(builtins, "__import__", fake)
    with pytest.raises(RuntimeError, match="#4568"):
        br.read_poses_csv(["t,tx,ty,tyaw,ex,ey,eyaw"])


def test_cli_plan_prints_tour_starts_estimate(capsys):
    assert br.main(["plan", "--starts", "4", "--seed", "3"]) == 0
    out = capsys.readouterr().out.splitlines()
    assert out[0] == br.survey_summary()  # съёмка — первой: карту снимают до заезда по точкам
    assert out[1] == "TOUR " + " ".join(br.explore_tour())
    assert sum(line.startswith("START ") for line in out) == 4
    est = json.loads(next(line for line in out if line.startswith("ESTIMATE "))[len("ESTIMATE ") :])  # noqa: E203
    assert est["goals"] == len(br.explore_tour())


def test_cli_starts_and_nearest(capsys):
    br.main(["starts", "--starts", "2", "--seed", "5"])
    rows = [line.split() for line in capsys.readouterr().out.splitlines()]
    want = br.random_starts(2, 5)
    assert [(float(x), float(y)) for x, y, _ in rows] == [(p.x, p.y) for p in want]
    br.main(["nearest", "15", "-3"])
    assert capsys.readouterr().out.strip() == "dean"
    br.main(["label", "dean"])
    assert capsys.readouterr().out.strip() == "деканат"


def test_step_and_report_scripts_compile():
    for rel in ("scripts/hil/video/building_step.py", "scripts/hil/building/building_report.py"):
        py_compile.compile(str(REPO / rel), doraise=True)


def test_step_script_uses_module_not_own_rules():
    """Шаг только исполняет: пороги, цели телепорта и запрос set_pose — из building_run (ADR-0148)."""
    text = (REPO / "scripts/hil/video/building_step.py").read_text(encoding="utf-8")
    for needle in (
        "br.set_pose_request", "br.similar_target", "br.KIDNAPS", "br.Criteria().arrive_m", "br.event_line",
        "br.goal_timeout_s(", "br.LOC_READY_TOPIC", "br.LOC_READY_TIMEOUT_S",
    ):  # fmt: skip
        assert needle in text
    # съёмка: маршрут и руление — из building_survey, шаг своих правил не держит
    for needle in ("bs.survey_route()", "bs.steer(", "bs.turn_to(", "bs.Drive()", "bs.StallPolicy()"):
        assert needle in text


def test_cli_verdicts_judge_the_floor_by_map_pose(monkeypatch, capsys):
    """Прогон этажа (``verdicts``) судит «доехал» по позе карты; ``--arrive-by truth`` — по истине, как до #6825."""
    seen = []

    def fake_evaluate(events, goals, samples, crit=br.Criteria(), **kwargs):
        seen.append(crit.arrive_by_map)
        return []

    monkeypatch.setattr(br, "load_run", lambda out: ([], [], [], []))
    monkeypatch.setattr(br, "load_map_grid", lambda out: None)
    monkeypatch.setattr(br, "evaluate", fake_evaluate)
    assert br.main(["verdicts", "/tmp/run"]) == 0
    assert br.main(["verdicts", "/tmp/run", "--arrive-by", "truth"]) == 0
    assert seen == [True, False]


def test_floor_arrival_takes_map_pose_from_the_goal_end_line():
    """route.py с 21.12 пишет в GOAL_END map_err и loc_err — они важнее замеров maprec; nan — как нет числа."""
    line = goal_end("room_210", res="OUTSIDE_TOLERANCE", sim=50.0, err=0.35) + " accept=FAIL why=xy map_err=0.240 loc_err=0.110"
    goal = br.parse_goal_ends([line])[0]
    assert (goal.map_err_m, goal.loc_err_m) == (0.24, 0.11)
    assert br.goal_pose(goal, []) == br.GoalPose(0.24, 0.11)
    assert br.arrival(goal, br.Criteria(arrive_by_map=True), br.goal_pose(goal, [])) == br.ARRIVED
    blind = br.parse_goal_ends([goal_end("room_210", sim=50.0) + " map_err=nan loc_err=nan"])[0]
    assert (blind.map_err_m, blind.loc_err_m) == (None, None)
