"""Исполнитель обхода scripts/hil/video/coverage_run.py (#4560) без ROS: модули rclpy/сообщений — заглушки.

Проверяется решение кода: недостижимые позы пропускаются и считаются, после ``max_fail`` неудач подряд
обход останавливается, оставшиеся позы — NOT_SENT; итоговая строка строится из этих исходов.
"""

import importlib
import math
import signal
import sys
import types
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from rob_box_sim.coverage_plan import CoveragePose, coverage_space
from rob_box_sim.loc_metrics import Sample
from rob_box_sim.map_check import OccupancyGrid

REPO = Path(__file__).resolve().parents[3]
VIDEO_DIR = REPO / "scripts" / "hil" / "video"
THROUGH_POSES_TREE = REPO / "docker/main/config/nav2/behavior_trees/navigate_through_poses.xml"
ROS_MODULES = (
    "rclpy",
    "rclpy.action",
    "rclpy.node",
    "rclpy.parameter",
    "action_msgs",
    "action_msgs.msg",
    "geometry_msgs",
    "geometry_msgs.msg",
    "nav2_msgs",
    "nav2_msgs.action",
    "nav_msgs",
    "nav_msgs.msg",
    "rcl_interfaces",
    "rcl_interfaces.srv",
)


@pytest.fixture
def coverage_run(monkeypatch):
    for name in ROS_MODULES:
        monkeypatch.setitem(sys.modules, name, types.ModuleType(name))
    sys.modules["rclpy.action"].ActionClient = object
    sys.modules["rclpy.node"].Node = object
    sys.modules["rclpy.parameter"].Parameter = object
    sys.modules["action_msgs.msg"].GoalStatus = type("GoalStatus", (), {"STATUS_SUCCEEDED": 4, "STATUS_ABORTED": 6})
    sys.modules["geometry_msgs.msg"].Twist = object
    sys.modules["geometry_msgs.msg"].PoseStamped = object
    sys.modules["nav2_msgs.action"].NavigateToPose = object
    sys.modules["nav2_msgs.action"].NavigateThroughPoses = object
    sys.modules["nav2_msgs.action"].FollowPath = object
    sys.modules["nav_msgs.msg"].Path = object
    sys.modules["nav_msgs.msg"].Odometry = object
    sys.modules["rcl_interfaces.srv"].GetParameters = types.SimpleNamespace(Request=types.SimpleNamespace)
    monkeypatch.syspath_prepend(str(VIDEO_DIR))
    for name in ("route", "coverage_run"):
        monkeypatch.delitem(sys.modules, name, raising=False)
    mod = importlib.import_module("coverage_run")
    yield mod
    for name in ("route", "coverage_run"):
        sys.modules.pop(name, None)


def _poses(n):
    return [CoveragePose(float(k), 0.0, 0.0, 0, k // 2, "start" if k % 2 == 0 else "end") for k in range(n)]


def test_drive_skips_failures_and_stops_after_max_fail(coverage_run, monkeypatch):
    results = iter(["SUCCEEDED", "ABORTED", "SUCCEEDED", "TIMEOUT", "REJECTED", "ABORTED"])
    sent = []

    def fake_run_goal(n, cl, name, x, y, yaw, timeout, stop=None):
        sent.append((name, x, yaw, timeout))
        return next(results), 1 if name.startswith("p0001") else 0

    monkeypatch.setattr(coverage_run, "run_goal", fake_run_goal)
    outcomes, stop = coverage_run.drive(None, None, _poses(8), timeout=42.0, max_fail=3)
    assert [o.result for o in outcomes] == [
        "SUCCEEDED", "ABORTED", "SUCCEEDED", "TIMEOUT", "REJECTED", "ABORTED", "NOT_SENT", "NOT_SENT"
    ]  # fmt: skip
    assert stop == "3_failures_in_row"
    assert len(sent) == 6 and sent[0] == ("p0000_c0l0s", 0.0, 0.0, 42.0)
    assert outcomes[1].em_episodes == 1


def test_drive_runs_whole_plan_when_failures_are_sparse(coverage_run, monkeypatch):
    monkeypatch.setattr(
        coverage_run, "run_goal", lambda *a, **kw: ("ABORTED" if a[2].startswith("p0002") else "SUCCEEDED", 0)
    )
    outcomes, stop = coverage_run.drive(None, None, _poses(5), timeout=1.0, max_fail=2)
    assert stop == ""
    assert [o.result for o in outcomes].count("SUCCEEDED") == 4


def test_moved_thins_track(coverage_run):
    a = (0.0, 0.0, 0.0, 0.0)
    assert not coverage_run._moved(a, (0.1, 0.01, 0.0, 0.0))
    assert coverage_run._moved(a, (0.1, 0.03, 0.0, 0.0))
    assert coverage_run._moved(a, (0.1, 0.0, 0.0, 0.05))
    assert coverage_run._moved(a, (1.5, 0.0, 0.0, 0.0))


def test_drive_counts_real_route_statuses(coverage_run, monkeypatch):
    """HIL Depot 09.11: run_goal отдаёт имена GoalStatus (STATUS_SUCCEEDED), а сравнение было с SUCCEEDED —
    20 успехов подряд засчитались неудачами и обход встал по 20_failures_in_row."""
    results = iter(["STATUS_SUCCEEDED"] * 4 + ["STATUS_ABORTED", "TIMEOUT", "STATUS_SUCCEEDED"])
    monkeypatch.setattr(coverage_run, "run_goal", lambda *a, **kw: (next(results), 0))
    outcomes, stop = coverage_run.drive(None, None, _poses(7), timeout=1.0, max_fail=3)
    assert stop == ""
    assert [o.result for o in outcomes] == ["SUCCEEDED"] * 4 + ["ABORTED", "TIMEOUT", "SUCCEEDED"]
    assert sum(o.succeeded for o in outcomes) == 5


def test_route_status_names_are_goal_status_names(coverage_run):
    """Исход run_goal для завершённой цели — имя из GoalStatus; нормализация снимает ровно этот префикс."""
    route = sys.modules["route"]
    assert route.STATUS[4] == "STATUS_SUCCEEDED" and route.STATUS[6] == "STATUS_ABORTED"
    assert coverage_run.GoalOutcome.from_route("g", route.STATUS[4]).result == "SUCCEEDED"


def test_signal_cancels_current_goal_and_marks_the_rest_not_sent(coverage_run, monkeypatch):
    stop = coverage_run.StopSignal()
    asked = []

    def fake_run_goal(n, cl, name, x, y, yaw, timeout, stop=None):
        asked.append(stop())
        if name.startswith("p0001"):
            sig(signal.SIGINT)  # оператор нажал Ctrl+C посреди второй цели
            assert stop(), "run_goal должен видеть флаг и отменить цель"
            return "INTERRUPTED", 0
        return "STATUS_SUCCEEDED", 0

    sig = stop
    monkeypatch.setattr(coverage_run, "run_goal", fake_run_goal)
    outcomes, why = coverage_run.drive(None, None, _poses(5), timeout=1.0, max_fail=3, stop=stop)
    assert why == "interrupted_SIGINT"
    assert [o.result for o in outcomes] == ["SUCCEEDED", "INTERRUPTED", "NOT_SENT", "NOT_SENT", "NOT_SENT"]
    assert asked == [False, False]


def test_second_signal_exits_at_once(coverage_run):
    stop = coverage_run.StopSignal()
    stop(signal.SIGTERM)
    assert stop.name == "SIGTERM"
    with pytest.raises(KeyboardInterrupt):
        stop(signal.SIGINT)


def test_signal_before_first_goal_sends_nothing(coverage_run, monkeypatch):
    stop = coverage_run.StopSignal()
    stop(signal.SIGTERM)
    monkeypatch.setattr(coverage_run, "run_goal", lambda *a, **kw: pytest.fail("цель после сигнала"))
    outcomes, why = coverage_run.drive(None, None, _poses(3), timeout=1.0, max_fail=3, stop=stop)
    assert why == "interrupted_SIGTERM" and {o.result for o in outcomes} == {"NOT_SENT"}


def test_finish_writes_summary_for_what_was_driven(coverage_run, tmp_path):
    grid = OccupancyGrid(80, 60, 0.05, 0.0, 0.0, [0] * 4800)
    space = coverage_space(grid, (1.0, 1.0))
    node = types.SimpleNamespace(
        track=[(0.0, 1.0, 1.0, 0.0), (1.0, 1.5, 1.0, 0.0)],
        pose_samples=[Sample(0.0, (1.0, 1.0, 0.0), (1.0, 1.04, 0.0)), Sample(1.0, (1.5, 1.0, 0.0), None)],
        simt=lambda: 12.5,
    )
    outcomes = [coverage_run.GoalOutcome("p0000", "SUCCEEDED"), coverage_run.GoalOutcome("p0001", "INTERRUPTED")]
    line = coverage_run.finish(tmp_path / "cov", node, grid, space, outcomes, "interrupted_SIGINT", 2.5)
    assert "COVERAGE_DONE goals=2 succeeded=1 skipped=1 (INTERRUPTED=1)" in line
    assert "stop=interrupted_SIGINT interrupted=yes" in line and "sim_s=10.0" in line
    assert "coverage_free=" in line
    assert "pose_err_max_m=0.040" in line and "pose_samples=1 pose_missing=1 image=" in line
    assert (tmp_path / "cov" / "track.json").exists()
    assert any(p.name.startswith("coverage.") for p in (tmp_path / "cov").iterdir())


def test_monitor_keeps_map_against_truth_in_radians(coverage_run):
    mon = coverage_run.CoverageMon.__new__(coverage_run.CoverageMon)  # без узла ROS
    mon.pose_samples = []
    mon.on_pose(5.0, (1.0, 2.0, 90.0), (1.1, 2.0, -90.0))
    mon.on_pose(5.2, None, (1.2, 2.0, 0.0))
    first, second = mon.pose_samples
    assert first == Sample(5.0, (1.1, 2.0, -math.pi / 2), (1.0, 2.0, math.pi / 2))
    assert second == Sample(5.2, (1.2, 2.0, 0.0), None)


def test_plan_knobs_reach_the_planner(coverage_run):
    args = coverage_run.parse_args(["--turn-clearance", "0.69", "--no-cross", "--plan-only"])
    assert args.turn_clearance == 0.69 and args.no_cross and args.plan_only
    assert coverage_run.parse_args([]).turn_clearance is None  # умолчание — из coverage_plan


# ── полоса одной целью NavigateThroughPoses (попытка 3 на Depot: 0.06 м/с позами по одной) ────────────


def _lanes(*sizes):
    """Позы нескольких полос: размеры полос → CoveragePose подряд, x растёт на 1 м."""
    out, x = [], 0.0
    for lane, n in enumerate(sizes):
        for k in range(n):
            kind = "start" if k == 0 else "end" if k == n - 1 else "mid"
            out.append(CoveragePose(x, float(lane), 0.0, 0, lane, kind))
            x += 1.0
    return out


def test_lanes_of_groups_consecutive_poses_of_one_lane(coverage_run):
    groups = coverage_run.lanes_of(_lanes(2, 3, 2))
    assert [len(g) for g in groups] == [2, 3, 2]
    assert {(p.cell, p.lane) for p in groups[1]} == {(0, 1)}


def test_drive_sends_each_lane_as_one_goal_and_counts_poses_honestly(coverage_run, monkeypatch):
    sent = []
    # настоящие исходы route: имя GoalStatus, TIMEOUT; третье — сколько точек осталось по feedback Nav2
    results = iter(
        [("STATUS_SUCCEEDED", 0, 1), ("STATUS_ABORTED", 2, 2), ("TIMEOUT", 0, 3), ("STATUS_SUCCEEDED", 1, 1)]
    )

    def fake_run_lane(n, cl, name, poses, timeout, stop=None):
        sent.append((name, len(poses), round(timeout, 3)))
        return next(results)

    monkeypatch.setattr(coverage_run, "run_lane", fake_run_lane)
    monkeypatch.setattr(coverage_run, "run_goal", lambda *a, **kw: pytest.fail("полоса не должна идти позами"))
    outcomes, stop = coverage_run.drive(None, None, _lanes(2, 4, 3, 2), timeout=45.0, max_fail=3, lanes=True)
    assert stop == ""
    assert [o.name for o in outcomes] == ["L0000_c0l0", "L0001_c0l1", "L0002_c0l2", "L0003_c0l3"]
    assert [o.result for o in outcomes] == ["SUCCEEDED", "ABORTED", "TIMEOUT", "SUCCEEDED"]
    assert [(o.poses, o.passed) for o in outcomes] == [(2, 2), (4, 2), (3, 0), (2, 2)]
    assert [o.em_episodes for o in outcomes] == [0, 2, 0, 1]
    # таймаут полосы: 45 с на каждый конец (точки между ними робот проходит ходом) + путь на потолке Nav2
    # 0.15 м/с; у первой полосы пути «от» нет
    speed = coverage_run.SPEED_MPS
    assert sent[0] == ("L0000_c0l0", 2, round(45.0 * 2 + 1.0 / speed, 3))
    assert sent[1] == ("L0001_c0l1", 4, round(45.0 * 2 + (2**0.5 + 3.0) / speed, 3))


def test_lane_failures_in_row_stop_and_not_sent_keeps_pose_count(coverage_run, monkeypatch):
    monkeypatch.setattr(coverage_run, "run_lane", lambda *a, **kw: ("STATUS_ABORTED", 0, 2))
    outcomes, stop = coverage_run.drive(None, None, _lanes(2, 2, 3, 2), timeout=1.0, max_fail=2, lanes=True)
    assert stop == "2_failures_in_row"
    assert [o.result for o in outcomes] == ["ABORTED", "ABORTED", "NOT_SENT", "NOT_SENT"]
    assert sum(o.poses for o in outcomes) == 9 and sum(o.passed for o in outcomes) == 0


def test_signal_during_lane_cancels_it(coverage_run, monkeypatch):
    stop = coverage_run.StopSignal()

    def fake_run_lane(n, cl, name, poses, timeout, stop=None):
        sig(signal.SIGTERM)
        assert stop()
        return "INTERRUPTED", 0, 1

    sig = stop
    monkeypatch.setattr(coverage_run, "run_lane", fake_run_lane)
    outcomes, why = coverage_run.drive(None, None, _lanes(3, 2), timeout=1.0, max_fail=3, stop=stop, lanes=True)
    assert why == "interrupted_SIGTERM"
    assert [(o.result, o.poses, o.passed) for o in outcomes] == [("INTERRUPTED", 3, 2), ("NOT_SENT", 2, 0)]


def test_default_timeout_is_45_s_and_lanes_by_default(coverage_run):
    args = coverage_run.parse_args([])
    assert args.timeout == 45.0 and not args.per_pose
    assert coverage_run.parse_args(["--per-pose"]).per_pose


def test_finish_reports_motion(coverage_run, tmp_path):
    grid = OccupancyGrid(80, 60, 0.05, 0.0, 0.0, [0] * 4800)
    space = coverage_space(grid, (1.0, 1.0))
    # 10 с едет 0.1 м/с, потом 10 с стоит (точка раз в секунду, как прореживает CoverageMon)
    track = [(float(t), 1.0 + 0.1 * t, 1.0, 0.0) for t in range(11)] + [(10.0 + t, 2.0, 1.0, 0.0) for t in range(1, 11)]
    node = types.SimpleNamespace(track=track, pose_samples=[], simt=lambda: 20.0)
    outcomes = [coverage_run.GoalOutcome.from_route("L0000", "STATUS_SUCCEEDED", poses=2, remaining=1)]
    line = coverage_run.finish(tmp_path, node, grid, space, outcomes, "", 0.0)
    assert "goals=1 succeeded=1" in line and "poses=2 poses_passed=2" in line
    assert "moving_s=10.0 moving_pct=50.0% moved_m=1.0 avg_mps=0.050 moving_mps=0.100" in line


class _Goals:
    """nav_msgs/Goals: заголовок и список поз."""

    def __init__(self, goals=()):
        self.header = types.SimpleNamespace(frame_id="")
        self.goals = list(goals)


class _ThroughPosesGoal:
    """Цель NavigateThroughPoses в Nav2 1.5: в ``poses`` ложится только nav_msgs/Goals, как у настоящего клиента."""

    def __init__(self):
        self._poses = _Goals()

    @property
    def poses(self):
        return self._poses

    @poses.setter
    def poses(self, value):
        assert isinstance(value, _Goals), f"poses: nav_msgs/Goals, а не {type(value).__name__}"
        self._poses = value


def test_lane_goal_carries_nav_msgs_goals(coverage_run, monkeypatch):
    """Lyrical, 22.12: список поз ронял coverage_run на первой же полосе проверкой в C (Assertion в _goals_s.c)."""
    route = sys.modules["route"]
    sent = []

    def fake_send(n, cl, name, goal, target, last_pose, timeout, stop):
        sent.append((goal.poses, last_pose))
        n.poses_remaining = 1
        return "STATUS_SUCCEEDED", 0, ("PASS", [])

    monkeypatch.setattr(sys.modules["nav_msgs.msg"], "Goals", _Goals, raising=False)
    monkeypatch.setattr(route, "NavigateThroughPoses", types.SimpleNamespace(Goal=_ThroughPosesGoal))
    monkeypatch.setattr(route, "_pose", lambda x, y, yaw: (x, y, yaw))
    monkeypatch.setattr(route, "_send", fake_send)
    node = types.SimpleNamespace(poses_remaining=0)
    lane = [(0.0, 1.0, 0.0), (2.0, 1.0, 0.0)]
    assert route.run_lane(node, None, "L0000_c0l0", lane, 45.0) == ("STATUS_SUCCEEDED", 0, 1)
    ((poses, last_pose),) = sent
    assert poses.goals == lane and poses.header.frame_id == "map" and last_pose == lane[-1]


# ── проход по периметру (#4607): подъезд NavigateToPose + путь FollowPath ─────────────────────────────


def _pplan(n):
    """План периметра из ``n`` нырков по 3 точки, все вперёд."""
    from rob_box_sim.coverage_perimeter import PerimeterPlan, PerimeterStrip

    strips = [
        PerimeterStrip("x", -1, ((0.0, k, 0.0), (1.0, k - 0.1, 0.0), (2.0, k, 0.0)), 1.0, 0.1, True, True)
        for k in range(n)
    ]
    return PerimeterPlan(0.4125, strips, [(k, True) for k in range(n)])


def _fake_follow(results, sent):
    def run_follow(n, cl, name, path, timeout, stop=None):
        sent.append((name, len(path), round(timeout, 2)))
        return next(results)

    return run_follow


def test_perimeter_strip_is_approach_then_follow_path(coverage_run, monkeypatch):
    goals, follows = [], []

    def fake_run_goal(n, cl, name, x, y, yaw, timeout, stop=None):
        goals.append((name, x, y, yaw))
        return "STATUS_SUCCEEDED", 0

    monkeypatch.setattr(coverage_run, "run_goal", fake_run_goal)
    monkeypatch.setattr(coverage_run, "run_follow", _fake_follow(iter([("STATUS_SUCCEEDED", 0)] * 2), follows))
    outcomes, why = coverage_run.drive_perimeter(None, "nav", "follow", _pplan(2), timeout=45.0, max_fail=3)
    assert why == ""
    assert [o.name for o in outcomes] == ["P0000a", "P0000f", "P0001a", "P0001f"]
    assert goals[1] == ("P0001a", 0.0, 1.0, 0.0)  # подъезд — к первой точке пути с её курсом
    length = 2 * math.hypot(1.0, 0.1)
    assert follows[0] == ("P0000f", 3, round(45.0 + length / coverage_run.SPEED_MPS, 2))


def test_perimeter_approach_gets_time_for_the_road(coverage_run, monkeypatch):
    """Нырки стоят у разных стен. Сим Depot 22.12: 45 с на любой подъезд — три из трёх TIMEOUT на ходу."""
    limits = []

    def fake_run_goal(n, cl, name, x, y, yaw, timeout, stop=None):
        limits.append(timeout)
        return "STATUS_SUCCEEDED", 0

    monkeypatch.setattr(coverage_run, "run_goal", fake_run_goal)
    monkeypatch.setattr(coverage_run, "run_follow", lambda *a, **kw: ("STATUS_SUCCEEDED", 0))
    robot = types.SimpleNamespace(gt=(15.0, 0.0, 0.0), track=[(0.0, 15.0, 0.0, 0.0)])
    args = coverage_run.parse_args(["--perimeter-only"])
    coverage_run._drive_all(robot, (None, None, None), args, [], _pplan(1), None)
    assert limits == [pytest.approx(args.timeout + 15.0 / coverage_run.SPEED_MPS + args.recovery_allowance)]


def test_failed_approach_does_not_send_the_path(coverage_run, monkeypatch):
    """Подъезд не удался — путь не шлётся: DWB поехал бы к пути оттуда, где робот стоит (может, у стены)."""
    results = iter(["STATUS_ABORTED", "STATUS_SUCCEEDED"])
    monkeypatch.setattr(coverage_run, "run_goal", lambda *a, **kw: (next(results), 0))
    follows = []
    monkeypatch.setattr(coverage_run, "run_follow", _fake_follow(iter([("STATUS_ABORTED", 2)]), follows))
    outcomes, why = coverage_run.drive_perimeter(None, None, None, _pplan(2), timeout=1.0, max_fail=2)
    assert [o.result for o in outcomes] == ["ABORTED", "NOT_SENT", "SUCCEEDED", "ABORTED"]
    assert [f[0] for f in follows] == ["P0001f"] and outcomes[3].em_episodes == 2
    assert why == ""  # неудачи подряд считаются в начале следующего нырка, а нырков больше нет


def test_strip_goes_on_when_nav2_reached_a_bit_outside_the_checker(coverage_run, monkeypatch):
    """Nav2 доехал, истина в 0.257 м при допуске 0.25: путь нырка едет, неудачей не считается ни подъезд, ни путь."""
    monkeypatch.setattr(coverage_run, "run_goal", lambda *a, **kw: ("OUTSIDE_TOLERANCE", 0))
    follows = []
    monkeypatch.setattr(coverage_run, "run_follow", _fake_follow(iter([("OUTSIDE_TOLERANCE", 0)] * 3), follows))
    outcomes, why = coverage_run.drive_perimeter(None, None, None, _pplan(3), timeout=1.0, max_fail=1)
    assert why == "" and [f[0] for f in follows] == ["P0000f", "P0001f", "P0002f"]
    assert {o.result for o in outcomes} == {"OUTSIDE_TOLERANCE"}


def test_perimeter_failures_in_row_stop_and_rest_not_sent(coverage_run, monkeypatch):
    monkeypatch.setattr(coverage_run, "run_goal", lambda *a, **kw: ("STATUS_ABORTED", 0))
    outcomes, why = coverage_run.drive_perimeter(None, None, None, _pplan(4), timeout=1.0, max_fail=2)
    assert why == "2_failures_in_row"
    assert [o.result for o in outcomes] == ["ABORTED", "NOT_SENT"] * 2 + ["NOT_SENT"] * 4
    assert [o.name for o in outcomes][-2:] == ["P0003a", "P0003f"]


def test_signal_during_follow_cancels_and_marks_rest(coverage_run, monkeypatch):
    stop = coverage_run.StopSignal()
    monkeypatch.setattr(coverage_run, "run_goal", lambda *a, **kw: ("STATUS_SUCCEEDED", 0))

    def fake_follow(n, cl, name, path, timeout, stop=None):
        sig(signal.SIGINT)
        assert stop()
        return "INTERRUPTED", 0

    sig = stop
    monkeypatch.setattr(coverage_run, "run_follow", fake_follow)
    outcomes, why = coverage_run.drive_perimeter(None, None, None, _pplan(2), timeout=1.0, max_fail=3, stop=stop)
    assert why == "interrupted_SIGINT"
    assert [o.result for o in outcomes] == ["SUCCEEDED", "INTERRUPTED", "NOT_SENT", "NOT_SENT"]


def test_snake_stop_leaves_perimeter_not_sent(coverage_run, monkeypatch):
    monkeypatch.setattr(coverage_run, "drive", lambda *a, **kw: ([coverage_run.GoalOutcome("L0", "ABORTED")], "5_x"))
    monkeypatch.setattr(coverage_run, "drive_perimeter", lambda *a, **kw: pytest.fail("нырки после остановки"))
    node = types.SimpleNamespace(track=[(0.0, 0.0, 0.0, 0.0)])
    args = coverage_run.parse_args(["--perimeter"])
    snake, perim, why, k0 = coverage_run._drive_all(node, (None, None, None), args, [], _pplan(2), None)
    assert why == "5_x" and k0 == 1
    assert [o.result for o in perim] == ["NOT_SENT"] * 4


def test_perimeter_only_skips_the_snake(coverage_run, monkeypatch):
    monkeypatch.setattr(coverage_run, "drive", lambda *a, **kw: pytest.fail("змейка при --perimeter-only"))
    monkeypatch.setattr(
        coverage_run, "drive_perimeter", lambda *a, **kw: ([coverage_run.GoalOutcome("P0000a", "OK")], "")
    )
    node = types.SimpleNamespace(track=[])
    args = coverage_run.parse_args(["--perimeter-only", "--wall-offset", "0.45"])
    assert args.wall_offset == 0.45 and not args.perimeter
    snake, perim, why, k0 = coverage_run._drive_all(node, (None, None, None), args, [], _pplan(1), None)
    assert snake == [] and [o.name for o in perim] == ["P0000a"] and k0 == 0


def _watchdog(coverage_run, monkeypatch, answer):
    """Узел с клиентом параметров сторожа: ``answer`` — срок в ответе; None — сервиса параметров в графе нет."""
    asked = []
    reply = types.SimpleNamespace(values=[types.SimpleNamespace(double_value=answer)])
    client = types.SimpleNamespace(
        wait_for_service=lambda timeout_sec: answer is not None,
        call_async=lambda request: asked.append(request.names) or types.SimpleNamespace(result=lambda: reply),
    )
    node = types.SimpleNamespace(create_client=lambda srv, name: asked.append(name) or client)
    monkeypatch.setattr(coverage_run.rclpy, "spin_until_future_complete", lambda *a, **kw: None, raising=False)
    return node, asked


def test_orphan_timeout_is_read_from_the_watchdog(coverage_run, monkeypatch):
    node, asked = _watchdog(coverage_run, monkeypatch, 1.5)
    assert coverage_run.orphan_timeout_s(node) == 1.5
    assert asked == ["/followpath_watchdog/get_parameters", ["orphan_timeout_s"]]
    node, asked = _watchdog(coverage_run, monkeypatch, None)
    assert coverage_run.orphan_timeout_s(node) is None
    assert len(asked) == 1  # сервиса нет — не спрашиваем


def test_perimeter_waits_for_an_orphan_timeout_longer_than_the_strip(coverage_run, monkeypatch):
    """Нырок — FollowPath без родительской цели (#4607): срок сторожа короче таймаута нырка гасит каждый путь."""
    limit = coverage_run.goal_timeout(_pplan(1).driven()[0][1], 1, 45.0)
    for orphan, words in (
        (1.5, ("1.5 с", f"{limit:.0f} с", "SIM_ORPHAN_TIMEOUT_S", "HIL_ORPHAN_TIMEOUT_S")),
        (limit - 0.1, ("HIL_ORPHAN_TIMEOUT_S",)),
        (None, ("не ответил",)),
    ):
        why = coverage_run.perimeter_blocked(_watchdog(coverage_run, monkeypatch, orphan)[0], _pplan(2), 45.0)
        assert [word for word in words if word not in why] == [], (orphan, why)
    for orphan in (limit, 600.0):
        assert coverage_run.perimeter_blocked(_watchdog(coverage_run, monkeypatch, orphan)[0], _pplan(2), 45.0) == ""
    # Нырков в плане нет — срок не важен, сторожа не спрашиваем.
    node, asked = _watchdog(coverage_run, monkeypatch, 1.5)
    assert coverage_run.perimeter_blocked(node, _pplan(0), 45.0) == "" and asked == []


@pytest.mark.parametrize("orphan, code", [(1.5, 2), (600.0, 0)])
def test_short_orphan_timeout_stops_the_run_before_the_first_goal(
    coverage_run, monkeypatch, tmp_path, capsys, orphan, code
):
    """Обход Depot — полтора часа змейки: про короткий срок сторожа надо узнать до неё, а не у первой стены."""
    node, _ = _watchdog(coverage_run, monkeypatch, orphan)
    node.gt, node.track, node.pose_samples, node.simt = (0.0, 0.0, 0.0), [], [], lambda: 0.0
    driven = []
    for name, stub in {
        "_init_ros": lambda: None,
        "CoverageMon": lambda: node,
        "_clients": lambda *a: (None, None, None),
        "grab_map": lambda *a, **kw: object(),
        "coverage_space": lambda *a, **kw: None,
        "plan_coverage": lambda *a, **kw: types.SimpleNamespace(poses=[]),
        "_write_plan": lambda *a: None,
        "_plan_perimeter": lambda *a: _pplan(1),
        "_drive_all": lambda *a: driven.append(a) or ([], [], "", 0),
        "_report_perimeter": lambda *a: None,
        "finish": lambda *a: None,
    }.items():
        monkeypatch.setattr(coverage_run, name, stub)
    monkeypatch.setattr(coverage_run.StopSignal, "install", lambda self: self)  # обработчики pytest не трогаем
    monkeypatch.setattr(coverage_run.rclpy, "shutdown", lambda: None, raising=False)
    assert coverage_run.main(["--perimeter", "--out", str(tmp_path)]) == code
    assert len(driven) == (0 if code else 1)
    assert ("COVERAGE_FAIL /followpath_watchdog" in capsys.readouterr().out) == bool(code)


# ── Подъезд к началу полосы и лестница восстановлений в таймауте (#5874) ─────


def test_needs_approach_by_distance_and_heading(coverage_run):
    start = CoveragePose(3.0, 1.0, math.pi, 0, 0, "start")
    assert coverage_run.needs_approach(None, start)
    assert not coverage_run.needs_approach((3.2, 1.1, math.pi - 0.3), start)
    assert coverage_run.needs_approach((3.0, 1.47, math.pi), start)  # Depot 22.12: 0.47 м сбоку — челнок без подъезда
    assert coverage_run.needs_approach((3.0, 1.0, 0.0), start)  # лицом не туда — разворот посреди цели
    assert not coverage_run.needs_approach((3.0, 1.0, -math.pi + 0.1), start)  # курс через ±180°


def test_skipped_approach_is_within_the_radius_nav2_drops_passed_goals(coverage_run):
    """Подъезд пропускаем, только если начало полосы Nav2 сразу сочтёт пройденным. Иначе план каждую секунду ведёт
    назад к нему: Depot 22.12, полоса L0025 — челнок до TIMEOUT 216–223 с в обоих обходах. Точки на полосе стоят
    дальше этого радиуса: иначе Nav2 снимал бы следующую вместе с текущей и полосу они не держали бы."""
    radii = [float(node.get("radius")) for node in ET.parse(THROUGH_POSES_TREE).iter("RemovePassedGoals")]
    assert radii and coverage_run.APPROACH_SKIP_M < min(radii)
    assert coverage_run.WAYPOINT_STEP_M > max(radii)


def test_lanes_nav2_reached_do_not_count_as_failures(coverage_run, monkeypatch):
    monkeypatch.setattr(coverage_run, "run_lane", lambda *a, **kw: ("OUTSIDE_TOLERANCE", 0, 1))
    outcomes, why = coverage_run.drive(None, None, _lanes(2, 2, 2), timeout=1.0, max_fail=1, lanes=True)
    assert why == "" and [(o.result, o.passed) for o in outcomes] == [("OUTSIDE_TOLERANCE", 2)] * 3


def test_lane_timeout_adds_recovery_allowance(coverage_run):
    group = _lanes(2)
    assert coverage_run.lane_timeout(group, None, 45.0, recovery_s=140.0) == pytest.approx(
        coverage_run.lane_timeout(group, None, 45.0) + 140.0
    )


def test_lane_with_nav_approaches_start_then_sends_the_rest(coverage_run, monkeypatch):
    goals, lanes = [], []

    def fake_run_goal(n, cl, name, x, y, yaw, timeout, stop=None):
        goals.append((name, cl, x, y, yaw, round(timeout, 3)))
        return "STATUS_SUCCEEDED", 0

    def fake_run_lane(n, cl, name, poses, timeout, stop=None):
        lanes.append((name, cl, poses, round(timeout, 3)))
        return "STATUS_SUCCEEDED", 0, 0

    monkeypatch.setattr(coverage_run, "run_goal", fake_run_goal)
    monkeypatch.setattr(coverage_run, "run_lane", fake_run_lane)
    group = _lanes(3)
    outcomes, why = coverage_run.drive(
        None, "lane", group, timeout=45.0, max_fail=3, lanes=True, nav="nav", recovery_s=140.0
    )
    assert why == ""
    assert [(o.name, o.result, o.poses, o.passed) for o in outcomes] == [
        ("L0000_c0l0a", "SUCCEEDED", 1, 1),
        ("L0000_c0l0", "SUCCEEDED", 2, 2),
    ]
    first = group[0]
    assert goals == [("L0000_c0l0a", "nav", round(first.x, 3), round(first.y, 3), round(math.degrees(first.yaw), 1),
                      round(45.0 + 140.0, 3))]  # fmt: skip
    speed = coverage_run.SPEED_MPS
    name, client, poses, timeout = lanes[0]
    assert (name, client, len(poses)) == ("L0000_c0l0", "lane", 2)
    assert poses[0][:2] == (round(group[1].x, 3), round(group[1].y, 3))
    assert timeout == round(45.0 + 2.0 / speed + 140.0, 3)  # одна остановка; путь от начала полосы: 1 м + 1 м


def test_failed_approach_leaves_the_lane_not_sent_and_counts_one_failure(coverage_run, monkeypatch):
    monkeypatch.setattr(coverage_run, "run_goal", lambda *a, **kw: ("STATUS_ABORTED", 0))
    monkeypatch.setattr(coverage_run, "run_lane", lambda *a, **kw: pytest.fail("без подъезда полоса не шлётся"))
    outcomes, why = coverage_run.drive(None, "lane", _lanes(3, 2), timeout=1.0, max_fail=1, lanes=True, nav="nav")
    assert why == "1_failures_in_row"
    assert [(o.name, o.result, o.poses) for o in outcomes] == [
        ("L0000_c0l0a", "ABORTED", 1),
        ("L0000_c0l0", "NOT_SENT", 2),
        ("g0001", "NOT_SENT", 2),
    ]
    assert sum(o.poses for o in outcomes) == 5 and sum(o.passed for o in outcomes) == 0


def test_robot_already_at_lane_start_goes_without_approach(coverage_run, monkeypatch):
    monkeypatch.setattr(coverage_run, "run_goal", lambda *a, **kw: pytest.fail("робот уже в начале полосы"))
    monkeypatch.setattr(coverage_run, "run_lane", lambda n, cl, name, poses, t, stop=None: ("STATUS_SUCCEEDED", 0, 0))
    group = _lanes(2)
    start = group[0]
    monitor = types.SimpleNamespace(gt=(start.x + 0.1, start.y, math.degrees(start.yaw) + 10.0))
    outcomes, _ = coverage_run.drive(monitor, "lane", group, timeout=1.0, max_fail=3, lanes=True, nav="nav")
    assert [(o.name, o.poses) for o in outcomes] == [("L0000_c0l0", 2)]


@pytest.mark.parametrize("raw, reached", [("STATUS_SUCCEEDED", True), ("STATUS_ABORTED", False)])
def test_lane_cut_to_its_first_pose_is_just_the_approach(coverage_run, monkeypatch, raw, reached):
    """``--max-poses`` обрывает последнюю полосу на первой точке. 22.12: эта поза уходила как NavigateToPose клиентом
    NavigateThroughPoses, и обход падал TypeError на последней цели."""
    goals, lanes = [], []

    def fake_run_goal(n, cl, name, x, y, yaw, timeout, stop=None):
        goals.append((name, cl))
        return raw if name.startswith("L0001") else "STATUS_SUCCEEDED", 0

    def fake_run_lane(n, cl, name, poses, timeout, stop=None):
        lanes.append((name, cl, len(poses)))
        return "STATUS_SUCCEEDED", 0, 0

    monkeypatch.setattr(coverage_run, "run_goal", fake_run_goal)
    monkeypatch.setattr(coverage_run, "run_lane", fake_run_lane)
    cut = _lanes(3, 3)[:4]
    outcomes, why = coverage_run.drive(None, "lane", cut, timeout=1.0, max_fail=3, lanes=True, nav="nav")
    assert why == ""
    assert goals == [("L0000_c0l0a", "nav"), ("L0001_c0l1a", "nav")]
    assert lanes == [("L0000_c0l0", "lane", 2)]
    assert [(o.name, o.poses) for o in outcomes] == [("L0000_c0l0a", 1), ("L0000_c0l0", 2), ("L0001_c0l1a", 1)]
    assert outcomes[-1].reached is reached


def test_lane_cut_to_its_first_pose_without_approach_goes_as_a_lane(coverage_run, monkeypatch):
    """``--no-approach``: клиент один, NavigateThroughPoses, и одна поза уходит им же."""
    lanes = []

    def fake_run_lane(n, cl, name, poses, timeout, stop=None):
        lanes.append((name, cl, len(poses)))
        return "STATUS_SUCCEEDED", 0, 0

    monkeypatch.setattr(coverage_run, "run_goal", lambda *a, **kw: pytest.fail("NavigateToPose клиентом полос"))
    monkeypatch.setattr(coverage_run, "run_lane", fake_run_lane)
    outcomes, _ = coverage_run.drive(None, "lane", _lanes(2, 2)[:3], timeout=1.0, max_fail=3, lanes=True)
    assert lanes == [("L0000_c0l0", "lane", 2), ("L0001_c0l1", "lane", 1)]
    assert [(o.poses, o.passed) for o in outcomes] == [(2, 2), (1, 1)]


def test_cli_approach_and_recovery_allowance_defaults(coverage_run):
    args = coverage_run.parse_args([])
    assert args.recovery_allowance == 140.0 and not args.no_approach
    args = coverage_run.parse_args(["--no-approach", "--recovery-allowance", "0"])
    assert args.no_approach and args.recovery_allowance == 0.0


def test_approach_outside_checker_tolerance_still_starts_the_lane(coverage_run, monkeypatch):
    lanes = []
    monkeypatch.setattr(coverage_run, "run_goal", lambda *a, **kw: ("OUTSIDE_TOLERANCE", 0))

    def fake_run_lane(n, cl, name, poses, timeout, stop=None):
        lanes.append((name, len(poses)))
        return "STATUS_SUCCEEDED", 0, 0

    monkeypatch.setattr(coverage_run, "run_lane", fake_run_lane)
    outcomes, why = coverage_run.drive(None, "lane", _lanes(2), timeout=1.0, max_fail=1, lanes=True, nav="nav")
    assert why == ""
    assert lanes == [("L0000_c0l0", 1)]
    assert [(o.name, o.result) for o in outcomes] == [("L0000_c0l0a", "OUTSIDE_TOLERANCE"), ("L0000_c0l0", "SUCCEEDED")]


def test_follow_path_goal_is_judged_with_its_end_yaw(coverage_run, monkeypatch):
    """GOAL_END судит цель и по курсу (#6825): конец нырка без курса ронял периметр на первом же пути (IndexError)."""
    route = sys.modules["route"]
    monkeypatch.setattr(coverage_run, "FollowPath", types.SimpleNamespace(Goal=types.SimpleNamespace))
    monkeypatch.setattr(
        coverage_run, "NavPath", lambda: types.SimpleNamespace(header=types.SimpleNamespace(frame_id=""), poses=[])
    )
    monkeypatch.setattr(coverage_run, "_pose", lambda x, y, yaw: (x, y, yaw))
    monkeypatch.setattr(route.rclpy, "spin_until_future_complete", lambda *a, **kw: None, raising=False)
    monkeypatch.setattr(route, "_wait_result", lambda *a, **kw: "STATUS_SUCCEEDED")
    handle = types.SimpleNamespace(accepted=True)
    client = types.SimpleNamespace(
        send_goal_async=lambda goal, feedback_callback: types.SimpleNamespace(result=lambda: handle)
    )
    node = types.SimpleNamespace(
        gt=(2.0, 1.0, 91.0),
        em_episodes=3,
        recoveries=0,
        on_fb=None,
        simt=lambda: 1.0,
        map_pose=lambda: (2.0, 1.0, 90.0),
    )
    path = [(2.0, 0.0, math.pi / 2), (2.0, 1.0, math.pi / 2)]
    assert coverage_run.run_follow(node, client, "P0000f", path, 45.0) == ("STATUS_SUCCEEDED", 0)
    node.gt = (2.0, 1.0, 0.0)  # доехал, но смотрит не туда
    assert coverage_run.run_follow(node, client, "P0000f", path, 45.0) == ("OUTSIDE_TOLERANCE", 0)
