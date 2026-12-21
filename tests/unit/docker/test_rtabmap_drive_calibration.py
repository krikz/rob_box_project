"""Как привод исполняет команду скорости (#6302, пол 21.12.2026) — план и разбор ``drive_calibration.py`` без ROS.

``docker/main/scripts/rtabmap/drive_calibration.py`` гоняет робота по шагам «вперёд-назад» и «±90°» через
``/cmd_vel_web`` и пишет позы ICP и колёса по eRPM. Здесь модель робота с известными числами (добавка и наклон
команды, масштаб eRPM, база колёс, поворот лидара) проверяет:

* шаги кончаются по цели ICP, робот возвращается к старту; ICP молчит — стоп по колёсам; стоит — по сроку;
* разбор восстанавливает «настоящая = a + b·команда» для хода и разворота, eRPM/ICP, базу колёс и уход вбок
  (одного знака вперёд и назад);
* проверка места по скану: тесная полоса — без хода, тесный круг — без разворота, свой корпус — не препятствие;
* запись сохраняется и разбирается командой ``analyze``; опасные ключи отвергаются до ROS; конфиг Main читается.
"""

from __future__ import annotations

import importlib.util
import json
import math
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "docker" / "main" / "scripts" / "rtabmap" / "drive_calibration.py"
CONFIG_DIR = ROOT / "docker" / "main" / "config"
_spec = importlib.util.spec_from_file_location("drive_calibration", SCRIPT)
tool = importlib.util.module_from_spec(_spec)
sys.modules["drive_calibration"] = tool  # dataclass ищет свой модуль в sys.modules
_spec.loader.exec_module(tool)

RADIUS = 0.1143
#: Модель пола 21.12: ход 0,10 → 0,137 (добавка + наклон), разворот 0,3 → 0,38.
LINEAR = (0.085, 0.52)
ANGULAR = (0.07, 1.03)
ERPM_SCALE = 0.96
WHEEL_BASE = 0.67
LIDAR_YAW = math.radians(7.7)


class FloorRobot:
    """Робот на полу: команда → настоящая скорость по ``LINEAR``/``ANGULAR`` (с нулём на нуле), ICP с повёрнутым на
    ``lidar_yaw`` смещением (поворот звена лидара в URDF), колёса по eRPM с масштабом ``erpm_scale``."""

    def __init__(self, linear=LINEAR, angular=ANGULAR, erpm_scale=ERPM_SCALE, base=WHEEL_BASE,
                 lidar_yaw=LIDAR_YAW, moves=True):
        self.linear, self.angular, self.erpm_scale, self.base = linear, angular, erpm_scale, base
        self.lidar_yaw, self.moves = lidar_yaw, moves
        self.x = self.y = self.yaw = 0.0
        self.left_angle = self.right_angle = 0.0
        self.left_rate = self.right_rate = 0.0

    @staticmethod
    def _real(command, model):
        if command == 0.0:
            return 0.0
        return math.copysign(model[0] + model[1] * abs(command), command)

    def step(self, command, dt):
        v = self._real(command[0], self.linear) if self.moves else 0.0
        w = self._real(command[1], self.angular) if self.moves else 0.0
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        self.yaw += w * dt
        left = self.erpm_scale * (v - w * self.base / 2.0)
        right = self.erpm_scale * (v + w * self.base / 2.0)
        self.left_rate, self.right_rate = left / RADIUS, right / RADIUS
        self.left_angle += self.left_rate * dt
        self.right_angle += self.right_rate * dt

    def pose(self, t):
        c, s = math.cos(self.lidar_yaw), math.sin(self.lidar_yaw)
        return tool.PoseSample(t, c * self.x - s * self.y, s * self.x + c * self.y, self.yaw)

    def wheels(self, t):
        return tool.WheelSample(t, self.left_rate, self.right_rate, self.left_angle, self.right_angle)


def drive(robot, steps, icp=True, settle=1.0, hz=20.0, limit_s=400.0):
    """Прогон плана на модели: такт управления ``hz``, ICP 10 Гц, колёса на каждом такте."""
    plan = tool.DrivePlan(steps, settle, 0.0, RADIUS)
    poses, wheels = [], []
    t, dt, tick = 0.0, 1.0 / hz, 0
    command = (0.0, 0.0)
    while t < limit_s:
        if icp and tick % 2 == 0:
            poses.append(robot.pose(t))
        wheels.append(robot.wheels(t))
        command = plan.command(t, t, poses[-1] if poses else None, wheels[-1])
        if command is None:
            break
        robot.step(command, dt)
        t += dt
        tick += 1
    return plan, poses, wheels


def default_robot():
    return tool.Robot(tool.FALLBACK_FOOTPRINT, RADIUS, 1.11, -0.02, "тест")


# ── План ───────────────────────────────────────────────────────────────────────


def test_steps_go_there_and_back_with_timeouts_from_the_ordered_time():
    steps = tool.build_steps((0.1,), (0.3,), 0.25, math.radians(90.0))
    assert [(step.kind, step.command) for step in steps] == [
        ("linear", 0.1), ("linear", -0.1), ("angular", 0.3), ("angular", -0.3)]
    assert steps[0].timeout_s == pytest.approx(0.25 / 0.1 * tool.STEP_TIMEOUT_FACTOR + tool.STEP_TIMEOUT_EXTRA_S)
    assert steps[2].target == pytest.approx(math.pi / 2)


def test_plan_ends_each_step_at_the_icp_target_and_returns_to_start():
    robot = FloorRobot(lidar_yaw=0.0)
    steps = tool.build_steps((0.05, 0.1, 0.2), (0.2, 0.4), 0.25, math.radians(90.0))
    plan, _poses, _wheels = drive(robot, steps)
    assert [run.reason for run in plan.runs] == ["цель по ICP"] * len(steps)
    for run in plan.runs:
        assert run.progress == pytest.approx(run.step.target, abs=0.03 if run.step.kind == "linear" else 0.05)
    # Туда-обратно: робот вернулся к старту с точностью до проскока такта.
    assert math.hypot(robot.x, robot.y) < 0.05
    assert abs(math.remainder(robot.yaw, 2.0 * math.pi)) < math.radians(4.0)


def test_silent_icp_stops_the_step_by_wheels():
    robot = FloorRobot(lidar_yaw=0.0)
    steps = tool.build_steps((0.1,), (), 0.25, math.radians(90.0))
    plan, poses, _wheels = drive(robot, steps, icp=False)
    assert not poses
    assert [run.reason for run in plan.runs] == ["страховка по колёсам"] * 2
    # По колёсам — 1,3 цели с масштабом eRPM 0,96: по полу чуть больше, но не до срока.
    assert plan.runs[0].progress == pytest.approx(0.25 * tool.ERPM_STOP_FACTOR, abs=0.02)


def test_robot_that_does_not_move_ends_steps_by_timeout():
    robot = FloorRobot(moves=False)
    steps = tool.build_steps((0.2,), (), 0.25, math.radians(90.0))
    plan, _poses, _wheels = drive(robot, steps)
    assert [run.reason for run in plan.runs] == ["срок", "срок"]
    assert all(abs(run.progress) < 1e-9 for run in plan.runs)


def test_plan_settles_with_zero_before_and_after_and_then_ends():
    plan = tool.DrivePlan(tool.build_steps((0.1,), (), 0.25, 1.0), 1.0, 0.0, RADIUS)
    pose = tool.PoseSample(0.0, 0.0, 0.0, 0.0)
    assert plan.command(0.5, 0.5, pose, None) == (0.0, 0.0)
    assert plan.command(1.0, 1.0, pose, None) == (0.1, 0.0)
    assert plan.command(1.1, 1.1, tool.PoseSample(1.1, 0.3, 0.0, 0.0), None) == (0.0, 0.0)
    assert plan.runs[0].reason == "цель по ICP"
    assert plan.command(2.2, 2.2, tool.PoseSample(2.2, 0.3, 0.0, 0.0), None) == (-0.1, 0.0)
    assert plan.command(2.3, 2.3, tool.PoseSample(2.3, 0.0, 0.0, 0.0), None) == (0.0, 0.0)
    assert plan.command(3.4, 3.4, tool.PoseSample(3.4, 0.0, 0.0, 0.0), None) is None


# ── Разбор ─────────────────────────────────────────────────────────────────────


@pytest.fixture(scope="module")
def floor_result():
    robot = FloorRobot()
    steps = tool.build_steps(tool.DEFAULT_SPEEDS, tool.DEFAULT_RATES, 0.25, math.radians(90.0))
    plan, poses, wheels = drive(robot, steps)
    return tool.analyze(plan.runs, poses, wheels, default_robot()), plan, poses, wheels


def test_analysis_recovers_the_additive_command_model(floor_result):
    result = floor_result[0]
    assert result["ok"] is True
    linear, angular = result["fit"]["linear"], result["fit"]["angular"]
    assert linear["a"] == pytest.approx(LINEAR[0], abs=0.005)
    assert linear["b"] == pytest.approx(LINEAR[1], abs=0.03)
    assert angular["a"] == pytest.approx(ANGULAR[0], abs=0.01)
    assert angular["b"] == pytest.approx(ANGULAR[1], abs=0.04)
    step = next(s for s in result["steps"] if s["kind"] == "linear" and s["command"] == 0.1)
    assert step["ratio"] == pytest.approx((LINEAR[0] + LINEAR[1] * 0.1) / 0.1, rel=0.03)


def test_analysis_gives_erpm_scale_wheel_base_and_lidar_yaw(floor_result):
    result = floor_result[0]
    assert result["erpm_over_icp"]["mean"] == pytest.approx(ERPM_SCALE, abs=0.01)
    assert result["wheel_base"]["mean"] == pytest.approx(ERPM_SCALE * WHEEL_BASE, abs=0.01)
    assert result["wheel_base"]["config"] == 1.11
    # Вперёд и назад — один знак: поворот лидара в URDF, а не уход робота вбок.
    lateral = [s["lateral_deg"] for s in result["steps"] if s["kind"] == "linear"]
    assert all(value == pytest.approx(7.7, abs=0.2) for value in lateral)
    assert result["lateral_deg"] == pytest.approx(7.7, abs=0.2)
    assert "ход: настоящая = +0.08" in result["summary"]
    assert "разобрано шагов 16 из 16" in result["summary"]


def test_short_step_is_not_analyzed_and_warned():
    run = tool.StepRun(tool.Step("linear", 0.2, 0.25, 5.0), 10.0, 10.9, "цель по ICP", 0.25)
    poses = [tool.PoseSample(10.0 + 0.1 * i, 0.02 * i, 0.0, 0.0) for i in range(10)]
    wheels = [tool.WheelSample(10.0 + 0.05 * i, 1.0, 1.0, 0.0, 0.0) for i in range(20)]
    result = tool.analyze([run], poses, wheels, default_robot())
    assert result["ok"] is False
    assert result["steps"][0]["ok"] is False
    assert "короче" in result["steps"][0]["why"]
    assert any("не разобран" in warning for warning in result["warnings"])


def test_fit_line_needs_two_different_commands():
    assert tool.fit_line([(0.1, 0.13)]) is None
    assert tool.fit_line([(0.1, 0.13), (-0.1, -0.13)]) is None
    fit = tool.fit_line([(0.1, 0.137), (0.2, 0.189), (-0.2, -0.189)])
    assert fit["a"] == pytest.approx(0.085, abs=1e-3)
    assert fit["b"] == pytest.approx(0.52, abs=1e-2)


def test_side_means_by_wheel_names():
    names = ["left_front_wheel_joint", "left_rear_wheel_joint", "right_front_wheel_joint", "right_rear_wheel_joint"]
    means = tool.side_means(names, [1.0, 3.0, -2.0, -4.0], [0.5, 1.5, 2.0, 4.0])
    assert means == pytest.approx((1.0, 3.0, 2.0, -3.0))
    assert tool.side_means(["left_front_wheel_joint"], [0.0], [0.0]) is None


# ── Место ──────────────────────────────────────────────────────────────────────


def wall(x0, x1, y0, y1, n=60):
    return [(x0 + (x1 - x0) * i / (n - 1), y0 + (y1 - y0) * i / (n - 1)) for i in range(n)]


def test_clearance_counts_the_body_corridor_and_the_corner_circle():
    footprint = tool.FALLBACK_FOOTPRINT
    points = wall(1.0, 1.0, -1.0, 1.0) + wall(-0.9, -0.9, -1.0, 1.0) + [(0.1, 0.1), (0.5, 0.6)]
    room = tool.clearance(points, footprint, 0.0)
    assert room.front == pytest.approx(1.0 - 0.3064, abs=1e-3)
    assert room.rear == pytest.approx(0.9 - 0.3036, abs=1e-3)
    # Точка (0.5, 0.6) вне полосы, но ближе всех к кругу углов; (0.1, 0.1) внутри корпуса — не препятствие.
    assert room.spin_radius == pytest.approx(math.hypot(0.3064, 0.3025), abs=1e-4)
    assert room.spin == pytest.approx(math.hypot(0.5, 0.6) - room.spin_radius, abs=1e-4)


def test_space_verdict_refuses_tight_corridor_and_tight_circle():
    tight = tool.Clearance(front=0.40, rear=1.0, spin=0.05, spin_radius=0.43, points=100)
    linear, angular, notes = tool.space_verdict(tight, 0.25, True, True)
    assert (linear, angular) == (False, False)
    assert len(notes) == 2 and "вперёд 0.40" in notes[0] and "запас круга углов +0.05" in notes[1]
    roomy = tool.Clearance(front=0.60, rear=0.60, spin=0.30, spin_radius=0.43, points=100)
    assert tool.space_verdict(roomy, 0.25, True, True) == (True, True, [])
    assert tool.space_verdict(roomy, 0.25, False, True) == (False, True, [])
    # Как на полу 21.12 в 11:30Z: впереди 0,71, сзади 0,61, круг +0,27 — прогон по умолчанию проходит.
    floor = tool.Clearance(front=0.71, rear=0.61, spin=0.27, spin_radius=0.43, points=2000)
    assert tool.space_verdict(floor, tool.DEFAULT_DISTANCE, True, True)[:2] == (True, True)


# ── Файлы, ключи, конфиг ───────────────────────────────────────────────────────


def test_recording_round_trip_and_cli_analyze(floor_result, tmp_path):
    _result, plan, poses, wheels = floor_result
    path = tmp_path / "drive.json"
    tool.save_recording(str(path), plan.runs, poses, wheels, 0, {"cmd_topic": "/cmd_vel_web"})
    runs, poses2, wheels2, lost, meta = tool.load_recording(str(path))
    assert len(runs) == len(plan.runs) and len(poses2) == len(poses) and len(wheels2) == len(wheels)
    assert lost == 0 and meta["cmd_topic"] == "/cmd_vel_web"
    completed = subprocess.run(
        [sys.executable, str(SCRIPT), "analyze", str(path), "--config-dir", str(CONFIG_DIR)],
        capture_output=True, text=True, encoding="utf-8", check=False,
    )
    assert completed.returncode == 0, completed.stderr
    result = json.loads(completed.stdout)
    assert result["fit"]["linear"]["a"] == pytest.approx(LINEAR[0], abs=0.005)


def test_foreign_recording_is_refused(tmp_path):
    path = tmp_path / "axis.json"
    path.write_text(json.dumps({"format": "rotation_axis/1"}), encoding="utf-8")
    with pytest.raises(ValueError):
        tool.load_recording(str(path))


@pytest.mark.parametrize("arguments", [
    ["measure", "--speeds", "0.5"],
    ["measure", "--rates", "0.8"],
    ["measure", "--distance", "1.0"],
    ["measure", "--angle", "270"],
    ["measure", "--no-linear", "--no-angular"],
    ["measure", "--speeds", "0,1"],
])
def test_dangerous_or_empty_runs_are_refused_before_ros(arguments):
    with pytest.raises(SystemExit) as raised:
        tool.main(arguments)
    assert raised.value.code == 2


def test_robot_is_read_from_the_main_config():
    robot = tool.load_robot(str(CONFIG_DIR))
    assert robot.notes == ()
    assert robot.wheel_radius == pytest.approx(0.1143)
    assert robot.wheel_separation == pytest.approx(0.67)  # колея на развороте по eRPM и ICP, пол 21.12 (#6733)
    assert robot.wheel_separation == pytest.approx(tool.FALLBACK_WHEEL_SEPARATION)
    assert robot.footprint == tool.FALLBACK_FOOTPRINT
    assert robot.rotation_center_x == pytest.approx(-0.02)


def test_slowest_default_step_is_the_nav2_backup_speed_with_a_long_timeout():
    """0,025 м/с — отъезд дерева Nav2: срок шага ≥ 15 с, чтобы честные 0,025 успели проехать 0,25 м."""
    steps = tool.build_steps(tool.DEFAULT_SPEEDS, (), tool.DEFAULT_DISTANCE, 1.0)
    assert steps[0].command == 0.025 and steps[1].command == -0.025
    assert steps[0].timeout_s >= 15.0


def test_tight_front_is_driven_backward_first_and_returns_to_start():
    """Мастерская 21.12, 14:41Z: впереди 0,34 м, сзади 0,70 — вперёд нельзя, а «сначала назад» проходит:
    в обратную сторону робот только возвращается к старту, ему хватает стопа сторожа с запасом."""
    workshop = tool.Clearance(front=0.34, rear=0.70, spin=0.08, spin_radius=0.445, points=448)
    assert tool.space_verdict(workshop, 0.25, True, False)[0] is False
    linear, angular, notes = tool.space_verdict(workshop, 0.25, True, False, backward_first=True)
    assert (linear, angular, notes) == (True, False, [])
    # Спереди меньше стопа сторожа с запасом — и назад-вперёд нельзя: возврат упрётся в сторожа.
    wall = tool.Clearance(front=0.25, rear=0.70, spin=0.08, spin_radius=0.445, points=448)
    linear, _angular, notes = tool.space_verdict(wall, 0.25, True, False, backward_first=True)
    assert linear is False and "назад 0.55" in notes[0] and "вперёд 0.30" in notes[0]
    steps = tool.build_steps((0.025, 0.1), (), 0.25, 1.0, backward_first=True)
    assert [step.command for step in steps] == [-0.025, 0.025, -0.1, 0.1]
    robot = FloorRobot(lidar_yaw=0.0)
    plan, _poses, _wheels = drive(robot, steps)
    assert [run.reason for run in plan.runs] == ["цель по ICP"] * 4
    assert min(run.progress for run in plan.runs) > 0.24
    assert abs(robot.x) < 0.05 and robot.x <= 0.03  # вперёд от старта дальше проскока не уходит
