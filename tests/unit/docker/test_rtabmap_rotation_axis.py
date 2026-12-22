"""Замер оси разворота на месте по лидарной одометрии (#6629, #6302) — разбор без ROS.

``docker/main/scripts/rtabmap/rotation_axis.py`` пишет позы ICP и колёсную одометрию, пока робот крутится на месте, и
подгоняет ось: ``p_i = C − R(θ_i)·a``. Здесь синтетика с известной осью проверяет:

* ось находится с точностью до миллиметров при шуме ICP, и когда между отрезками робот сдвинулся;
* отрезки разворота выбираются по колёсной одометрии: ход, медленный поворот и разрыв в позах в подгонку не идут,
  смена стороны рвёт отрезок;
* короткая дуга — негодный замер (мало курса), и σ на ней больше, чем на обороте;
* отношение курса ICP к колёсному даёт поправку ``wheel_separation``;
* радиус угла корпуса и скорость, до которой сторож успевает, — те же числа, что в разборе торможения (доска KEK
  19:03Z и 19:13Z 20.12.2026), а встроенные запасные значения совпадают с конфигом Main;
* расписание ``--drive`` крутит в обе стороны до оборотов по ICP или до срока и кончается нулём;
* запись сохраняется и разбирается командой ``analyze`` без ROS; опасные ключи кручения отвергаются до ROS.
"""

from __future__ import annotations

import importlib.util
import json
import math
import random
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "docker" / "main" / "scripts" / "rtabmap" / "rotation_axis.py"
CONFIG_DIR = ROOT / "docker" / "main" / "config"
_spec = importlib.util.spec_from_file_location("rotation_axis", SCRIPT)
axis_tool = importlib.util.module_from_spec(_spec)
sys.modules["rotation_axis"] = axis_tool  # dataclass ищет свой модуль в sys.modules
_spec.loader.exec_module(axis_tool)
PoseSample = axis_tool.PoseSample
WheelSample = axis_tool.WheelSample

#: Ось Gazebo по правде (Кузнец, 19:11Z 20.12.2026) и немного вбок — чтобы проверялись обе координаты.
AXIS = (-0.146, 0.012)


def wrap(angle: float) -> float:
    return math.remainder(angle, 2.0 * math.pi)


def spin(axis, center, yaw0, rate, seconds, t0=0.0, noise=0.0, yaw_noise_deg=0.0, rng=None, hz=10.0, ratio=1.0):
    """Разворот на месте вокруг точки корпуса ``axis``, которая стоит в ``center``: позы ICP (10 Гц) и колёсная
    одометрия (50 Гц, ``open_loop``: заказанная ω = настоящая / ``ratio``)."""
    rng = rng or random.Random(0)
    poses = []
    for index in range(int(round(seconds * hz)) + 1):
        t = t0 + index / hz
        yaw = yaw0 + rate * (t - t0)
        c, s = math.cos(yaw), math.sin(yaw)
        x = center[0] - (c * axis[0] - s * axis[1]) + rng.gauss(0.0, noise)
        y = center[1] - (s * axis[0] + c * axis[1]) + rng.gauss(0.0, noise)
        poses.append(PoseSample(t, x, y, wrap(yaw + math.radians(rng.gauss(0.0, yaw_noise_deg)))))
    commanded = rate / ratio
    wheels = [
        WheelSample(t0 + index / 50.0, wrap(yaw0 + commanded * index / 50.0), 0.0, commanded)
        for index in range(int(round(seconds * 50.0)) + 1)
    ]
    return poses, wheels


def turns_seconds(turns: float, rate: float) -> float:
    return turns * 2.0 * math.pi / abs(rate)


@pytest.fixture(scope="module")
def robot():
    return axis_tool.load_robot(str(CONFIG_DIR))


# ── Подгонка ─────────────────────────────────────────────────────────────────


def test_full_turn_recovers_the_axis_within_millimetres(robot) -> None:
    rng = random.Random(6629)
    poses, wheels = spin(AXIS, (1.3, -0.7), 0.4, 0.3, turns_seconds(1.25, 0.3), noise=0.003, yaw_noise_deg=0.2,
                         rng=rng)
    result = axis_tool.analyze(poses, wheels, robot)
    assert result["ok"], result["warnings"]
    assert abs(result["axis"]["x_m"] - AXIS[0]) < 0.003
    assert abs(result["axis"]["y_m"] - AXIS[1]) < 0.003
    assert result["axis"]["sigma_m"] < 0.002
    # Шум ICP 3 мм по каждой оси — невязка того же порядка, не больше.
    assert result["axis"]["rms_m"] < 0.006
    assert result["axis"]["yaw_span_deg"] == pytest.approx(450.0, abs=5.0)
    assert result["samples"]["segments"] == 1
    assert result["by_direction"]["cw"] is None


def test_noise_free_fit_is_exact() -> None:
    poses, wheels = spin(AXIS, (0.0, 0.0), -2.0, -0.5, turns_seconds(1.0, 0.5))
    fit = axis_tool.fit_axis(axis_tool.spinning_segments(poses, wheels))
    assert fit.x == pytest.approx(AXIS[0], abs=1e-9)
    assert fit.y == pytest.approx(AXIS[1], abs=1e-9)
    assert fit.rms < 1e-9
    assert fit.centers[0] == pytest.approx((0.0, 0.0), abs=1e-9)


def test_robot_moved_between_spins_each_segment_keeps_its_centre(robot) -> None:
    rng = random.Random(1)
    ccw_poses, ccw_wheels = spin(AXIS, (2.0, 1.0), 0.0, 0.3, turns_seconds(1.25, 0.3), noise=0.002, rng=rng)
    start = ccw_poses[-1].t + 3.0
    # Между разворотами робот сдвинулся на 5 см (пульт, ковёр): общая ось, свой центр у отрезка.
    cw_poses, cw_wheels = spin(AXIS, (2.05, 1.0), 1.0, -0.5, turns_seconds(1.25, 0.5), t0=start, noise=0.002, rng=rng)
    result = axis_tool.analyze(ccw_poses + cw_poses, ccw_wheels + cw_wheels, robot)
    assert result["ok"], result["warnings"]
    assert abs(result["axis"]["x_m"] - AXIS[0]) < 0.003
    assert [row["direction"] for row in result["segments"]] == ["ccw", "cw"]
    assert result["segments"][1]["center_shift_m"] == pytest.approx(0.05, abs=0.003)
    for name in ("ccw", "cw"):
        assert abs(result["by_direction"][name]["x_m"] - AXIS[0]) < 0.004
    assert result["segments"][0]["mean_rate"] == pytest.approx(0.3, abs=1e-6)
    assert result["segments"][1]["mean_rate"] == pytest.approx(0.5, abs=1e-6)
    assert not any("расходятся" in warning for warning in result["warnings"])


def test_different_axis_per_direction_is_reported(robot) -> None:
    ccw_poses, ccw_wheels = spin((-0.10, 0.0), (0.0, 0.0), 0.0, 0.3, turns_seconds(1.25, 0.3))
    cw_poses, cw_wheels = spin((-0.18, 0.0), (0.0, 0.0), 0.0, -0.3, turns_seconds(1.25, 0.3), t0=40.0)
    result = axis_tool.analyze(ccw_poses + cw_poses, ccw_wheels + cw_wheels, robot)
    assert result["by_direction"]["ccw"]["x_m"] == pytest.approx(-0.10, abs=1e-6)
    assert result["by_direction"]["cw"]["x_m"] == pytest.approx(-0.18, abs=1e-6)
    assert any("расходятся на 80 мм" in warning for warning in result["warnings"])


def test_short_arc_is_not_a_good_measurement(robot) -> None:
    rng = random.Random(7)
    short_poses, short_wheels = spin(AXIS, (0.0, 0.0), 0.0, 0.3, math.radians(60.0) / 0.3, noise=0.003, rng=rng)
    short = axis_tool.analyze(short_poses, short_wheels, robot)
    assert not short["ok"]
    assert any("крутить дольше" in warning for warning in short["warnings"])
    # При том же шуме σ на дуге 60° больше, чем на обороте: курс почти не меняется, ось и центр связаны.
    full_poses, full_wheels = spin(AXIS, (0.0, 0.0), 0.0, 0.3, turns_seconds(1.0, 0.3), noise=0.003, rng=rng)
    short_fit = axis_tool.fit_axis(axis_tool.spinning_segments(short_poses, short_wheels))
    full_fit = axis_tool.fit_axis(axis_tool.spinning_segments(full_poses, full_wheels))
    assert short_fit.sigma > 3.0 * full_fit.sigma


# ── Отбор отрезков ───────────────────────────────────────────────────────────


def test_driving_slow_turns_and_gaps_are_not_rotation_in_place() -> None:
    poses, wheels = spin(AXIS, (0.0, 0.0), 0.0, 0.3, 10.0)
    # Те же позы, но колёса говорят «едем 0,2 м/с» — это не разворот на месте.
    driving = [WheelSample(w.t, w.yaw, 0.2, w.wz) for w in wheels]
    assert axis_tool.spinning_segments(poses, driving) == []
    # Медленнее 0,15 рад/с — не разворот (пульт у нуля).
    slow_poses, slow_wheels = spin(AXIS, (0.0, 0.0), 0.0, 0.1, 10.0)
    assert axis_tool.spinning_segments(slow_poses, slow_wheels) == []
    # Разрыв в позах ICP 1 с рвёт отрезок на два.
    gapped = [pose for pose in poses if not 4.0 < pose.t < 5.0]
    segments = axis_tool.spinning_segments(gapped, wheels)
    assert len(segments) == 2
    assert all(segment.direction == 1 for segment in segments)


def test_direction_change_splits_segments_and_poses_without_wheel_state_are_skipped() -> None:
    ccw_poses, ccw_wheels = spin(AXIS, (0.0, 0.0), 0.0, 0.4, 5.0)
    cw_poses, cw_wheels = spin(AXIS, (0.0, 0.0), 2.0, -0.4, 5.0, t0=5.1)
    segments = axis_tool.spinning_segments(ccw_poses + cw_poses, ccw_wheels + cw_wheels)
    assert [segment.direction for segment in segments] == [1, -1]
    # Колёсной одометрии нет на штамп позы (дальше 0,1 с) — поза не идёт в подгонку.
    late_wheels = [WheelSample(w.t + 0.5, w.yaw, w.vx, w.wz) for w in ccw_wheels]
    shifted = axis_tool.spinning_segments(ccw_poses, late_wheels)
    assert sum(len(segment.poses) for segment in shifted) < len(ccw_poses)


def test_without_wheel_odometry_segments_come_from_icp_yaw_rate(robot) -> None:
    poses, _wheels = spin(AXIS, (0.5, 0.5), 0.0, -0.3, turns_seconds(1.25, 0.3))
    result = axis_tool.analyze(poses, [], robot)
    assert result["axis"]["x_m"] == pytest.approx(AXIS[0], abs=1e-6)
    assert result["yaw_ratio"] is None
    assert any("нет колёсной одометрии" in warning for warning in result["warnings"])


def test_wheel_yaw_past_the_end_of_the_recording_follows_the_last_rate() -> None:
    wheels = [WheelSample(t / 50.0, 0.3 * t / 50.0, 0.0, 0.3) for t in range(51)]
    times = [wheel.t for wheel in wheels]
    assert axis_tool.wheel_yaw_at(wheels, times, 0.51) == pytest.approx(0.3 * 0.51)
    assert axis_tool.wheel_yaw_at(wheels, times, 1.05) == pytest.approx(0.3 * 1.05)
    assert axis_tool.wheel_yaw_at(wheels, times, -0.05) == pytest.approx(-0.3 * 0.05)
    assert axis_tool.wheel_yaw_at(wheels, times, 1.2) is None  # дальше 0,1 с от записи — не знаем


# ── Отношение курса и сторож ─────────────────────────────────────────────────


def test_yaw_ratio_suggests_wheel_separation(robot) -> None:
    # Робот повернул 0,9 от заказанного: колея в конфиге мала, нужна (колея конфига) / 0,9.
    poses, wheels = spin(AXIS, (0.0, 0.0), 0.0, 0.27, turns_seconds(1.25, 0.27), ratio=0.9)
    result = axis_tool.analyze(poses, wheels, robot)
    assert result["yaw_ratio"]["all"] == pytest.approx(0.9, abs=0.002)
    assert result["yaw_ratio"]["wheel_separation"] == pytest.approx(robot.wheel_separation)
    assert result["yaw_ratio"]["wheel_separation_suggested"] == pytest.approx(robot.wheel_separation / 0.9, abs=0.003)
    assert result["segments"][0]["yaw_ratio"] == pytest.approx(0.9, abs=0.002)


def test_spin_safety_matches_the_braking_review(robot) -> None:
    # Доска KEK 19:13Z: ось −0,146 → угол на 0,544 м, при 0,6 рад/с путь 0,124 м, успевает до ~0,50 рад/с.
    radius = axis_tool.corner_radius(robot.footprint, -0.146, 0.0)
    assert radius == pytest.approx(0.544, abs=0.001)
    assert axis_tool.stop_travel(radius, 0.6, 0.28, 3.0) == pytest.approx(0.124, abs=0.001)
    assert axis_tool.max_safe_rate(radius, 0.10, 0.28, 3.0) == pytest.approx(0.50, abs=0.01)
    assert axis_tool.stop_travel(radius, axis_tool.max_safe_rate(radius, 0.10, 0.28, 3.0), 0.28, 3.0) == (
        pytest.approx(0.10, abs=1e-9)
    )
    # Доска KEK 19:03Z: вокруг базы угол на 0,431 м, при 0,6 рад/с путь 0,098 м.
    base_radius = axis_tool.corner_radius(robot.footprint, 0.0, 0.0)
    assert base_radius == pytest.approx(0.431, abs=0.001)
    assert axis_tool.stop_travel(base_radius, 0.6, 0.28, 3.0) == pytest.approx(0.098, abs=0.001)


def test_analysis_reports_the_guard_margin_for_the_measured_axis(robot) -> None:
    poses, wheels = spin((-0.146, 0.0), (0.0, 0.0), 0.0, 0.3, turns_seconds(1.25, 0.3))
    safety = axis_tool.analyze(poses, wheels, robot)["spin_safety"]
    assert safety["corner_radius_m"] == pytest.approx(0.544, abs=0.001)
    assert safety["max_rate"] == pytest.approx(0.50, abs=0.01)
    assert safety["max_rate_about_base"] > safety["max_rate"]
    at = {row["rate"]: row for row in safety["at"]}
    assert set(at) == {0.3, 0.5, 0.6}
    assert at[0.6]["margin_m"] == pytest.approx(-0.024, abs=0.001)
    assert at[0.5]["margin_m"] > 0.0


# ── Конфиг ───────────────────────────────────────────────────────────────────


def test_robot_constants_come_from_the_main_config_and_fallbacks_match_it(robot) -> None:
    nav2 = yaml.safe_load((CONFIG_DIR / "nav2" / "nav2_params.yaml").read_text(encoding="utf-8"))
    footprint = json.loads(nav2["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])
    drive = yaml.safe_load((CONFIG_DIR / "controllers" / "controller_manager.yaml").read_text(encoding="utf-8"))[
        "diff_drive_controller"
    ]["ros__parameters"]
    separation = drive["wheel_separation"] * drive.get("wheel_separation_multiplier", 1.0)
    assert robot.notes == ()
    assert robot.rotation_center_x == nav2["local_costmap"]["local_costmap"]["ros__parameters"].get(
        "rotation_center_x"
    )
    assert robot.footprint == tuple(tuple(point) for point in footprint)
    assert robot.wheel_separation == pytest.approx(separation)
    assert robot.decel == pytest.approx(abs(drive["angular.z.max_deceleration"]))
    # Запасные значения (конфиг не прочитан) — те же, что в конфиге: иначе разбор вне робота врал бы молча.
    assert axis_tool.FALLBACK_FOOTPRINT == robot.footprint
    assert axis_tool.FALLBACK_WHEEL_SEPARATION == pytest.approx(robot.wheel_separation)
    assert axis_tool.FALLBACK_DECEL == pytest.approx(robot.decel)


def test_missing_config_falls_back_with_a_note(tmp_path) -> None:
    robot = axis_tool.load_robot(str(tmp_path))
    assert robot.footprint == axis_tool.FALLBACK_FOOTPRINT
    assert len(robot.notes) == 2
    poses, wheels = spin(AXIS, (0.0, 0.0), 0.0, 0.3, turns_seconds(1.25, 0.3))
    assert robot.notes[0] in axis_tool.analyze(poses, wheels, robot)["warnings"]


def test_configured_rotation_center_is_read_and_compared(tmp_path) -> None:
    # Ключ #6629 рядом с footprint: замер печатает и записанное, и намеренное значение.
    (tmp_path / "nav2").mkdir()
    (tmp_path / "controllers").mkdir()
    nav2 = yaml.safe_load((CONFIG_DIR / "nav2" / "nav2_params.yaml").read_text(encoding="utf-8"))
    nav2["local_costmap"]["local_costmap"]["ros__parameters"]["rotation_center_x"] = -0.146
    (tmp_path / "nav2" / "nav2_params.yaml").write_text(yaml.safe_dump(nav2), encoding="utf-8")
    controllers = (CONFIG_DIR / "controllers" / "controller_manager.yaml").read_text(encoding="utf-8")
    (tmp_path / "controllers" / "controller_manager.yaml").write_text(controllers, encoding="utf-8")
    robot = axis_tool.load_robot(str(tmp_path))
    assert robot.notes == ()
    assert robot.rotation_center_x == pytest.approx(-0.146)
    poses, wheels = spin((-0.02, 0.0), (0.0, 0.0), 0.0, 0.3, turns_seconds(1.25, 0.3))
    result = axis_tool.analyze(poses, wheels, robot)
    assert result["rotation_center_x"] == {"measured": -0.02, "config": -0.146}
    assert "в nav2_params rotation_center_x: -0.020 (сейчас -0.146)" in result["summary"]


def test_lateral_offset_of_the_axis_is_reported(robot) -> None:
    poses, wheels = spin((-0.146, 0.03), (0.0, 0.0), 0.0, 0.3, turns_seconds(1.25, 0.3))
    result = axis_tool.analyze(poses, wheels, robot)
    assert result["ok"]
    assert any("ось смещена вбок на +30 мм" in warning for warning in result["warnings"])


# ── Кручение ─────────────────────────────────────────────────────────────────


def test_spin_plan_turns_both_ways_by_icp_and_ends_with_stop() -> None:
    plan = axis_tool.SpinPlan(0.3, 1.0, [1, -1], 2.0, start=0.0)
    assert plan.command(0.0, 0.0) == 0.0
    assert plan.command(1.9, 0.0) == 0.0  # стоит, пока не выйдет settle
    assert plan.command(2.0, 0.0) == pytest.approx(0.3)
    assert plan.command(10.0, 3.0) == pytest.approx(0.3)  # 3 рад из 2π — крутит дальше
    assert plan.command(23.0, 2.0 * math.pi + 0.01) == 0.0  # оборот по ICP — стоит
    assert plan.command(25.1, 2.0 * math.pi) == pytest.approx(-0.3)
    assert plan.command(30.0, 2.0 * math.pi - 1.0) == pytest.approx(-0.3)
    assert plan.command(46.0, -0.02) == 0.0  # обратно на оборот — стоит
    assert plan.command(48.1, -0.02) is None
    assert plan.timed_out == []
    assert plan.turned == pytest.approx([2.0 * math.pi + 0.01, 2.0 * math.pi + 0.02])


def test_spin_plan_gives_up_by_deadline_when_the_robot_does_not_turn() -> None:
    plan = axis_tool.SpinPlan(0.5, 1.0, [1], 0.0, start=0.0)
    deadline = 2.0 * math.pi / 0.5 * axis_tool.SPIN_TIMEOUT_FACTOR + axis_tool.SPIN_TIMEOUT_EXTRA_S
    assert plan.command(0.0, None) == pytest.approx(0.5)  # поз ICP ещё нет — крутит, срок идёт
    assert plan.command(deadline - 0.1, 0.0) == pytest.approx(0.5)
    assert plan.command(deadline + 0.1, 0.0) is None
    assert plan.timed_out == [1]
    assert plan.total_s() == pytest.approx(deadline)


@pytest.mark.parametrize(
    "arguments",
    [
        ["measure", "--drive", "1.5"],
        ["measure", "--drive", "0.3", "--turns", "4"],
        ["measure", "--drive", "0.3", "--directions", "+x"],
        ["measure", "--drive", "0.3", "--settle", "-1"],
        ["measure", "--seconds", "0"],
        ["analyze", "x.json", "--spin-stop", "0"],
        ["analyze", "x.json", "--check-rates", "0.3,-1"],
    ],
)
def test_unsafe_or_broken_arguments_are_rejected_before_ros(arguments) -> None:
    with pytest.raises(SystemExit) as stop:
        axis_tool.main(arguments)
    assert stop.value.code == 2


# ── Запись и командная строка ────────────────────────────────────────────────


def test_saved_recording_is_analyzed_by_the_cli_without_ros(tmp_path) -> None:
    rng = random.Random(3)
    poses, wheels = spin(AXIS, (0.3, 0.2), 0.0, 0.5, turns_seconds(1.25, 0.5), noise=0.002, rng=rng)
    recording = tmp_path / "axis.json"
    axis_tool.save_recording(str(recording), poses, wheels, 2, {"odom_topic": "/odom"})
    loaded = axis_tool.load_recording(str(recording))
    assert loaded[0] == poses and loaded[1] == wheels and loaded[2] == 2
    completed = subprocess.run(
        [sys.executable, str(SCRIPT), "analyze", str(recording), "--config-dir", str(CONFIG_DIR)],
        capture_output=True,
        text=True,
        encoding="utf-8",
        check=False,
    )
    assert completed.returncode == 0, completed.stderr
    result = json.loads(completed.stdout)
    assert abs(result["axis"]["x_m"] - AXIS[0]) < 0.003
    assert result["samples"]["icp_lost"] == 2
    assert "ICP терялась: 2 пустых поз пропущено" in result["warnings"]
    assert result["summary"].startswith("ось разворота: -0.14")
    assert "в nav2_params rotation_center_x: -0.14" in result["summary"]
    assert result["rotation_center_x"]["measured"] == pytest.approx(AXIS[0], abs=0.003)


def test_foreign_file_is_not_taken_for_a_recording(tmp_path) -> None:
    other = tmp_path / "other.json"
    other.write_text(json.dumps({"poses": []}), encoding="utf-8")
    with pytest.raises(ValueError, match="не запись rotation_axis"):
        axis_tool.load_recording(str(other))
