"""Числа стенда слежения (#6080): отставание, «догнал», стопы сторожа, путь торможения, таблицы."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "src" / "rob_box_sim"))

from rob_box_sim import follow_metrics as fm  # noqa: E402
from rob_box_sim.geometry2d import ROBOT_FOOTPRINT, Box, Pose2D  # noqa: E402
from rob_box_sim.walking_person import PERSON_RADIUS_M, Walk  # noqa: E402

AT_START = Pose2D(0.0, 0.0)


def _samples(robot_x, person_x, seconds, step=0.05):
    """Робот и человек на оси x: где они в момент t."""
    times = [index * step for index in range(round(seconds / step) + 1)]
    return [fm.Sample(t, Pose2D(robot_x(t), 0.0), (person_x(t), 0.0)) for t in times]


def test_robot_pose_is_taken_at_the_time_of_the_person():
    truth = [(0.0, 0.0, 0.0, 3.1), (0.1, 1.0, 0.0, -3.1)]
    (sample,) = fm.pair(truth, [(-0.1, 5.0, 0.0), (0.05, 5.0, 0.0), (0.2, 5.0, 0.0)])
    assert (sample.robot.x, abs(sample.robot.yaw)) == pytest.approx((0.5, 3.14159), abs=1e-3)  # через ±180°
    assert fm.gap(sample) == pytest.approx(5.0 - 0.5 - PERSON_RADIUS_M)


@pytest.mark.parametrize(
    ("person", "expected"),
    [
        ((1.0, 0.0), 1.0 - ROBOT_FOOTPRINT.x_max - PERSON_RADIUS_M),
        ((0.0, -1.0), 1.0 + ROBOT_FOOTPRINT.y_min - PERSON_RADIUS_M),
        ((0.4, 0.0), 0.4 - ROBOT_FOOTPRINT.x_max - PERSON_RADIUS_M),  # задет: меньше нуля
    ],
)
def test_clearance_is_from_the_body_to_the_person(person, expected):
    assert fm.person_clearance(AT_START, person) == pytest.approx(expected)
    turned = Pose2D(2.0, 1.0, 1.5708)  # вместе с роботом повёрнут и человек
    place = turned.compose(Pose2D(*person))
    assert fm.person_clearance(turned, (place.x, place.y)) == pytest.approx(expected, abs=1e-4)


def test_zeros_of_the_guard_make_stops():
    assert fm.stops_of([]) == []
    assert fm.stops_of([1.0, 1.05, 1.1, 4.0, 4.05]) == [(1.0, 1.1), (4.0, 4.05)]


def test_caught_up_means_standing_near_the_person():
    # Доехал к 10-й секунде и встал в 1.4 м от центра человека.
    arrived = _samples(lambda t: min(t, 10.0) * 0.36, lambda t: 5.0, 20.0)
    assert fm.caught_up(arrived, since=0.0) == pytest.approx(10.0, abs=0.1)
    assert fm.caught_up(arrived, since=15.0) == pytest.approx(15.0, abs=0.06)
    assert fm.caught_up(arrived[: round(11.0 / 0.05)], since=0.0) is None  # простоял меньше STILL_S
    far = _samples(lambda t: min(t, 10.0) * 0.3, lambda t: 5.0, 20.0)  # встал в 2 м
    assert fm.caught_up(far, since=0.0) is None


def test_braking_is_the_path_from_the_zero_of_the_guard():
    def place(t):  # 0.4 м/с, через 0.1 с после нуля сторожа (t=2) - торможение 1 м/с²
        after = min(max(0.0, t - 2.1), 0.4)
        return 0.4 * min(t, 2.1) + 0.4 * after - after**2 / 2

    truth = [(index * 0.02, place(index * 0.02), 0.0, 0.0) for index in range(200)]
    measured = fm.braking(truth, 2.0)
    assert measured["speed_mps"] == pytest.approx(0.4, abs=0.005)
    assert measured["path_m"] == pytest.approx(0.04 + 0.08, abs=0.004)
    assert measured["time_s"] == pytest.approx(0.5, abs=0.07)
    rolling = [(t, 0.4 * t, 0.0, 0.0) for t, *_ in truth]
    assert fm.braking(rolling, 2.0) is None


def test_run_numbers_of_a_robot_slower_than_the_person():
    """Стенд 17.12.2026: человек 0.25 м/с, робот 0.15 - отставание растёт на 0.1 м каждую секунду."""
    walk = Walk(((1.5, 0.0), (9.0, 0.0)), 0.25, 3.0)
    samples = _samples(lambda t: 0.15 * max(0.0, t - 3.0), lambda t: walk.at(t)[0][0], walk.end)
    wall = Box("wall", 0.0, 1.0, 20.0, 0.1, 1.0)
    numbers = fm.run_metrics(samples, walk, [wall], zeros=[5.0, 5.1, 5.2, 99.0])
    assert numbers["gap_start_m"] == pytest.approx(1.3)
    assert numbers["gap_end_m"] == numbers["gap_max_m"] == pytest.approx(1.3 + 0.1 * 30.0, abs=0.02)
    assert numbers["robot_mean_mps"] == pytest.approx(0.15, abs=0.002)
    assert numbers["catch_up_s"] is None
    assert numbers["wall_clearance_m"] == pytest.approx(1.0 - 0.05 - ROBOT_FOOTPRINT.y_max, abs=1e-3)
    assert (numbers["guard_stops"], numbers["guard_stop_s"]) == (1, 0.2)  # 99-я секунда - уже не этот прогон
    with pytest.raises(ValueError, match="не пошёл"):
        fm.run_metrics(samples[:10], walk, [wall], zeros=[])


def _run(robot, gap_end, outcome="caught_up", caught=10.0) -> dict:
    row = {key: 1.0 for key, _ in fm.RUN_COLUMNS}
    row.update(gap_end_m=gap_end, catch_up_s=caught, outcome=outcome, scene="doors", robot_mps=robot, person_mps=0.25)
    return row


def test_report_gathers_repeats_into_one_row(tmp_path):
    rows = {"a": _run(0.15, 4.6, "lost", None), "b": _run(0.25, 1.9), "c": _run(0.25, 1.5), "d": _run(0.25, 1.6)}
    rows["c"]["camera"] = "exact"  # у прогонов b и d, снятых раньше, камера не названа - она та же
    rows["e"] = {**_run(0.25, 2.5), "camera": "noisy"}
    for name, row in rows.items():
        (tmp_path / name).mkdir()
        (tmp_path / name / "run.json").write_text(json.dumps(row), encoding="utf-8")
    stops = [{"command_mps": 0.4, **{key: value for key, _ in fm.BRAKE_COLUMNS}} for value in (0.1, 0.2)]
    (tmp_path / "brake").mkdir()
    (tmp_path / "brake" / "brake.json").write_text(json.dumps(stops), encoding="utf-8")
    cells = [[cell.strip() for cell in line.split("|")[1:-1]] for line in fm.report(tmp_path).splitlines() if line]
    assert cells[2][:8] == ["doors", "0.15", "0.25", "exact", "1", "потерял 1", "4.6", "1"]
    assert cells[2][8] == "-"
    assert cells[3][:9] == ["doors", "0.25", "0.25", "exact", "3", "догнал 3", "1.6 (1.5…1.9)", "1", "10"]
    assert cells[4][:7] == ["doors", "0.25", "0.25", "noisy", "1", "догнал 1", "2.5"]
    assert cells[-1] == ["0.4", "2"] + ["0.15 (0.1…0.2)"] * len(fm.BRAKE_COLUMNS)
    assert "нет" in fm.report(tmp_path / "brake")
