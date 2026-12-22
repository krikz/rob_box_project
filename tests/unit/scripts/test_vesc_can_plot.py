"""scripts/diagnostics/vesc_can_plot.py — разбор журнала CAN VESC в скорость и ток по колёсам (#4283).

Кадры собираются здесь по формату прошивки VESC (big-endian, масштабы статусов 1/4/5 и SET_DUTY), а не
берутся из модуля: если разбор в модуле поедет, тест это заметит. Колёса и передача — из настоящего xacro.
"""

from __future__ import annotations

import gzip
import importlib.util
import math
import struct
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
TOOL = REPO / "scripts" / "diagnostics" / "vesc_can_plot.py"


@pytest.fixture(scope="module")
def tool():
    spec = importlib.util.spec_from_file_location("vesc_can_plot_under_test", TOOL)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    yield module
    sys.modules.pop(spec.name, None)


def frame(stamp: float, packet: int, can_id: int, payload: bytes) -> str:
    return f"({stamp:.6f}) can0 {(packet << 8) | can_id:08X}#{payload.hex().upper()}"


def status1(stamp, can_id, erpm, current_a, duty):
    return frame(stamp, 9, can_id, struct.pack(">ihh", erpm, round(current_a * 10), round(duty * 1000)))


def status4(stamp, can_id, temp_fet, temp_motor, current_in):
    payload = struct.pack(">hhhh", round(temp_fet * 10), round(temp_motor * 10), round(current_in * 10), 0)
    return frame(stamp, 16, can_id, payload)


def set_duty(stamp, can_id, duty):
    return frame(stamp, 0, can_id, struct.pack(">i", round(duty * 100000)))


def test_drive_comes_from_the_driver_xacro(tool):
    drive = tool.load_drive()

    assert {wheel.joint: wheel.can_id for wheel in drive.wheels} == {
        "left_front_wheel_joint": 49,
        "right_front_wheel_joint": 94,
        "left_rear_wheel_joint": 81,
        "right_rear_wheel_joint": 124,
    }
    assert all(wheel.poles == 30 for wheel in drive.wheels)
    assert drive.gear_ratio == pytest.approx(2.87742)
    assert drive.wheel_radius == pytest.approx(0.1143)


def test_speed_from_erpm_matches_the_driver_formula(tool):
    drive = tool.load_drive()
    wheel = drive.wheels[0]
    erpm = 3000

    expected = erpm / 15 / 60 / 2.87742 * 2 * math.pi * 0.1143
    assert drive.speed(wheel, erpm) == pytest.approx(expected)
    assert drive.speed(wheel, -erpm) == pytest.approx(-expected)


def test_status_frames_decode_with_vesc_scales(tool):
    parsed = tool.parse_line(status1(1797865600.5, 81, -1234, -2.5, -0.121))
    assert parsed[:3] == (pytest.approx(1797865600.5), 81, 9)
    assert tool.decode(parsed[2], parsed[3]) == (-1234, pytest.approx(-2.5), pytest.approx(-0.121))

    parsed = tool.parse_line(status4(1.0, 49, 27.8, -72.1, 0.3))
    assert tool.decode(parsed[2], parsed[3]) == (pytest.approx(27.8), pytest.approx(-72.1), pytest.approx(0.3))

    parsed = tool.parse_line(frame(1.0, 27, 94, struct.pack(">ihh", 123456, 411, 0)))
    assert tool.decode(parsed[2], parsed[3]) == (pytest.approx(41.1),)

    parsed = tool.parse_line(set_duty(1.0, 124, 0.0855))
    assert tool.decode(parsed[2], parsed[3]) == (pytest.approx(0.0855),)


def test_garbage_and_foreign_frames_are_skipped(tool):
    lines = [
        "",
        "not a candump line",
        "(1.000000) can0 00000931#ABC",  # нечётное число цифр
        frame(1.0, 9, 77, struct.pack(">ihh", 1, 1, 1)),  # чужой VESC
        frame(1.0, 14, 49, bytes(8)),  # статус 2 здесь не нужен
        frame(1.0, 9, 49, bytes(4)),  # короткий статус 1
    ]
    series = tool.read_log(lines, [49])

    assert series[49].status1 == []
    assert series[49].commands == []


def test_step_table_groups_by_command_and_drops_the_spin_up(tool):
    drive = tool.load_drive()
    lines = [set_duty(0.0, 81, 0.0)]
    lines += [status1(0.1 * index, 81, 0, 0.0, 0.0) for index in range(10)]
    lines += [set_duty(1.0, 81, 0.086)]
    # разгон 1,0–1,4 с: большой ток, его в таблице быть не должно
    lines += [status1(1.0 + 0.1 * index, 81, 900, 5.0, 0.085) for index in range(5)]
    lines += [status1(1.5 + 0.1 * index, 81, 1500, 1.2, 0.085) for index in range(10)]
    lines += [status4(1.5 + 0.1 * index, 81, 30.0, -72.0, 0.1) for index in range(10)]
    lines += [set_duty(2.5, 81, -0.086)]
    lines += [status1(3.0 + 0.1 * index, 81, -1500, 1.1, -0.085) for index in range(10)]

    rows = tool.step_table(tool.read_log(lines, [81]), drive, settle=0.5)
    by_duty = {row["command_duty"]: row for row in rows}

    assert sorted(by_duty) == [pytest.approx(-0.086), pytest.approx(0.0), pytest.approx(0.086)]
    forward = by_duty[0.086]
    assert forward["samples"] == 10
    assert forward["current_a"] == pytest.approx(1.2)
    assert forward["current_peak_a"] == pytest.approx(1.2)
    assert forward["current_in_a"] == pytest.approx(0.1)
    assert forward["speed_mps"] == pytest.approx(drive.speed(drive.by_can_id()[81], 1500))
    backward = by_duty[-0.086]
    assert backward["speed_mps"] < 0
    assert backward["current_a"] == pytest.approx(1.1)


def test_main_reads_gzip_and_writes_csv(tool, tmp_path, capsys):
    log = tmp_path / "can.log.gz"
    lines = [set_duty(0.0, 49, 0.062)] + [status1(0.6 + 0.1 * index, 49, 1100, 0.2, 0.061) for index in range(5)]
    with gzip.open(log, "wt", encoding="utf-8") as handle:
        handle.write("\n".join(lines) + "\n")
    table = tmp_path / "steps.csv"

    assert tool.main([str(log), "--csv", str(table)]) == 0

    printed = capsys.readouterr().out
    assert "left_front_wheel_joint" in printed
    rows = table.read_text(encoding="utf-8").splitlines()
    assert rows[0].startswith("command_duty,joint,can_id,samples,speed_mps")
    assert rows[1].startswith("0.062,left_front_wheel_joint,49,5,")
    assert rows[1].endswith(",")  # статуса 4 в журнале нет — ток от батареи пустой, не nan


def test_active_span_ignores_idle_head_and_tail(tool):
    lines = [status1(float(second), 49, 0, 0.0, 0.0) for second in range(10)]
    lines += [set_duty(4.0, 49, 0.062), status1(4.5, 49, 900, 0.3, 0.061), set_duty(6.0, 49, 0.0)]

    assert tool._active_span(tool.read_log(lines, [49])) == (pytest.approx(4.0), pytest.approx(4.5))
    assert tool._active_span(tool.read_log(lines[:10], [49])) is None
