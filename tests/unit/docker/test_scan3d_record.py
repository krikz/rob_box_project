"""Взвод 3D-съёмки (docker/vision/scripts/oak-d/scan3d_record.py, #5311): когда пишется запись — без ROS.

Запись идёт кусками: неподвижный кадр сразу после взвода, дальше по куску на каждое движение. Движение видно по
колёсам (команда) или по ICP — так ловится и робот, которого везут руками. Кусок кончается после покоя.
"""

from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location(
    "scan3d_record", REPO_ROOT / "docker" / "vision" / "scripts" / "oak-d" / "scan3d_record.py"
)
rec = importlib.util.module_from_spec(SPEC)
sys.modules["scan3d_record"] = rec
SPEC.loader.exec_module(rec)


class Log:
    def __init__(self) -> None:
        self.events: list[str] = []

    def start(self, segment: int) -> None:
        self.events.append(f"start {segment}")

    def stop(self, segment: int) -> None:
        self.events.append(f"stop {segment}")


def armed(static: float = 4.0, idle_end: float = 8.0):
    log = Log()
    gate = rec.MotionGate(idle_end=idle_end)
    return gate, rec.Armed(gate, log.start, log.stop, static_seconds=static), log


def run_until(machine, start: float, end: float, step: float = 0.1, feed=None) -> None:
    now = start
    while now <= end + 1e-9:
        if feed:
            feed(now)
        machine.step(now)
        now = round(now + step, 6)


def test_static_frame_then_nothing_while_standing():
    gate, machine, log = armed()
    machine.begin(0.0)
    run_until(machine, 0.0, 60.0, feed=lambda t: gate.wheel(t, 0.0, 0.0))
    assert log.events == ["start 0", "stop 0"]
    assert not machine.recording


def test_turn_of_the_wheels_opens_a_segment_and_rest_closes_it():
    gate, machine, log = armed(idle_end=8.0)
    machine.begin(0.0)
    run_until(machine, 0.0, 10.0)
    run_until(machine, 10.0, 30.0, feed=lambda t: gate.wheel(t, 0.0, 0.3))
    assert log.events == ["start 0", "stop 0", "start 1"]
    run_until(machine, 30.0, 37.9, feed=lambda t: gate.wheel(t, 0.0, 0.0))
    assert machine.recording, "покой короче idle_end кусок не закрывает"
    run_until(machine, 38.0, 40.0, feed=lambda t: gate.wheel(t, 0.0, 0.0))
    assert log.events[-1] == "stop 1" and not machine.recording


def test_motion_during_the_static_frame_continues_the_same_segment():
    gate, machine, log = armed()
    machine.begin(0.0)
    run_until(machine, 0.0, 20.0, feed=lambda t: gate.wheel(t, 0.1, 0.0) if t > 1.0 else None)
    assert log.events == ["start 0"]


def test_robot_pushed_by_hand_is_seen_by_icp():
    """Колёса стоят (команды нет), а ICP видит поворот — это тоже съёмка."""
    gate, machine, log = armed()
    machine.begin(0.0)
    run_until(machine, 0.0, 10.0, feed=lambda t: gate.icp(t, 0.0, 0.0, 0.0))
    run_until(machine, 10.0, 14.0, feed=lambda t: gate.icp(t, 0.0, 0.0, math.radians(10.0 * (t - 10.0))))
    assert log.events == ["start 0", "stop 0", "start 1"]
    assert gate.reason.startswith("ICP")


@pytest.mark.parametrize(
    ("dx", "dyaw_deg", "moving"),
    [(0.0, 0.0, False), (0.01, 1.0, False), (0.05, 0.0, True), (0.0, 5.0, True)],
    ids=["покой", "дрожь ICP", "сдвиг 5 см", "поворот 5°"],
)
def test_icp_jitter_is_not_motion(dx, dyaw_deg, moving):
    gate = rec.MotionGate()
    for index in range(16):
        t = index * 0.1
        share = index / 15
        gate.icp(t, dx * share, 0.0, math.radians(dyaw_deg) * share)
    assert gate.moving(1.5) is moving


def test_small_wheel_command_below_threshold_is_rest():
    gate = rec.MotionGate()
    gate.wheel(0.0, 0.005, 0.02)
    assert not gate.moving(0.0)
    gate.wheel(0.1, 0.02, 0.0)
    assert gate.moving(0.1)


def test_close_stops_an_open_segment_once():
    gate, machine, log = armed()
    machine.begin(0.0)
    machine.close()
    machine.close()
    assert log.events == ["start 0", "stop 0"]


def test_record_topics_hold_what_the_cloud_builder_reads():
    spec = importlib.util.spec_from_file_location(
        "scan3d_build_cloud_topics", REPO_ROOT / "scripts" / "scan3d" / "build_cloud.py"
    )
    builder = importlib.util.module_from_spec(spec)
    sys.modules["scan3d_build_cloud_topics"] = builder  # dataclasses ищут модуль в sys.modules
    spec.loader.exec_module(builder)
    needed = {
        builder.DEPTH_TOPICS[0],
        builder.COLOR_TOPIC,
        builder.DEPTH_INFO,
        builder.COLOR_INFO,
        "/tf_static",
        "/odom",
        "/scan",
    }
    assert needed <= set(rec.TOPICS)
