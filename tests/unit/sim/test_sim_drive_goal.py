"""Цель ``drive`` стенда nav_bench: команда, как со стика джойстика, мимо Nav2 (#6972). ROS не нужен.

Стенд держит команду, а остановить робота может только сторож близости. Поэтому проверено, что стик не «отпускают»:
команда на входе twist_mux живёт недолго, и пауза длиннее её срока выглядела бы на записи как стоп сторожа.
"""

from __future__ import annotations

import math
import sys
import types
from pathlib import Path

import pytest
import yaml

from rob_box_sim import nav_bench

REPO = Path(__file__).resolve().parents[3]
TWIST_MUX = REPO / "docker" / "main" / "config" / "twist_mux" / "twist_mux.yaml"


class _Twist:
    def __init__(self):
        self.linear = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)


class _Bench:
    """Навигатор и запись стенда на одних часах: их двигает только ``spin_once``."""

    def __init__(self, truth=(0.0, 0.0, 0.0)):
        self.clock = 100.0
        self.last_truth = truth
        self.rec = None
        self.sent = []  # (время, тема, вперёд, поворот)
        self.sticks = []
        self.records = []

    def now(self):
        return self.clock

    def spin_once(self, _node, timeout_sec):
        self.clock += timeout_sec
        self.records.append(self.rec)

    def create_publisher(self, _kind, topic, _depth):
        def publish(command):
            self.sent.append((self.clock, topic, command.linear.x, command.angular.z))

        self.sticks.append(types.SimpleNamespace(publish=publish))
        return self.sticks[-1]

    def destroy_publisher(self, stick):
        self.sticks.remove(stick)


@pytest.fixture
def drive(monkeypatch):
    """Прогнать цель ``drive`` и вернуть стенд с записью."""

    def run(speed, seconds, truth=(0.0, 0.0, 0.0)):
        bench = _Bench(truth)
        for name in ("rclpy", "geometry_msgs", "geometry_msgs.msg"):
            monkeypatch.setitem(sys.modules, name, types.ModuleType(name))
        sys.modules["rclpy"].spin_once = bench.spin_once
        sys.modules["geometry_msgs.msg"].Twist = _Twist
        monkeypatch.setattr(nav_bench, "time", types.SimpleNamespace(monotonic=bench.now))
        return bench, nav_bench.run_drive(bench, bench, "stick", speed, seconds)

    return run


def test_stick_is_held_the_whole_time_and_then_released(drive):
    mux = yaml.safe_load(TWIST_MUX.read_text(encoding="utf-8"))["twist_mux"]["ros__parameters"]
    joystick = mux["topics"]["joystick"]
    bench, rec = drive(-0.3, 10.0)

    times = [moment for moment, *_ in bench.sent]
    held, released = bench.sent[:-1], bench.sent[-1]
    assert {topic for _, topic, _, _ in bench.sent} == {joystick["topic"]}
    assert {(ahead, turn) for _, _, ahead, turn in held} == {(-0.3, 0.0)}
    assert released[2:] == (0.0, 0.0)
    assert times[0] == rec.t_start and times[-1] >= rec.t_start + 10.0
    pauses = [late - early for early, late in zip(times, times[1:])]
    assert max(pauses) < joystick["timeout"] / 2, "вход twist_mux не должен успеть протухнуть"
    assert len(held) <= 10.0 / nav_bench.DRIVE_PERIOD_S + 1, "чаще, чем шлёт пульт, незачем"
    assert bench.sticks == [], "издатель стика закрыт"


def test_everything_the_robot_does_under_the_stick_is_recorded(drive):
    bench, rec = drive(-0.3, 2.0)
    assert set(map(id, bench.records)) == {id(rec)}, "запись открыта и под командой, и пока робот тормозит"
    assert bench.rec is None, "после цели запись закрыта"
    assert rec.t_end - rec.t_start >= 2.0 + 1.0, "секунда на остановку после отпущенного стика"
    assert rec.wall_s == pytest.approx(rec.t_end - rec.t_start)
    assert (rec.name, rec.status) == ("stick", "SUCCEEDED")


@pytest.mark.parametrize(
    ("truth", "goal"),
    [((1.0, 2.0, math.pi / 2), (1.0, 1.0, math.pi / 2)), (None, (-1.0, 0.0, 0.0))],
)
def test_goal_is_where_the_stick_alone_would_take_the_robot(drive, truth, goal):
    _, rec = drive(-0.2, 5.0, truth)
    assert (rec.goal.x, rec.goal.y, rec.goal.yaw) == pytest.approx(goal)
