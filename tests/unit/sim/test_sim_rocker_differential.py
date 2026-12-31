"""Балка-дифференциал подвески (SIM_ROCKER): момент, устойчивость на шаге мира, имена суставов. Без Gazebo.

Что коромысла стоят на своих местах в URDF, проверяет src/rob_box_description/test/test_xacro_sim_arg.py.
"""

from __future__ import annotations

import math
import re
import sys
import types
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]

from rob_box_sim import rocker_differential as beam  # noqa: E402  путь ставит conftest.py

STEP = 0.001  # max_step_size миров сима
ROCKER_INERTIA = 0.12  # коромысло с двумя колёсами вокруг своей оси, кг·м²
BODY_INERTIA = 0.64  # корпус вокруг той же оси


def _settle(left, right, body_torque=0.0, steps=1000):
    """Корпус на двух коромыслах в воздухе: углы коромысел к корпусу после steps шагов и наибольшая сумма по пути."""
    angles, rates = [left, right], [0.0, 0.0]
    worst = abs(left + right)
    for _ in range(steps):
        torque = beam.differential_torque(*angles, *rates)
        body = (body_torque - 2 * torque) / BODY_INERTIA
        for index in range(2):
            rates[index] += (torque / ROCKER_INERTIA - body) * STEP
            angles[index] += rates[index] * STEP
        worst = max(worst, abs(sum(angles)))
    return angles, worst


def test_beam_pulls_the_sum_of_the_angles_to_zero():
    assert beam.differential_torque(0.05, 0.05, 0.0, 0.0) < 0 < beam.differential_torque(-0.05, -0.05, 0.0, 0.0)
    # одно вверх, другое вниз на столько же - балка свободна
    assert beam.differential_torque(0.05, -0.05, 1.0, -1.0) == 0.0


def test_beam_is_stable_on_the_step_of_the_world():
    angles, worst = _settle(0.05, 0.03)
    assert worst == pytest.approx(0.08)  # сумма не раскачивается
    assert abs(sum(angles)) < 1e-4
    assert angles[0] - angles[1] == pytest.approx(0.02)  # разность углов балка не трогает


def test_standing_robot_keeps_its_hull_level():
    """Коромысла стоят, центр масс корпуса в 2,5 см позади оси (3,6 Н·м): без балки корпус лёг бы на упор."""
    pitch, rate = 0.0, 0.0
    for _ in range(1000):
        torque = beam.differential_torque(-pitch, -pitch, -rate, -rate)
        rate += (-3.6 - 2 * torque) / BODY_INERTIA * STEP
        pitch += rate * STEP
    assert -0.02 < math.degrees(pitch) < 0.0


def test_torque_has_a_limit():
    assert beam.differential_torque(1.0, 1.0, 0.0, 0.0) == -beam.MAX_TORQUE
    assert beam.differential_torque(-1.0, -1.0, 0.0, 0.0) == beam.MAX_TORQUE


class _Joint:
    """Сустав Gazebo: знает своё имя, угол и скорость, помнит заданный момент."""

    states: dict = {}

    def __init__(self, name):
        self.name = name
        self.force = None

    def valid(self, ecm):
        return self.name in self.states

    def enable_position_check(self, ecm, on):
        pass

    enable_velocity_check = enable_position_check

    def position(self, ecm):
        return [self.states[self.name][0]]

    def velocity(self, ecm):
        return [self.states[self.name][1]]

    def set_force(self, ecm, forces):
        self.force = forces


@pytest.fixture
def gazebo(monkeypatch):
    fake = types.ModuleType("gz.sim")
    fake.Joint = _Joint
    fake.Model = lambda entity: types.SimpleNamespace(joint_by_name=lambda ecm, name: name)
    monkeypatch.setitem(sys.modules, "gz", types.ModuleType("gz"))
    monkeypatch.setitem(sys.modules, "gz.sim", fake)
    monkeypatch.setattr(_Joint, "states", {"a_joint": (0.02, 0.0), "b_joint": (0.01, 0.0)})
    names = {"left_joint": "a_joint", "right_joint": "b_joint"}
    sdf = types.SimpleNamespace(has_element=lambda key: key in names, get_string=lambda key: names[key])
    return sdf


def test_plugin_takes_the_joints_named_in_the_urdf(gazebo):
    system = beam.get_system()
    system.configure(1, gazebo, None, None)
    system.pre_update(types.SimpleNamespace(paused=False), None)
    wanted = beam.differential_torque(0.02, 0.01, 0.0, 0.0)
    assert [joint.name for joint in system._joints] == ["a_joint", "b_joint"]
    assert [joint.force for joint in system._joints] == [[wanted], [wanted]]


def test_plugin_does_not_run_silently_without_its_joints(gazebo, monkeypatch):
    """Молча не найти суставы - значит положить корпус на упор и выдать это за проезд."""
    monkeypatch.setattr(_Joint, "states", {"a_joint": (0.0, 0.0)})
    system = beam.get_system()
    system.configure(1, gazebo, None, None)
    with pytest.raises(RuntimeError, match="b_joint"):
        system.pre_update(types.SimpleNamespace(paused=False), None)


def test_suspension_is_off_unless_asked():
    compose = (REPO / "docker/sim/compose.yaml").read_text(encoding="utf-8").replace("!override", "")
    environment = yaml.safe_load(compose)
    assert environment["x-sim-env"]["SIM_ROCKER"] == "${SIM_ROCKER:-false}"
    xacro = (REPO / "src/rob_box_description/urdf/rob_box.xacro").read_text(encoding="utf-8")
    assert re.search(r"\$\(optenv SIM_ROCKER ([^)]+)\)", xacro).group(1) == "false"
