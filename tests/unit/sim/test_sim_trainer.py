"""Сцена «робот-тренер»: люди собраны целиком, робот видит каждого от щиколоток до макушки, а угол — тот, что задан."""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from dataclasses import replace
from pathlib import Path

import pytest

from rob_box_sim import trainer

REPO = Path(__file__).resolve().parents[3]
SIM = REPO / "src" / "rob_box_sim"
PLUGIN = (SIM / "src" / "trainer.cpp").read_text(encoding="utf-8")
PARTS = ("head", "torso", "arm_l", "arm_r", "shin_l", "shin_r", "thigh_l", "thigh_r")


@pytest.fixture(scope="module")
def scene(tmp_path_factory):
    out = tmp_path_factory.mktemp("trainer") / "hall.sdf"
    trainer.build(SIM / "worlds" / "building.sdf", out)
    return out, ET.parse(out).getroot().find("world")


def test_everyone_is_in_the_picture_from_ankles_to_head():
    for one in trainer.TRAINEES:
        assert trainer.unseen(trainer.figure(one)) is None
    near = trainer.TRAINEES[0]
    assert "щиколотки" in trainer.unseen(_closer(trainer.figure(near), 3.4))


def _closer(figure, metres):
    x, y, course = trainer.ROBOT
    return replace(figure, x=x + metres * math.cos(course), y=y + metres * math.sin(course))


def test_people_stand_side_on_and_apart():
    figures = [trainer.figure(one) for one in trainer.TRAINEES]
    for f in figures:
        turn = math.degrees(f.yaw - trainer.ROBOT[2]) % 360
        assert 240 < turn < 280  # боком к камере, чуть вполоборота
    for one, two in zip(figures, figures[1:]):
        assert math.hypot(one.x - two.x, one.y - two.y) == pytest.approx(trainer.APART, abs=0.01)


def test_every_part_the_plugin_moves_is_in_the_world(scene):
    out, world = scene
    names = {model.get("name") for model in world.iter("model")}
    for one in trainer.TRAINEES:
        assert {one.name, *(f"{one.name}_{part}" for part in PARTS)} <= names
        feet = world.find(f"model[@name='{one.name}']/link/visual[@name='feet']")
        assert feet is not None  # ботинки стоят, голень наклоняется
    for uri in world.iter("uri"):
        if "trainee" in uri.text:
            assert (out.parent / uri.text).exists(), uri.text
    moved = set(re.findall(r'parts\[(?:std::string\()?"(\w+)"', PLUGIN))
    assert moved == {"shin", "thigh", "arm", "torso", "head"}


def test_the_plugin_gets_the_form_of_each(scene):
    _, world = scene
    plugin = world.find("plugin[@name='rob_box::Trainer']")
    assert plugin.get("filename") == "librob_box_trainer.so"
    rows = {row.get("name"): [float(value) for value in row.text.split()] for row in plugin.findall("trainee")}
    for one in trainer.TRAINEES:
        assert rows[one.name][-3:] == [one.shin, one.thigh, one.lean]
    good, shallow, bent = (rows[one.name] for one in trainer.TRAINEES)
    assert shallow[-2] < math.radians(60) < good[-2] and bent[-1] > math.radians(60) > good[-1]


def test_the_boss_exercises_and_others_watch(scene):
    _, world = scene
    people = {model.get("name") for model in world.iter("model") if model.get("name").startswith("person_")}
    assert people == set(trainer.KEEP)


def test_camera_writes_frames_only_when_asked():
    xacro = (REPO / "src" / "rob_box_description" / "urdf" / "rob_box.xacro").read_text(encoding="utf-8")
    sensor = xacro[xacro.index('<sensor name="oak_rgb_sensor"') :]
    sensor = sensor[: sensor.index("</sensor>")]
    save = sensor[sensor.index("<xacro:if") : sensor.index("</xacro:if>")]
    assert "$(optenv SIM_CAMERA_SAVE_DIR none)' != 'none'" in save and '<save enabled="true">' in save
