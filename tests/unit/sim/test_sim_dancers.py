"""Сцена «робот-хореограф»: танцоры собраны целиком, робот видит каждого, танец у всех один, а ошибки — свои."""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from rob_box_sim import dancers, trainer

SIM = Path(__file__).resolve().parents[3] / "src" / "rob_box_sim"
PLUGIN = (SIM / "src" / "dancers.cpp").read_text(encoding="utf-8")
PAIRS = ("upper", "fore", "thigh", "shin", "foot")
PARTS = {"head", "torso", "shade", *(f"{part}_{side}" for part in PAIRS for side in "lr")}


@pytest.fixture(scope="module")
def scene(tmp_path_factory):
    out = tmp_path_factory.mktemp("dancers") / "hall.sdf"
    dancers.build(SIM / "worlds" / "building.sdf", out)
    return out, ET.parse(out).getroot().find("world")


def test_everyone_is_in_the_picture_and_faces_the_robot():
    x, y, _ = dancers.ROBOT
    for one in dancers.DANCERS:
        f = dancers.figure(one)
        assert trainer.unseen(f) is None
        turned = math.remainder(f.yaw - math.atan2(y - f.y, x - f.x), math.tau)
        assert abs(math.degrees(turned)) < 15  # лицом к роботу: иначе левую руку не отличить от правой


def test_nobody_touches_a_neighbour():
    """Рука в сторону — 0,85 м от середины тела. Кисти соседей расходятся, потому что стоят они клином."""
    spots = [dancers.figure(one) for one in dancers.DANCERS]
    for number, one in enumerate(spots):
        for other in spots[number + 1 :]:
            assert math.hypot(one.x - other.x, one.y - other.y) > 1.5


def test_every_part_the_plugin_moves_is_in_the_world(scene):
    out, world = scene
    names = {model.get("name") for model in world.iter("model")}
    for one in dancers.DANCERS:
        assert {one.name, *(f"{one.name}_{part}" for part in PARTS)} <= names
    for uri in world.iter("uri"):
        if "dancer" in uri.text:
            assert (out.parent / uri.text).exists(), uri.text
    moved = set(re.findall(r'parts\["(\w+)"(\+end)?\]', PLUGIN))
    assert {name for name, _ in moved} == {"head", "torso", "shade", *PAIRS}


def test_the_plugin_gets_the_whole_dance(scene):
    _, world = scene
    plugin = world.find("plugin[@name='rob_box::Dancers']")
    assert plugin.get("filename") == "librob_box_dancers.so"
    assert float(plugin.findtext("beat")) == pytest.approx(60 / dancers.TEMPO, abs=1e-5)
    rows = [[float(value) for value in row.text.split()] for row in plugin.findall("step")]
    assert len(rows) == len(dancers.DANCE) == 16
    numbers = re.search(r"enum \{([^}]+)\}", PLUGIN).group(1).replace(" ", "").split(",")
    assert {len(row) for row in rows} == {numbers.index("LeftLift")}
    first = dict(zip(numbers, rows[0]))
    assert (first["RightUpper"], first["LeftFore"]) == (dancers.DANCE[0].right[0], dancers.DANCE[0].left[1])
    assert first["RightFoot"] == -0.28 and first["LeftFoot"] == 0.0


def test_the_dance_tells_left_from_right():
    """Перепутать руки должно быть заметно: хотя бы на трети долей левая и правая заняты разным."""
    apart = [max(abs(left - right) for left, right in zip(step.left, step.right)) for step in dancers.DANCE]
    assert sum(degrees > 45 for degrees in apart) >= len(dancers.DANCE) / 3


def test_everyone_has_their_own_trouble(scene):
    _, world = scene
    rows = {
        row.get("name"): [float(value) for value in row.text.split()][-3:]
        for row in world.findall("plugin[@name='rob_box::Dancers']/dancer")
    }
    assert rows == {one.name: [one.late, float(one.other), one.reach] for one in dancers.DANCERS}
    right = [0.0, 0.0, 1.0]
    assert rows["dancer_1"] == right  # с неё робот снимает образец
    assert sorted(map(tuple, rows.values())).count(tuple(right)) == 2 and len(set(map(tuple, rows.values()))) == 4
    people = {model.get("name") for model in world.iter("model") if model.get("name").startswith("person_")}
    assert people == set(dancers.KEEP)
