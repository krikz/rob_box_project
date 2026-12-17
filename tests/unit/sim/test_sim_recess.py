"""Перемена. Проверяем мир, который загрузит Fortress, и реальный планировщик без ROS."""

import json
import math
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from rob_box_sim import building_floor as bf
from rob_box_sim import stage_people as sp

SIM = Path(__file__).resolve().parents[3] / "src" / "rob_box_sim"
WORLD = SIM / "worlds" / "building.sdf"


def test_recess_keeps_cast_and_replaces_exactly_five_seated_students(tmp_path):
    out = tmp_path / "recess.sdf"
    listing = tmp_path / "people.json"
    assert sp.main(["--world", str(WORLD), "--out", str(out), "--list", str(listing), "--recess"]) == 0
    world = ET.parse(out).find("world")
    plugin = world.find("plugin[@name='rob_box::Recess']")
    assert plugin is not None
    cast = {p.name: p for p in sp.default_figures()}
    people = json.loads(listing.read_text(encoding="utf-8"))
    assert len(people) == len(cast) == 41
    students = [p for p in people if p["role"] == "студент"]
    assert {p["name"] for p in students} == {s.get("name") for s in plugin.findall("student")}
    assert sorted(s.get("to") for s in plugin.findall("student")) == ["canteen"] * 3 + ["library"] * 2
    for p in students:
        name = p["name"]
        assert not p["sits"] and p["portrait"] == cast[name].portrait
        assert p["room"] == cast[name].room
        assert 1.5 < p["y"] < 3.3
        (body,) = world.findall(f"model[@name='{name}']")
        assert body.find("link/collision") is not None
        assert body.find("link/visual[@name='chair']") is None
        assert body.find("link/visual[@name='head']") is not None
        for part in ("arm_l", "arm_r", "thigh_l", "thigh_r", "shin_l", "shin_r"):
            assert world.find(f"model[@name='{name}_{part}']/link/visual") is not None
    residents = {e.get("name"): e.get("activity") for e in plugin.findall("resident")}
    assert len(residents) == 36
    assert residents["person_wc_1"] == "plumber"
    assert residents["person_room_207_2"] == "desk"
    assert residents["person_canteen_2"] == residents["person_canteen_3"] == "eat"
    for name in residents:
        base = world.find(f"model[@name='{name}']")
        assert base.find("link/collision") is not None
        assert base.find("link/visual[@name='head']") is None
        head = world.find(f"model[@name='{name}_head']/link/visual[@name='head']")
        assert head.findtext("geometry/mesh/uri") == f"people/head_{cast[name].portrait}.obj"
        if cast[name].sits:
            assert base.find("link/visual[@name='chair_seat']") is not None
    # Ни клавиатура, ни миска не должны свешиваться с края стола.
    for name, kind in residents.items():
        if kind not in ("eat", "desk"):
            continue
        prop, half = ("bowl", 0.105) if kind == "eat" else ("keyboard", 0.065)
        f = cast[name]
        pose = world.findtext(f"model[@name='{name}']/link/visual[@name='{prop}']/pose")
        distance = float(pose.split()[0])
        x, y = f.x + distance * math.cos(f.yaw), f.y + distance * math.sin(f.yaw)
        assert any(
            abs(b.cx - x) + 0.195 <= b.sx / 2 and abs(b.cy - y) + half <= b.sy / 2 and b.height == 0.8
            for b in bf.floor_boxes()
        ), name
    for part in ("cap", "wrench", "cigarette", "ember", "smoke", "spoon", "bowl", "keyboard"):
        assert world.find(f".//visual[@name='{part}']") is not None
    assert all((tmp_path / uri.text).is_file() for uri in world.findall(".//mesh/uri"))
    assert "rob_box::Recess" not in sp.overlay(WORLD.read_text(encoding="utf-8"), sp.default_figures())


def test_motion_with_real_floor_and_moving_robot(tmp_path):
    compiler = shutil.which("g++")
    if not compiler and sys.platform == "win32":
        pytest.skip("проверка C++ выполняется в Linux с g++")
    assert compiler, "для проверки движения нужен g++"
    from rob_box_sim.recess import scene

    plugin = scene(sp.default_figures())
    config = [plugin.findtext("grid")]
    for s in plugin.findall("student"):
        config.append(s.text)
    exe = tmp_path / "walk"
    subprocess.run(
        [
            compiler,
            "-std=c++17",
            "-O2",
            "-I",
            str(SIM / "src"),
            str(Path(__file__).with_name("recess.cpp")),
            "-o",
            str(exe),
        ],
        check=True,
    )
    result = subprocess.run([str(exe)], input="\n".join(config), text=True, capture_output=True)
    print(result.stdout)
    assert result.returncode == 0, result.stderr
    assert result.stdout.count("case ") == 6
