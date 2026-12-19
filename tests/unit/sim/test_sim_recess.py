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


def test_guests_come_in_from_the_street_with_their_own_faces(tmp_path):
    from rob_box_sim import recess, stage_mesh

    out = tmp_path / "guests.sdf"
    listing = tmp_path / "people.json"
    assert sp.main(["--world", str(WORLD), "--out", str(out), "--list", str(listing), "--guests"]) == 0
    world = ET.parse(out).find("world")
    plugin = world.find("plugin[@name='rob_box::Recess']")
    # --guests включает перемену: студенты и жители на месте.
    assert len(plugin.findall("student")) == 5 and len(plugin.findall("resident")) == 36
    guests = plugin.findall("guest")
    assert [g.get("name") for g in guests] == list(recess.GUESTS)
    header, *rows = plugin.findtext("grid").split("\n")
    x0, y0, width, height = header.split()
    # Весь этаж с тамбуром: гость идёт за роботом в любой кабинет.
    assert (float(x0), float(y0)) == (bf.VESTIBULE_X0, -bf.Y_OUT)
    assert float(x0) + (int(width) - 1) / 10 == pytest.approx(bf.X_EAST)
    assert len(rows) == int(height)

    def free(x, y):
        return rows[round((y - float(y0)) * 10)][round((x - float(x0)) * 10)] == "."

    people = {p["name"]: p for p in json.loads(listing.read_text(encoding="utf-8"))}
    used = {p["portrait"] for name, p in people.items() if name not in recess.GUESTS}
    for g in guests:
        start_x, start_y, wait_x, wait_y, delay, speed, scale, gap = map(float, g.text.split())
        name = g.get("name")
        assert bf.VESTIBULE_X0 < start_x < bf.X_WEST and free(start_x, start_y)
        assert bf.X_WEST < wait_x < 0 and free(wait_x, wait_y)
        # Робот со старта стенда их не уводит: сначала подъезжает ближе guide::engage (4 м).
        assert math.hypot(wait_x, wait_y) > 4.0
        assert delay > 0 and 0.8 < speed < 1.5 and gap >= 1.2
        person = people[name]
        assert person["role"] == "гость" and person["portrait"] in stage_mesh.GUEST_PORTRAITS
        assert person["portrait"] not in used
        assert scale == pytest.approx(person["height"] / sp.REFERENCE_HEIGHT)
        assert world.find(f"model[@name='{name}']/link/collision") is not None
        assert world.findtext(f"model[@name='{name}']/link/visual[@name='head']/geometry/mesh/uri") == (
            f"people/head_{person['portrait']}.obj"
        )
        for part in ("arm_l", "arm_r", "thigh_l", "thigh_r", "shin_l", "shin_r"):
            assert world.find(f"model[@name='{name}_{part}']/link/visual") is not None
    first, second = (list(map(float, g.text.split())) for g in guests)
    assert math.hypot(first[2] - second[2], first[3] - second[3]) > 0.7
    assert second[7] - first[7] >= 0.7
    assert all((tmp_path / uri.text).is_file() for uri in world.findall(".//mesh/uri"))
    # Без флага гостей в мире нет: другие сценарии стенда не тянут за роботом людей.
    plain = tmp_path / "recess.sdf"
    assert sp.main(["--world", str(WORLD), "--out", str(plain), "--recess"]) == 0
    assert ET.parse(plain).find("world/plugin/guest") is None


def test_guests_follow_the_robot_and_let_it_pass(tmp_path):
    compiler = shutil.which("g++")
    if not compiler and sys.platform == "win32":
        pytest.skip("проверка C++ выполняется в Linux с g++")
    assert compiler, "для проверки гостей нужен g++"
    from rob_box_sim import recess

    figures = recess.standing(sp.default_figures()) + recess.guest_figures()
    plugin = recess.scene(figures)
    canteen = bf.room_point(next(room for room in bf.ROOMS if room.id == "canteen"))
    # Робот встаёт в 1,4 м перед первым гостем - поздороваться.
    config = [plugin.findtext("grid"), *(g.text for g in plugin.findall("guest"))]
    config += [f"{canteen.x} {canteen.y}", "-3.3 1.0"]
    exe = tmp_path / "guests"
    subprocess.run(
        [compiler, "-std=c++17", "-O2", "-I", str(SIM / "src"), str(Path(__file__).with_name("guests.cpp")), "-o", str(exe)],
        check=True,
    )
    result = subprocess.run([str(exe)], input="\n".join(config) + "\n", text=True, capture_output=True)
    print(result.stdout)
    assert result.returncode == 0, result.stderr
    assert "guests ok" in result.stdout
