"""Манекены этажа для съёмки (#5773): места проверяет код, мир с людьми - копия, исходный building.sdf тот же.

Геометрия проверяется по SDF, прочитанному обратно (то, что увидит Gazebo): коллизии - ``boxes_from_sdf``, визуалы -
разбором XML. ROS не нужен.
"""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from dataclasses import replace
from pathlib import Path

import pytest

from rob_box_sim import building_floor as bf
from rob_box_sim import stage_people as sp
from rob_box_sim.geometry2d import ROBOT_FOOTPRINT, Pose2D, clearance
from rob_box_sim.world_sdf import boxes_from_sdf

REPO = Path(__file__).resolve().parents[3]
BUILDING = REPO / "src" / "rob_box_sim" / "worlds" / "building.sdf"
LIDAR_Z = 0.1143 + 0.4765  # rob_box.xacro: base_link над полом + лидар над base_link


@pytest.fixture(scope="module")
def figures():
    return sp.default_figures()


@pytest.fixture(scope="module")
def world_text():
    return BUILDING.read_text(encoding="utf-8")


@pytest.fixture(scope="module")
def staged(world_text, figures):
    return sp.overlay(world_text, figures)


def _figure(figures, name):
    return next(figure for figure in figures if figure.name == name)


# ── места ────────────────────────────────────────────────────────────────────


def test_every_default_place_is_good(figures):
    assert sp.check_figures(figures) == []


def test_figures_stand_in_every_room_and_in_the_hall(figures):
    rooms = {figure.room for figure in figures}
    assert rooms == {room.id for room in bf.ROOMS} | {"hall"}
    assert len({figure.name for figure in figures}) == len(figures) == 41


def test_people_differ_in_look_and_height(figures):
    assert len({figure.look.name for figure in figures}) == len(sp.LOOKS)
    assert len({figure.height for figure in figures}) == len(sp.HEIGHTS)
    in_room = [figure for figure in figures if figure.room == "aud_101"]
    assert len({(figure.look.name, figure.height) for figure in in_room}) == len(in_room)


def test_figure_faces_the_visitor_at_the_room_point(figures):
    """Хозяин кабинета смотрит на точку кабинета - туда, где встанет робот."""
    host = _figure(figures, "person_room_201_1")
    point = bf.room_point(next(room for room in bf.ROOMS if room.id == "room_201"))
    assert host.yaw == pytest.approx(math.atan2(point.y - host.y, point.x - host.x), abs=1e-3)
    student = _figure(figures, "person_aud_101_2")
    assert student.yaw == pytest.approx(-math.pi / 2, abs=1e-3)  # северная комната: лицом к коридору


def test_south_room_places_are_mirrored_into_negative_y(figures):
    north = _figure(figures, "person_room_201_1")
    south = _figure(figures, "person_room_207_1")
    assert (north.x, north.y) == pytest.approx((south.x, -south.y))
    assert north.y > bf.CORRIDOR_AXIS and south.y < -bf.CORRIDOR_AXIS


@pytest.mark.parametrize(
    "name, move, expected",
    [
        ("person_room_201_1", {"y": 4.15}, "room_201_desk"),  # в стол
        ("person_room_201_1", {"x": 29.0, "y": 2.9}, "до точки «аудитория 201»"),
        ("person_room_201_1", {"x": 29.0, "y": 1.9}, "до пути room_201_door1"),
        ("person_hall_boss", {"x": 10.0, "y": 0.0}, "стоит в коридоре"),
        ("person_hall_boss", {"x": 1.0, "y": 0.5}, "до пути холл 1"),
        ("person_aud_101_2", {"x": 7.9, "y": 4.75}, "person_aud_101_3"),  # вплотную к соседу
    ],
)
def test_bad_place_is_named(figures, name, move, expected):
    moved = [replace(figure, **move) if figure.name == name else figure for figure in figures]
    problems = sp.check_figures(moved)
    assert any(name in problem and expected in problem for problem in problems), problems


def test_second_door_of_a_room_is_kept_free_too(figures):
    """В аудитории 101 две двери: манекен в полосе между стеной коридора и партами закрыл бы путь от второй."""
    room = next(room for room in bf.ROOMS if room.id == "aud_101")
    second_door = bf.room_doors(room)[1]
    teacher = _figure(figures, "person_aud_101_1")
    blocked = [replace(teacher, x=second_door.center, y=bf.CORRIDOR_AXIS + 1.0) if figure is teacher else figure
               for figure in figures]
    assert any("aud_101_door2" in problem for problem in sp.check_figures(blocked))


def test_duplicate_names_are_reported(figures):
    assert "имена манекенов повторяются" in sp.check_figures([*figures, figures[0]])


def test_robot_keeps_clear_of_people_on_the_way_in_and_at_the_point(figures):
    """Независимо от check_figures: габарит робота на пути от двери к точке и на точке (любой курс) не ближе
    0,3 м к коллизиям манекенов - больше стопа сторожа близости (0,20 м)."""
    boxes = [figure.box for figure in figures]
    worst = math.inf
    for _, line in sp.entry_paths():
        for (ax, ay), (bx, by) in zip(line, line[1:]):
            steps = max(1, int(math.hypot(bx - ax, by - ay) / 0.1))
            heading = math.atan2(by - ay, bx - ax)
            for step in range(steps + 1):
                x, y = ax + (bx - ax) * step / steps, ay + (by - ay) * step / steps
                worst = min(worst, clearance(Pose2D(x, y, heading), boxes, ROBOT_FOOTPRINT))
    for point in bf.named_points():
        for turn in range(12):
            worst = min(worst, clearance(Pose2D(point.x, point.y, turn * math.pi / 6), boxes, ROBOT_FOOTPRINT))
    assert worst >= 0.3, worst


def test_unknown_room_in_the_table_is_an_error(monkeypatch):
    monkeypatch.setitem(sp.ROOM_SPOTS, "room_999", (sp.Spot(1.0, 3.0, "никто"),))
    with pytest.raises(ValueError, match="room_999"):
        sp.default_figures()


# ── модель и мир ─────────────────────────────────────────────────────────────


def test_staged_world_keeps_the_building_and_adds_one_box_per_figure(world_text, staged, figures):
    before = boxes_from_sdf(world_text)
    after = boxes_from_sdf(staged)
    assert after[: len(before)] == before
    added = after[len(before):]
    assert len(added) == len(figures)
    for figure, box in zip(figures, added):
        assert box.name == f"{figure.name}::body::collision"
        assert (box.cx, box.cy) == pytest.approx((figure.x, figure.y), abs=1e-3)
        assert (box.sx, box.sy) == (sp.BODY_DEPTH, sp.BODY_WIDTH)
        assert box.height == pytest.approx(figure.height, abs=1e-3)  # верх коллизии - макушка
        assert box.yaw == pytest.approx(figure.yaw, abs=1e-3)


def test_staged_world_is_the_source_plus_models(world_text, staged):
    head = world_text[: world_text.rfind("</world>")]
    assert staged.startswith(head)
    root = ET.fromstring(staged)
    assert root.find("world").get("name") == "building"
    people = [model for model in root.find("world").findall("model") if model.get("name").startswith("person_")]
    assert len(people) == 41
    assert all(model.findtext("static") == "true" for model in people)
    assert all(len(model.findall("link")) == 1 for model in people)


def _visuals(staged, name):
    root = ET.fromstring(staged)
    model = root.find(f"world/model[@name='{name}']")
    out = {}
    for visual in model.findall("link/visual"):
        pose = [float(value) for value in visual.findtext("pose").split()]
        out[visual.get("name")] = (pose, visual.find("geometry")[0], visual.findtext("material/diffuse"))
    return out


def test_lidar_plane_crosses_the_legs_of_every_figure(staged, figures):
    """gpu_lidar рендерит визуалы: на высоте луча у манекена должны быть ноги, иначе робот его не увидит."""
    for figure in figures:
        visuals = _visuals(staged, figure.name)
        for side in ("left", "right"):
            pose, geometry, _ = visuals[f"leg_{side}"]
            assert geometry.tag == "cylinder"
            half = float(geometry.findtext("length")) / 2
            assert pose[2] - half < LIDAR_Z < pose[2] + half, (figure.name, pose[2], half)


def test_top_of_the_head_is_the_height_of_the_figure(staged, figures):
    for figure in (figures[0], _figure(figures, "person_aud_101_3"), _figure(figures, "person_aud_101_4")):
        pose, geometry, _ = _visuals(staged, figure.name)["head"]
        radii = [float(value) for value in geometry.findtext("radii").split()]
        assert pose[2] + radii[2] == pytest.approx(figure.height, abs=2e-3)


def test_coat_is_worn_only_by_looks_with_a_coat(staged, figures):
    with_coat = {figure.name for figure in figures if "coat" in _visuals(staged, figure.name)}
    assert with_coat == {figure.name for figure in figures if figure.look.coat}
    assert with_coat and len(with_coat) < len(figures)


def test_clothes_take_the_colours_of_the_look(staged, figures):
    figure = figures[0]
    visuals = _visuals(staged, figure.name)
    assert visuals["torso"][2] == visuals["arm_left"][2] == figure.look.top
    assert visuals["leg_left"][2] == figure.look.bottom
    assert visuals["head"][2] == visuals["hand_right"][2] == figure.look.skin
    assert visuals["hair"][2] == figure.look.hair


def test_face_looks_along_the_model_x_axis(staged, figures):
    """Глаза - спереди головы (+X модели): по ним и по yaw модели видно, куда манекен смотрит."""
    visuals = _visuals(staged, figures[0].name)
    assert visuals["eye_left"][0][0] > 0 and visuals["eye_right"][0][0] > 0
    assert visuals["eye_left"][0][1] == pytest.approx(-visuals["eye_right"][0][1])
    assert visuals["hair"][0][0] < 0


def test_overlay_refuses_a_bad_place_and_a_second_pass(world_text, staged, figures):
    bad = [replace(figures[0], x=10.0, y=0.0), *figures[1:]]
    with pytest.raises(ValueError, match="стоит в коридоре"):
        sp.overlay(world_text, bad)
    with pytest.raises(ValueError, match="уже есть манекены"):
        sp.overlay(staged, figures)
    with pytest.raises(ValueError, match="</world>"):
        sp.overlay("<sdf/>", figures)


def test_bad_colour_of_a_look_is_an_error(figures):
    odd = replace(figures[0], look=replace(figures[0].look, top="red"))
    with pytest.raises(ValueError, match="цвет"):
        sp.figure_model(odd)


# ── команда ──────────────────────────────────────────────────────────────────


def test_command_writes_the_world_and_the_list(tmp_path, world_text, figures):
    out = tmp_path / "local" / "building_people.sdf"
    listing = tmp_path / "people.json"
    assert sp.main(["--world", str(BUILDING), "--out", str(out), "--list", str(listing)]) == 0
    raw = out.read_bytes()
    assert b"\r\n" not in raw
    assert raw.decode("utf-8") == sp.overlay(world_text, figures)
    rows = json.loads(listing.read_text(encoding="utf-8"))
    assert [row["name"] for row in rows] == [figure.name for figure in figures]
    assert rows[0] == {
        "name": "person_hall_boss", "room": "hall", "role": "начальник", "x": 1.7, "y": 1.5,
        "yaw": figures[0].yaw, "height": figures[0].height, "look": figures[0].look.name,
    }


def test_command_does_not_overwrite_the_source_world(tmp_path):
    copy = tmp_path / "building.sdf"
    copy.write_bytes(BUILDING.read_bytes())
    with pytest.raises(SystemExit, match="не переписываем"):
        sp.main(["--world", str(copy), "--out", str(copy)])
    assert copy.read_bytes() == BUILDING.read_bytes()
