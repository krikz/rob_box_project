"""Визуальный слой этажа проверяем по выпущенным SDF и OBJ без ROS."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path

import pytest
from rob_box_sim.geometry2d import SIM_LIDAR_Z
from rob_box_sim.world_sdf import boxes_from_sdf

from rob_box_sim import building_floor as bf
from rob_box_sim import stage_interior, stage_people

BUILDING = Path(__file__).resolve().parents[3] / "src/rob_box_sim/worlds/building.sdf"


@pytest.fixture(scope="module")
def worlds(tmp_path_factory):
    root = tmp_path_factory.mktemp("interior")
    for mode in ("plain", "wide", "close", "winter", "winter_wide"):
        args = ["--world", str(BUILDING), "--out", str(root / f"{mode}.sdf")]
        if mode in ("wide", "close", "winter_wide"):
            args.append("--interior")
        if mode.startswith("winter"):
            args.append("--new-year")
        if mode not in ("wide", "winter_wide"):
            args.append("--close-up")
        assert stage_people.main(args) == 0
    return root


def _scene(worlds, mode):
    return (worlds / f"{mode}.sdf").read_text(encoding="utf-8")


@pytest.mark.parametrize("mode", ["wide", "close", "winter", "winter_wide"])
def test_only_building_visuals_change(worlds, mode):
    orig = BUILDING.read_text(encoding="utf-8")
    before = stage_people.overlay(orig, stage_people.default_figures(mode in ("close", "winter")))
    after = _scene(worlds, mode)
    assert boxes_from_sdf(before) == boxes_from_sdf(after)
    assert _scene(worlds, "plain") == stage_people.overlay(orig, stage_people.default_figures(True))
    cleaned = []
    for text in (before, after):
        root = ET.fromstring(text)
        link = root.find("world/model[@name='building_walls']/link")
        for visual in link.findall("visual"):
            link.remove(visual)
        cleaned.append(ET.canonicalize(ET.tostring(root), strip_text=True))
    assert cleaned[0] == cleaned[1]


def _assets(worlds, mode):
    root = ET.fromstring(_scene(worlds, mode))
    return [worlds / path.text for path in root.findall("world/model[@name='building_walls']//mesh/uri")]


def test_two_shoots_can_share_one_directory(worlds):
    assert set(_assets(worlds, "wide")) ^ set(_assets(worlds, "close")) == {
        worlds / "interior/shade_wide.obj",
        worlds / "interior/shade_close.obj",
    }
    for mode in ("wide", "close", "winter", "winter_wide"):
        paths = _assets(worlds, mode)
        assert 0 < len(paths) < len(bf.floor_boxes())
        for path in paths:
            mtl, paint = path.read_text("ascii").splitlines()[:2]
            assert mtl.startswith("mtllib ")
            material = (path.parent / mtl.split()[1]).read_text("ascii")
            assert "newmtl " + paint.split()[1] + "\n" in material
            for line in material.splitlines():
                if line.startswith("map_Kd "):
                    assert (path.parent / line.split()[1]).read_bytes().startswith(b"\x89PNG")


def _slice(path):
    vertices = []
    for line in path.read_text("ascii").splitlines():
        if line.startswith("v "):
            vertices.append(tuple(map(float, line.split()[1:])))
        elif line.startswith("f "):
            triangle = [vertices[int(ref.split("/")[0]) - 1] for ref in line.split()[1:]]
            points = []
            for a, b in zip(triangle, triangle[1:] + triangle[:1]):
                if min(a[2], b[2]) < SIM_LIDAR_Z < max(a[2], b[2]):
                    k = (SIM_LIDAR_Z - a[2]) / (b[2] - a[2])
                    points.append(tuple(round(p + k * (q - p), 6) for p, q in zip(a[:2], b[:2])))
            if points:
                p, q = points
                assert (p[0] == q[0]) != (p[1] == q[1])
                yield p, q


def _outline(segments):
    # Концы смежных отрезков взаимно уничтожаются. Невидимый стык стены и косяка
    # встречается дважды, а любой сдвиг наружного контура меняет границу среза.
    edges = set()
    for a, b in segments:
        axis = int(a[0] == b[0])
        for x, y in (a, b):
            edges.symmetric_difference_update({(axis, round(x, 6), round(y, 6))})
    return edges


def _box_edges(b):
    x, y = b.cx, b.cy
    dx, dy = b.sx / 2, b.sy / 2
    for sign in (-1, 1):
        yield (x - dx, y + sign * dy), (x + dx, y + sign * dy)
        yield (x + sign * dx, y - dy), (x + sign * dx, y + dy)


@pytest.mark.parametrize("mode", ["close", "winter", "winter_wide"])
def test_lidar_slice_of_exported_triangles_matches_all_original_boxes(worlds, mode):
    actual = _outline(edge for path in _assets(worlds, mode) for edge in _slice(path))
    expected = _outline(edge for b in bf.floor_boxes() for edge in _box_edges(b))
    assert actual == expected


def _low_surfaces(paths):
    # OBJ экспортируется четвёрками вершин. До 80 см сравниваем и подошву,
    # и боковины, в том числе углы за пределами единственного среза лидара.
    surfaces = Counter()
    for path in paths:
        if "shade_" in path.name:  # плоские полупрозрачные тени на полу
            continue
        vertices = (
            tuple(map(float, line.split()[1:]))
            for line in path.read_text("ascii").splitlines()
            if line.startswith("v ")
        )
        for quad in zip(vertices, vertices, vertices, vertices):
            if min(z for x, y, z in quad) < 0.80:
                surfaces[tuple((x, y, min(z, 0.80)) for x, y, z in quad)] += 1
    return surfaces


def test_new_year_keeps_robot_clearance_and_can_share_folder_with_summer(worlds):
    ordinary = _assets(worlds, "close")
    festive = _assets(worlds, "winter")
    assert set(ordinary).isdisjoint(festive)
    assert _low_surfaces(ordinary) == _low_surfaces(festive)
    assert {"ny_winter.obj", "ny_greeting.obj", "ny_candle.obj"} <= {p.name for p in festive}
    assert (worlds / "interior/ny_winter.obj").stat().st_size > 0


def test_directory_covers_all_rooms():
    assert set(stage_interior._SIGNS) == {r.id for r in bf.ROOMS}


@pytest.mark.parametrize(
    "bad", ["<sdf><world/></sdf>", BUILDING.read_text("utf-8").replace("58.100", "58.200")], ids=["other", "modified"]
)
def test_rejects_unrelated_or_changed_world(tmp_path, bad):
    with pytest.raises(ValueError, match="building"):
        stage_interior.decorate(bad, BUILDING.parent / "interior", tmp_path / "test.sdf", [])
