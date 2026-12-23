"""Выпущенный потолок #5877. Геометрия, система координат, покрытие точек и атлас."""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from rob_box_sim import apriltag_world as aw
from rob_box_sim import building_floor as bf
from rob_box_sim import ceiling_tags, stage_people
from rob_box_sim.geometry2d import BASE_LINK_Z

BUILDING = Path(__file__).resolve().parents[3] / "src/rob_box_sim/worlds/building.sdf"


@pytest.fixture(scope="module")
def worlds(tmp_path_factory):
    root = tmp_path_factory.mktemp("tags")
    for mode, flags in (("normal", []), ("winter", ["--new-year", "--close-up"])):
        cmd = ["--world", str(BUILDING), "--out", str(root / f"{mode}.sdf"), "--ceiling-tags"]
        assert stage_people.main(cmd + flags) == 0
    return root


def _layout(root):
    return json.loads((root / "normal.tags.json").read_text("ascii"))


def _mesh(root, mode):
    sdf = ET.parse(root / f"{mode}.sdf")
    uri = sdf.findtext(".//visual[@name='interior_ceiling_tags']/geometry/mesh/uri")
    return (root / uri).read_text("ascii").splitlines()


def test_same_world_coordinates_in_both_seasons(worlds):
    layout = _layout(worlds)
    assert layout == json.loads((worlds / "winter.tags.json").read_text("ascii"))
    assert _mesh(worlds, "normal") == _mesh(worlds, "winter")
    tags = layout.pop("tags")
    assert layout == {"version": 1, "frame": "world", "family": "36h11", "size": 0.119}
    ids = set(map(int, tags))
    assert ids == set(range(100, 152))
    assert ids.isdisjoint(aw.TAG36H11_CODES)
    assert len({(p["x"], p["y"]) for p in tags.values()}) == len(tags)


def test_flag_only_adds_one_visual(worlds, tmp_path):
    plain = tmp_path / "winter.sdf"
    assert stage_people.main(["--world", str(BUILDING), "--out", str(plain), "--new-year", "--close-up"]) == 0
    assert not plain.with_suffix(".tags.json").exists()
    tagged = ET.parse(worlds / plain.name)
    link = tagged.find("world/model[@name='building_walls']/link")
    link.remove(link.find("visual[@name='interior_ceiling_tags']"))
    assert ET.canonicalize(ET.tostring(tagged.getroot()), strip_text=True) == ET.canonicalize(
        from_file=plain, strip_text=True
    )


def test_obj_faces_down_and_matches_ids_in_json(worlds):
    obj = _mesh(worlds, "normal")
    assert obj[:2] == ["mtllib ceiling_tags.mtl", "usemtl ceiling_tags"]
    assert {tuple(map(float, s.split()[1:])) for s in obj if s.startswith("vn ")} == {(0, 0, -1)}
    vertices = [tuple(map(float, s.split()[1:])) for s in obj if s.startswith("v ")]
    uv = [tuple(map(float, s.split()[1:])) for s in obj if s.startswith("vt ")]
    tags = _layout(worlds)["tags"]
    assert len(vertices) == len(uv) == 4 * len(tags)
    h = (0.119 * 12 / 8) / 2
    for i, (key, p) in enumerate(tags.items()):
        x, y = p["x"], p["y"]
        assert p["z"] == 3.11 and p["yaw"] == 0
        row, col = divmod(int(key) - 100, 8)
        for k, (up, right) in enumerate(((-1, -1), (-1, 1), (1, 1), (1, -1))):
            assert vertices[4 * i + k] == pytest.approx((x + up * h, y + right * h, p["z"]))
            u, v = uv[4 * i + k]
            assert u * 8 == pytest.approx(col + 0.5 + 0.375 * right, abs=2e-5)
            assert (1 - v) * 8 == pytest.approx(row + 0.5 - 0.375 * up, abs=2e-5)


def test_tags_clear_lights_and_hanging_decor(worlds):
    for p in _layout(worlds)["tags"].values():
        x, y = p["x"], p["y"]
        half = aw.TAG_PLATE_M / 2
        if abs(y - 3 * round(y / 3)) < 0.18 + half:
            assert all(abs(x - lamp) > 0.625 + half for lamp in range(-5, 52, 3))
        if abs(y) < 0.9:
            assert all(abs(x - obj) > 0.2 for obj in (-6, 3.78, 4.3, 7.7, 13, 18.3, 23.5, 27.1, 31, 35, 39, 43, 47, 51))


def _in_frame(tag, x, y, yaw):
    # Полная табличка с рамкой. Поза ceiling_camera из xacro, поле 640×480 при f=1351.
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = tag["x"] - x, tag["y"] - y
    forward = dx * c + dy * s + 0.170663
    right = -dx * s + dy * c - 0.065
    scale = (tag["z"] - BASE_LINK_Z - 0.4615) / 1351
    half = aw.TAG_PLATE_M / 2
    return abs(forward) + half < 240 * scale and abs(right) + half < 320 * scale


def test_sparse_layout_respects_installation_limits(worlds):
    tags = _layout(worlds)["tags"].values()
    corridor = sorted(t["x"] for t in tags if t["x"] >= bf.CORRIDOR_X0 and abs(t["y"]) < bf.CORRIDOR_AXIS)
    assert corridor == list(range(6, 52, 6))
    assert min(b - a for a, b in zip(corridor, corridor[1:])) >= 5
    assert sum(bf.X_WEST < t["x"] < bf.CORRIDOR_X0 for t in tags) == 4
    for room in bf.ROOMS:
        side = 1 if room.side == "north" else -1
        inside = [t for t in tags if room.x0 < t["x"] < room.x1 and bf.CORRIDOR_AXIS < side * t["y"] < bf.Y_OUT]
        assert len(inside) == 2, room.id
        p = bf.room_point(room)
        for short in (0, 0.5):
            assert any(_in_frame(t, p.x, p.y - side * short, p.yaw) for t in inside), room.id


def test_camera_sees_tags_in_both_directions_with_gaps(worlds):
    tags = _layout(worlds)["tags"].values()
    for p in bf.named_points():
        if p.name in ("hall", "reception"):
            assert any(_in_frame(t, p.x, p.y, p.yaw) for t in tags), p.name
    for yaw in (0, math.pi):
        for x in range(6, 52, 6):
            assert sum(_in_frame(t, x, 0, yaw) for t in tags) == 1
        for x in range(9, 48, 6):
            assert not any(_in_frame(t, x, 0, yaw) for t in tags)


def test_atlas_matches_dictionary(worlds):
    cv2 = pytest.importorskip("cv2")
    if not hasattr(getattr(cv2, "aruco", None), "generateImageMarker"):
        pytest.skip("нужен OpenCV с aruco.generateImageMarker")
    np = pytest.importorskip("numpy")

    def decode(data):
        return cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE)

    actual = decode((worlds / "interior/ceiling_tags.png").read_bytes())
    assert np.array_equal(actual, decode(ceiling_tags.atlas_png()))
    # Независимый эталон ориентации по кодам стен. Поворот на 180° оставил бы ID, но испортил курс.
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    for tag_id in aw.TAG36H11_CODES:
        bits = cv2.aruco.generateImageMarker(dictionary, tag_id, 8)
        assert np.array_equal(bits[::-1, ::-1] // 255, np.array(aw.tag_cells(tag_id))[1:-1, 1:-1])


def test_no_overwriting_layout_with_people_list(tmp_path):
    out = tmp_path / "test.sdf"
    with pytest.raises(SystemExit):
        stage_people.main(
            [
                "--world",
                str(BUILDING),
                "--out",
                str(out),
                "--ceiling-tags",
                "--list",
                str(out.with_suffix(".tags.json")),
            ]
        )
    assert not out.exists()
