"""Манекены этажа для съёмки (#5773): места проверяет код, мир с людьми - копия, исходный building.sdf тот же.

Геометрия проверяется по SDF, прочитанному обратно (то, что увидит Gazebo): коллизии - ``boxes_from_sdf``, визуалы -
разбором XML. Кадр камеры робота - расчётом по тем же числам, что стоят в rob_box.xacro. ROS не нужен.
"""

from __future__ import annotations

import json
import math
import re
import xml.etree.ElementTree as ET
from dataclasses import replace
from pathlib import Path

import pytest
import yaml
from rob_box_sim.geometry2d import ROBOT_FOOTPRINT, Box, Pose2D, clearance
from rob_box_sim.world_sdf import boxes_from_sdf

from rob_box_sim import building_floor as bf
from rob_box_sim import stage_people as sp

REPO = Path(__file__).resolve().parents[3]
BUILDING = REPO / "src" / "rob_box_sim" / "worlds" / "building.sdf"
XACRO = REPO / "src" / "rob_box_description" / "urdf" / "rob_box.xacro"
NAV2_PARAMS = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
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


def _room(room_id):
    return next(room for room in bf.ROOMS if room.id == room_id)


# ── места ────────────────────────────────────────────────────────────────────


def test_every_default_place_is_good(figures):
    assert sp.check_figures(figures) == []


def test_figures_stand_in_every_room_and_in_the_hall(figures):
    rooms = {figure.room for figure in figures}
    assert rooms == {room.id for room in bf.ROOMS} | {"hall"}
    assert len({figure.name for figure in figures}) == len(figures) == 41
    assert sum(figure.sits for figure in figures) == 13


def test_people_differ_in_look_and_height(figures):
    assert len({figure.look for figure in figures}) == len(sp.stage_mesh.OUTFIT_NAMES)
    assert len({figure.height for figure in figures}) == len(sp.HEIGHTS)
    in_room = [figure for figure in figures if figure.room == "aud_101"]
    assert len({(figure.look, figure.height) for figure in in_room}) == len(in_room)


def test_figure_faces_the_visitor_at_the_room_point(figures):
    """Собеседник смотрит на точку кабинета - туда, где встанет робот; студент за партой - на доску, к коридору."""
    host = _figure(figures, "person_room_201_1")
    point = bf.room_point(_room("room_201"))
    assert host.yaw == pytest.approx(math.atan2(point.y - host.y, point.x - host.x), abs=1e-3)
    student = _figure(figures, "person_aud_101_2")
    assert student.sits
    assert student.yaw == pytest.approx(-math.pi / 2, abs=1e-3)  # северная комната: лицом к коридору


def test_south_room_places_are_mirrored_into_negative_y(figures):
    north = _figure(figures, "person_room_201_1")
    south = _figure(figures, "person_room_207_1")
    assert north.y == pytest.approx(-south.y)
    assert north.y > bf.CORRIDOR_AXIS and south.y < -bf.CORRIDOR_AXIS
    assert north.yaw < 0 < south.yaw  # оба смотрят к коридору, на точку своего кабинета


def test_east_rooms_are_not_all_alike(figures):
    """Двенадцать кабинетов одинаковы стенами и мебелью; по людям их можно различить."""
    layouts = set()
    for room in bf.ROOMS:
        if room.id.startswith("room_"):
            inside = [figure for figure in figures if figure.room == room.id]
            layouts.add(
                tuple((round(figure.x - room.x0, 2), round(abs(figure.y), 2), figure.sits) for figure in inside)
            )
    assert len(layouts) == 12


@pytest.mark.parametrize(
    "name, move, expected",
    [
        ("person_room_201_1", {"x": 30.5, "y": 4.15}, "room_201_desk"),  # в стол
        ("person_room_201_1", {"x": 29.0, "y": 2.9}, "до точки «аудитория 201»"),
        ("person_room_201_1", {"x": 29.0, "y": 1.9}, "до пути room_201_door1"),
        ("person_hall_boss", {"x": 10.0, "y": 0.0}, "стоит в коридоре"),
        ("person_hall_boss", {"x": 1.0, "y": 0.5}, "до пути холл 1"),
        ("person_aud_101_2", {"x": 7.5, "y": 4.9}, "person_aud_101_3"),  # вплотную к соседу
    ],
)
def test_bad_place_is_named(figures, name, move, expected):
    moved = [replace(figure, **move) if figure.name == name else figure for figure in figures]
    problems = sp.check_figures(moved)
    assert any(name in problem and expected in problem for problem in problems), problems


def test_second_door_of_a_room_is_kept_free_too(figures):
    """В аудитории 101 две двери: манекен в полосе между стеной коридора и партами закрыл бы путь от второй."""
    second_door = bf.room_doors(_room("aud_101"))[1]
    teacher = _figure(figures, "person_aud_101_1")
    blocked = [
        replace(teacher, x=second_door.center, y=bf.CORRIDOR_AXIS + 1.0) if figure is teacher else figure
        for figure in figures
    ]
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


# ── кадр камеры робота ───────────────────────────────────────────────────────


def test_camera_numbers_are_those_of_the_robot_urdf():
    xacro = XACRO.read_text(encoding="utf-8")
    origin = re.search(
        r'<xacro:oak_d_camera name="camera" parent_link="base_link" origin_xyz="([-\d.]+) [-\d.]+ ([-\d.]+)"', xacro
    )
    wheel = re.search(r'<xacro:property name="wheel_radius" value="([\d.]+)"', xacro)
    assert float(origin.group(1)) == sp.CAMERA_X
    assert float(wheel.group(1)) + float(origin.group(2)) == pytest.approx(sp.CAMERA_Z)
    tilt = re.search(r'<xacro:property name="camera_mount_tilt_deg" value="([\d.]+)"', xacro)
    assert math.radians(float(tilt.group(1))) == pytest.approx(sp.CAMERA_TILT)
    sensor = xacro[xacro.index('<sensor name="oak_rgb_sensor"') :]
    assert float(re.search(r"<horizontal_fov>([\d.]+)</horizontal_fov>", sensor).group(1)) == sp.CAMERA_HFOV
    width, height = re.search(r"SIM_CAMERA_WIDTH (\d+)\).*?SIM_CAMERA_HEIGHT (\d+)\)", sensor, re.S).groups()
    assert int(width) / int(height) == pytest.approx(sp.CAMERA_ASPECT)


def test_stop_tolerances_are_those_of_nav2():
    checker = yaml.safe_load(NAV2_PARAMS.read_text(encoding="utf-8"))["controller_server"]["ros__parameters"][
        "general_goal_checker"
    ]
    assert checker["xy_goal_tolerance"] == sp.STOP_SHORT_M
    assert checker["yaw_goal_tolerance"] == sp.STOP_YAW_RAD


def test_robot_may_stop_short_of_the_point_and_turned_within_tolerance():
    point = bf.room_point(_room("room_201"))
    poses = sp.stop_poses(point)
    assert len(poses) == 9
    assert {round(math.hypot(pose.x - point.x, pose.y - point.y), 3) for pose in poses} == {
        0.0,
        sp.STOP_SHORT_M,
        2 * sp.STOP_SHORT_M,
    }
    assert {round(pose.yaw - point.yaw, 3) for pose in poses} == {-sp.STOP_YAW_RAD, 0.0, sp.STOP_YAW_RAD}
    assert all(pose.y <= point.y + 1e-9 for pose in poses)  # недоезд - со стороны двери, не вглубь комнаты


def _standing(x, y, height=1.72, sits=False):
    return sp.Figure("person_probe", "probe", "проба", x, y, math.pi, height, 0, sits)


def test_camera_sees_a_standing_person_only_from_a_distance():
    """Замер кадром сима 14.12.2026 (камера ещё горизонтально): с точки кабинета у ближнего манекена в кадре одни
    ноги. Камера на 0,57 м, половина кадра по высоте - 21,4° (на Lyrical; на Humble драйвер v2 резал кадр - 19,7°);
    на проставке ось поднята на 15° (#5790): макушка 1,72 м входит в кадр с 1,6 м от камеры (горизонтально было
    с 3,4 м)."""
    robot = Pose2D(0.0, 0.0, 0.0)
    assert sp.camera_blind_to(_standing(3.6, 0.0), robot, []) is None
    assert sp.camera_blind_to(_standing(2.0, 0.0), robot, []) is None
    assert "выше кадра" in sp.camera_blind_to(_standing(1.5, 0.0), robot, [])
    # сидящий ниже: его видно примерно с метра (с углом камеры Humble - с полутора)
    assert sp.camera_blind_to(_standing(2.5, 0.0, sits=True), robot, []) is None
    assert sp.camera_blind_to(_standing(1.5, 0.0, sits=True), robot, []) is None
    assert "выше кадра" in sp.camera_blind_to(_standing(0.8, 0.0, sits=True), robot, [])


def test_camera_does_not_see_aside_behind_or_through_furniture():
    robot = Pose2D(0.0, 0.0, 0.0)
    assert "по ширине" in sp.camera_blind_to(_standing(3.6, 2.6), robot, [])
    assert sp.camera_blind_to(_standing(3.6, 1.8), robot, []) is None
    assert "позади" in sp.camera_blind_to(_standing(-3.6, 0.0), robot, [])
    shelf = Box("shelf", 2.0, 0.0, 0.4, 2.0, 1.8)
    assert sp.camera_blind_to(_standing(3.6, 0.0), robot, [shelf]) == "голова закрыта: shelf"
    desk = Box("desk", 2.0, 0.0, 0.6, 2.0, 0.8)
    # парта 0,8 м выше камеры: стоящего за ней в 3,6 м видно по грудь, у сидящего в 2,9 м над партой одна голова
    assert sp.camera_blind_to(_standing(3.6, 0.0), robot, [desk]) is None
    assert sp.camera_blind_to(_standing(2.9, 0.0, sits=True), robot, [desk]) == "грудь закрыта: desk"
    assert sp.camera_blind_to(_standing(2.9, 0.0, sits=True), robot, []) is None
    low = Box("low", 2.0, 0.0, 0.6, 2.0, 0.5)
    assert sp.camera_blind_to(_standing(3.6, 0.0), robot, [low]) is None
    beside = Box("beside", 2.0, 1.2, 0.4, 0.4, 1.8)
    assert sp.camera_blind_to(_standing(3.6, 0.0), robot, [beside]) is None


def test_camera_turns_with_the_robot():
    figure = _standing(0.0, 3.6)
    assert sp.camera_blind_to(figure, Pose2D(0.0, 0.0, math.pi / 2), []) is None
    assert sp.camera_blind_to(figure, Pose2D(0.0, 0.0, 0.0), []) is not None


def test_talker_of_every_room_is_in_the_frame_wherever_the_robot_stops(figures):
    """Собеседник - первый манекен кабинета. Проверка идёт мимо view_problems: по каждой позе остановки отдельно."""
    obstacles = [*bf.floor_boxes(), *(figure.box for figure in figures)]
    checked = 0
    for room in bf.ROOMS:
        if room.id in sp.ROOMS_WITHOUT_VIEW:
            continue
        talker = next(figure for figure in figures if figure.room == room.id)
        assert not talker.sits
        for pose in sp.stop_poses(bf.room_point(room)):
            assert sp.camera_blind_to(talker, pose, obstacles) is None, (talker.name, pose)
            checked += 1
    assert checked == (len(bf.ROOMS) - len(sp.ROOMS_WITHOUT_VIEW)) * 9


def test_talker_is_in_the_frame_where_the_robot_really_stopped_on_the_stand(figures):
    """Стенд 14.12.2026, поездка тулом к «аудитория 101» в мире с манекенами: робот встал в (5,600; 2,138), курс
    87,67° - на 0,46 м ближе к двери, чем точка этажа (точка реестра сама записана с недоездом)."""
    obstacles = [*bf.floor_boxes(), *(figure.box for figure in figures)]
    teacher = _figure(figures, "person_aud_101_1")
    assert sp.camera_blind_to(teacher, Pose2D(5.600, 2.138, math.radians(87.67)), obstacles) is None


def test_boss_is_in_the_frame_from_the_start_of_the_stand(figures):
    obstacles = [*bf.floor_boxes(), *(figure.box for figure in figures)]
    boss = _figure(figures, "person_hall_boss")
    assert sp.camera_blind_to(boss, Pose2D(*sp.HALL_START), obstacles) is None
    # лицом к роботу
    assert boss.yaw == pytest.approx(math.atan2(-boss.y, -boss.x), abs=1e-3)


def test_talker_moved_out_of_the_frame_is_reported(figures):
    talker = _figure(figures, "person_room_201_1")
    point = bf.room_point(_room("room_201"))
    # 1,2 м перед точкой — 1,3 м от камеры: камера на проставке видит макушку стоящего только с 1,6 м (#5790)
    close = [replace(talker, y=point.y + 1.2) if figure is talker else figure for figure in figures]
    assert any(
        "person_room_201_1" in problem and "не видит собеседника - макушка" in problem
        for problem in sp.view_problems(close)
    )
    aside = [replace(talker, x=talker.x + 2.6, y=point.y + 2.0) if figure is talker else figure for figure in figures]
    assert any(
        "person_room_201_1" in problem and "не видит собеседника" in problem for problem in sp.view_problems(aside)
    )
    hidden = [replace(talker, x=30.5, y=6.0) if figure is talker else figure for figure in figures]  # за столом
    assert any("person_room_201_1" in problem for problem in sp.view_problems(hidden))


def test_room_without_people_and_boss_out_of_sight_are_reported(figures):
    empty = [figure for figure in figures if figure.room != "library"]
    assert "library: в кабинете нет манекена - камере робота не на кого смотреть" in sp.view_problems(empty)
    boss = _figure(figures, "person_hall_boss")
    behind = [replace(boss, x=-3.0, y=2.0) if figure is boss else figure for figure in figures]
    assert any(
        "person_hall_boss: камера робота со старта стенда не видит его" in problem
        for problem in sp.view_problems(behind)
    )


def test_place_out_of_the_camera_frame_stops_the_staging(world_text, figures):
    """Кадр камеры - часть проверки мест: мир, где собеседника не видно с точки кабинета, команда не напишет."""
    talker = _figure(figures, "person_room_201_1")
    point = bf.room_point(_room("room_201"))
    close = [replace(talker, y=point.y + 1.2) if figure is talker else figure for figure in figures]
    assert any(
        "person_room_201_1" in problem and "не видит собеседника" in problem for problem in sp.check_figures(close)
    )
    with pytest.raises(ValueError, match="не видит собеседника"):
        sp.overlay(world_text, close)


def test_rooms_where_nobody_can_stand_in_the_frame_are_named():
    """За точкой лестницы сразу марш, перед кабинками санузла место есть."""
    assert sp.ROOMS_WITHOUT_VIEW == ("stairs",)
    for room_id in sp.ROOMS_WITHOUT_VIEW:
        point = bf.room_point(_room(room_id))
        ahead = Pose2D(point.x + 3.5 * math.cos(point.yaw), point.y + 3.5 * math.sin(point.yaw))
        assert clearance(ahead, bf.floor_boxes(), ROBOT_FOOTPRINT) < 0, room_id


# ── модель и мир ─────────────────────────────────────────────────────────────


def test_staged_world_keeps_the_building_and_adds_one_box_per_figure(world_text, staged, figures):
    before = boxes_from_sdf(world_text)
    after = boxes_from_sdf(staged)
    assert after[: len(before)] == before
    added = after[len(before) :]
    assert len(added) == len(figures)
    for figure, box in zip(figures, added):
        expected = figure.box
        assert box.name == f"{figure.name}::body::collision"
        assert (box.cx, box.cy) == pytest.approx((expected.cx, expected.cy), abs=1e-3)
        assert (box.sx, box.sy) == pytest.approx((expected.sx, expected.sy), abs=1e-3)
        assert box.height == pytest.approx(figure.top, abs=1e-3)  # верх коллизии - макушка
        assert box.yaw == pytest.approx(figure.yaw, abs=1e-3)


def test_standing_and_sitting_boxes():
    standing = sp.Figure("a", "r", "", 2.0, 3.0, 0.0, sp.REFERENCE_HEIGHT, 0)
    assert (standing.box.cx, standing.box.cy, standing.box.sx, standing.box.sy, standing.box.height) == (
        2.0,
        3.0,
        sp.BODY_DEPTH,
        sp.BODY_WIDTH,
        sp.REFERENCE_HEIGHT,
    )
    sitting = replace(standing, sits=True, yaw=math.pi / 2)
    box = sitting.box
    # коробка от спинки стула (0,22 м позади) до носков (0,52 м впереди), по взгляду - вдоль +Y
    assert (box.cx, box.cy) == pytest.approx((2.0, 3.0 + (sp.SIT_FRONT - sp.SIT_BACK) / 2))
    assert (box.sx, box.sy, box.height) == pytest.approx((sp.SIT_FRONT + sp.SIT_BACK, sp.SIT_WIDTH, sp.SIT_TOP))
    assert sitting.top == sp.SIT_TOP < standing.top


def test_staged_world_is_the_source_plus_models(world_text, staged):
    head = world_text[: world_text.rfind("</world>")]
    assert staged.startswith(head)
    root = ET.fromstring(staged)
    assert root.find("world").get("name") == "building"
    people = [model for model in root.find("world").findall("model") if model.get("name").startswith("person_")]
    assert len(people) == 41
    assert all(model.findtext("static") == "true" for model in people)
    assert all(len(model.findall("link")) == 1 for model in people)


@pytest.fixture(scope="module")
def bundle(tmp_path_factory):
    folder = tmp_path_factory.mktemp("stage")
    for mode, flags in (("normal", []), ("close", ["--close-up"])):
        out = folder / f"{mode}.sdf"
        assert sp.main(["--world", str(BUILDING), "--out", str(out), *flags]) == 0
    return folder


def _vertices(path):
    return [tuple(map(float, line.split()[1:])) for line in path.read_text().splitlines() if line.startswith("v ")]


def _model(root, figure):
    return root.find(f"world/model[@name='{figure.name}']/link")


def test_portable_mesh_bundle_with_textures(bundle):
    """SDF, OBJ и MTL разрешаются относительно файла, который на них ссылается. Никаких путей машины сборки."""
    meshes = set()
    for scene in ("normal", "close"):
        root = ET.parse(bundle / f"{scene}.sdf")
        for model in root.findall("world/model"):
            if not model.get("name").startswith("person_"):
                continue
            refs = model.findall("link/visual/geometry/mesh/uri")
            assert len(refs) == 3
            meshes.update(node.text for node in refs)
    textures = ("faces.png", "clothes.png", "hosts.png", "details.png", "plumber.png")
    for name in textures:
        assert (bundle / "people" / name).read_bytes() == (BUILDING.parent / "people" / name).read_bytes()
    for uri in meshes:
        assert Path(uri).parent == Path("people")
        obj = bundle / uri
        lines = obj.read_text().splitlines()
        library = obj.parent / lines[0].split()[1]
        mtl = library.read_text().splitlines()
        assert lines[1].split()[1] == mtl[0].split()[1]
        png = library.parent / next(line.split()[1] for line in mtl if line.startswith("map_Kd "))
        assert png.is_file()
        assert png.name in textures
        uv = [tuple(map(float, line.split()[1:])) for line in lines if line.startswith("vt ")]
        normals = [tuple(map(float, line.split()[1:])) for line in lines if line.startswith("vn ")]
        assert len(_vertices(obj)) == len(uv) == len(normals)
        assert all(abs(math.hypot(*n) - 1) < 0.00002 for n in normals)
        assert all(0 < u < 1 and 0 < v < 1 for u, v in uv)
        faces = [line.split()[1:] for line in lines if line.startswith("f ")]
        assert faces and all(len(tri) == 3 for tri in faces)
        # В Fortress Ogre2 падает в _arrangeEfficient при импорте OBJ с UV без нормалей.
        assert all(len(pair.split("/")) == 3 for tri in faces for pair in tri)
        assert all(1 <= int(i) <= len(uv) for tri in faces for pair in tri for i in pair.split("/"))


@pytest.mark.parametrize("close", [False, True])
def test_actual_mesh_fits_collision_and_crosses_lidar(bundle, close):
    scene = "close" if close else "normal"
    root = ET.parse(bundle / f"{scene}.sdf")
    for figure in sp.default_figures(close):
        model = _model(root, figure)
        vertices = []
        for visual in model.findall("visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue
            k, sy, sz = map(float, mesh.findtext("scale").split())
            assert (k, sy, sz) == pytest.approx((figure.scale,) * 3, abs=1e-4)
            offset = float(visual.findtext("pose").split()[2])
            vertices.extend((k * x, k * y, k * z + offset) for x, y, z in _vertices(bundle / mesh.findtext("uri")))
        assert min(z for x, y, z in vertices) == 0
        assert max(z for x, y, z in vertices) == pytest.approx(figure.top, abs=0.002)
        assert max(abs(y) for x, y, z in vertices) <= figure.box.sy / 2 + 0.001
        left, right = (-sp.SIT_BACK * k, sp.SIT_FRONT * k) if figure.sits else (-sp.BODY_DEPTH / 2, sp.BODY_DEPTH / 2)
        assert min(x for x, y, z in vertices) >= left - 0.001
        assert max(x for x, y, z in vertices) <= right + 0.001
        if figure.sits:
            back = model.find("visual[@name='chair_back']")
            height = float(back.findtext("pose").split()[2])
            half = float(back.findtext("geometry/box/size").split()[2]) / 2
            assert height - half < LIDAR_Z < height + half
            assert min(x for x, y, z in vertices if z < 0.1) > 0.2 * k
        else:
            assert model.find("visual[@name='chair_back']") is None
            uri = model.findtext("visual[@name='clothes']/geometry/mesh/uri")
            assert _lidar_hits(bundle / uri, LIDAR_Z / k) == {-1, 1}


def test_restroom_plumber_has_a_cap_and_holds_an_open_wrench(bundle, figures):
    (plumber,) = (person for person in figures if person.room == "wc")
    assert not plumber.sits and sp.stage_mesh.OUTFIT_NAMES[plumber.look] == "plumber"
    assert plumber == _figure(sp.default_figures(close_up=True), plumber.name)
    link = _model(ET.parse(bundle / "normal.sdf"), plumber)
    uniform = _vertices(bundle / link.findtext("visual[@name='clothes']/geometry/mesh/uri"))
    hands = _vertices(bundle / link.findtext("visual[@name='hands']/geometry/mesh/uri"))
    # Козырёк выступает над глазами, верхняя головка ключа открыта между двумя губками.
    assert any(z > 1.60 and x > 0.15 for x, y, z in uniform)
    jaws = [y for x, y, z in uniform if x > 0.10 and y > 0.17 and z > 1.48]
    assert min(jaws) < 0.20 and max(jaws) > 0.25
    assert not any(0.21 < y < 0.24 for y in jaws)
    # Пальцы обхватывают рукоятку спереди и сзади.
    grip = [x for x, y, z in hands if 0.14 < y < 0.23 and 1.19 < z < 1.28]
    shaft = [x for x, y, z in uniform if 0.16 < y < 0.21 and 1.21 < z < 1.24 and x > 0.11]
    assert min(grip) < min(shaft) < max(shaft) < max(grip)


def _lidar_hits(obj, height):
    """Есть ли по обе стороны от оси треугольники, которые пересекает горизонтальная плоскость лидара."""
    points = _vertices(obj)
    hits = set()
    for line in obj.read_text().splitlines():
        if line.startswith("f "):
            triangle = [points[int(pair.split("/")[0]) - 1] for pair in line.split()[1:]]
            zs = [z for x, y, z in triangle]
            if min(zs) < height < max(zs):
                hits.add(math.copysign(1, sum(y for x, y, z in triangle)))
    return hits


def test_different_portraits_on_curved_heads_looking_along_positive_x(bundle, figures):
    root = ET.parse(bundle / "normal.sdf")
    assert len({f.portrait for f in figures}) == len(figures)
    portraits = set()
    for f in figures:
        uri = _model(root, f).findtext("visual[@name='head']/geometry/mesh/uri")
        obj = bundle / uri
        # Нос на передней стороне; центр лица выше подбородка и ниже лба.
        vertices = _vertices(obj)
        nose = max(vertices)
        assert nose[0] > 0.09 and abs(nose[1]) < 0.002
        assert -0.07 < nose[2] < -0.04
        uv = [tuple(map(float, line.split()[1:])) for line in obj.read_text().splitlines() if line.startswith("vt ")]
        u, v = uv[vertices.index(nose)]
        atlas = obj.read_text().splitlines()[0].split()[1]
        hands = bundle / _model(root, f).findtext("visual[@name='hands']/geometry/mesh/uri")
        assert hands.read_text().splitlines()[0] == f"mtllib {atlas}"
        cols, rows = {"hosts.mtl": (6, 3), "faces.mtl": (6, 4), "details.mtl": (3, 2), "plumber.mtl": (1, 1)}[atlas]
        tile = int(u * cols), int((1 - v) * rows)
        for line in hands.read_text().splitlines():
            if line.startswith("vt "):
                hu, hv = map(float, line.split()[1:])
                assert (int(hu * cols), int((1 - hv) * rows)) == tile
        portraits.add((atlas, *tile))
    assert len(portraits) == len(figures)


def test_close_up_keeps_cast_and_paths_but_brings_faces_into_view(figures, bundle):
    close = sp.default_figures(close_up=True)
    assert [(f.name, f.portrait, f.look) for f in close] == [(f.name, f.portrait, f.look) for f in figures]
    assert sp.check_figures(close) == []
    profile = yaml.safe_load((REPO / "docker/vision/config/hailo_models.yaml").read_text(encoding="utf-8"))
    threshold = profile["vision_face_node"]["min_face_px"]
    root = ET.parse(bundle / "close.sdf")
    focal = 640 / math.tan(sp.CAMERA_HFOV / 2)
    for room in bf.ROOMS:
        if room.id in sp.ROOMS_WITHOUT_VIEW:
            continue
        talker = next(f for f in close if f.room == room.id)
        assert talker.sits == (room.id != "wc")
        uri = _model(root, talker).findtext("visual[@name='head']/geometry/mesh/uri")
        # Поперечник сетки у глаз (без затылка и ушей). Это проекция, детектор проверяется отдельно.
        width = 2 * max(y for x, y, z in _vertices(bundle / uri) if x > 0.02 and abs(z) < 0.03)
        for pose in sp.stop_poses(bf.room_point(room)):
            distance = math.hypot(talker.x - pose.x, talker.y - pose.y) + abs(sp.CAMERA_X)
            assert focal * width * talker.scale / distance > threshold


def test_overlay_refuses_a_bad_place_and_a_second_pass(world_text, staged, figures):
    bad = [replace(figures[0], x=10.0, y=0.0), *figures[1:]]
    with pytest.raises(ValueError, match="стоит в коридоре"):
        sp.overlay(world_text, bad)
    with pytest.raises(ValueError, match="уже есть манекены"):
        sp.overlay(staged, figures)
    with pytest.raises(ValueError, match="</world>"):
        sp.overlay("<sdf/>", figures)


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
        "name": "person_hall_boss",
        "room": "hall",
        "role": "начальник",
        "x": 3.4,
        "y": 1.3,
        "yaw": figures[0].yaw,
        "height": figures[0].height,
        "sits": False,
        "look": "suit",
        "portrait": 0,
    }
    assert sum(row["sits"] for row in rows) == 13


def test_command_does_not_overwrite_the_source_world(tmp_path):
    copy = tmp_path / "building.sdf"
    copy.write_bytes(BUILDING.read_bytes())
    with pytest.raises(SystemExit, match="не переписываем"):
        sp.main(["--world", str(copy), "--out", str(copy)])
    assert copy.read_bytes() == BUILDING.read_bytes()
