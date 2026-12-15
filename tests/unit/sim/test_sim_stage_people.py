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

from rob_box_sim import building_floor as bf
from rob_box_sim import stage_people as sp
from rob_box_sim.geometry2d import ROBOT_FOOTPRINT, Box, Pose2D, clearance
from rob_box_sim.world_sdf import boxes_from_sdf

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
    assert len({figure.look.name for figure in figures}) == len(sp.LOOKS)
    assert len({figure.height for figure in figures}) == len(sp.HEIGHTS)
    in_room = [figure for figure in figures if figure.room == "aud_101"]
    assert len({(figure.look.name, figure.height) for figure in in_room}) == len(in_room)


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
            layouts.add(tuple((round(figure.x - room.x0, 2), round(abs(figure.y), 2), figure.sits) for figure in inside))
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


# ── кадр камеры робота ───────────────────────────────────────────────────────


def test_camera_numbers_are_those_of_the_robot_urdf():
    xacro = XACRO.read_text(encoding="utf-8")
    origin = re.search(r'<xacro:oak_d_camera name="camera" parent_link="base_link" origin_xyz="([-\d.]+) [-\d.]+ ([-\d.]+)"', xacro)
    wheel = re.search(r'<xacro:property name="wheel_radius" value="([\d.]+)"', xacro)
    assert float(origin.group(1)) == sp.CAMERA_X
    assert float(wheel.group(1)) + float(origin.group(2)) == pytest.approx(sp.CAMERA_Z)
    sensor = xacro[xacro.index('<sensor name="oak_rgb_sensor"'):]
    assert float(re.search(r"<horizontal_fov>([\d.]+)</horizontal_fov>", sensor).group(1)) == sp.CAMERA_HFOV
    width, height = re.search(r"SIM_CAMERA_WIDTH (\d+)\).*?SIM_CAMERA_HEIGHT (\d+)\)", sensor, re.S).groups()
    assert int(width) / int(height) == pytest.approx(sp.CAMERA_ASPECT)


def test_stop_tolerances_are_those_of_nav2():
    checker = yaml.safe_load(NAV2_PARAMS.read_text(encoding="utf-8"))["controller_server"]["ros__parameters"]["general_goal_checker"]
    assert checker["xy_goal_tolerance"] == sp.STOP_SHORT_M
    assert checker["yaw_goal_tolerance"] == sp.STOP_YAW_RAD


def test_robot_may_stop_short_of_the_point_and_turned_within_tolerance():
    point = bf.room_point(_room("room_201"))
    poses = sp.stop_poses(point)
    assert len(poses) == 9
    assert {round(math.hypot(pose.x - point.x, pose.y - point.y), 3) for pose in poses} == {
        0.0, sp.STOP_SHORT_M, 2 * sp.STOP_SHORT_M}
    assert {round(pose.yaw - point.yaw, 3) for pose in poses} == {-sp.STOP_YAW_RAD, 0.0, sp.STOP_YAW_RAD}
    assert all(pose.y <= point.y + 1e-9 for pose in poses)  # недоезд - со стороны двери, не вглубь комнаты


def _standing(x, y, height=1.72, sits=False):
    return sp.Figure("person_probe", "probe", "проба", x, y, math.pi, height, sp.LOOKS[0], sits)


def test_camera_sees_a_standing_person_only_from_a_distance():
    """Замер кадром сима 14.12.2026: с точки кабинета у ближнего манекена в кадре одни ноги. Камера на 0,57 м
    смотрит горизонтально, половина кадра по высоте - 19,7°: макушка 1,72 м входит в кадр с 3,4 м."""
    robot = Pose2D(0.0, 0.0, 0.0)
    assert sp.camera_blind_to(_standing(3.6, 0.0), robot, []) is None
    assert "выше кадра" in sp.camera_blind_to(_standing(2.5, 0.0), robot, [])
    # сидящий ниже: его видно с двух с половиной метров
    assert sp.camera_blind_to(_standing(2.5, 0.0, sits=True), robot, []) is None
    assert "выше кадра" in sp.camera_blind_to(_standing(1.5, 0.0, sits=True), robot, [])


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
    close = [replace(talker, y=point.y + 1.6) if figure is talker else figure for figure in figures]
    assert any("person_room_201_1" in problem and "не видит собеседника - макушка" in problem
               for problem in sp.view_problems(close))
    aside = [replace(talker, x=talker.x + 2.6, y=point.y + 2.0) if figure is talker else figure for figure in figures]
    assert any("person_room_201_1" in problem and "не видит собеседника" in problem for problem in sp.view_problems(aside))
    hidden = [replace(talker, x=30.5, y=6.0) if figure is talker else figure for figure in figures]  # за столом
    assert any("person_room_201_1" in problem for problem in sp.view_problems(hidden))


def test_room_without_people_and_boss_out_of_sight_are_reported(figures):
    empty = [figure for figure in figures if figure.room != "library"]
    assert "library: в кабинете нет манекена - камере робота не на кого смотреть" in sp.view_problems(empty)
    boss = _figure(figures, "person_hall_boss")
    behind = [replace(boss, x=-3.0, y=2.0) if figure is boss else figure for figure in figures]
    assert any("person_hall_boss: камера робота со старта стенда не видит его" in problem
               for problem in sp.view_problems(behind))


def test_place_out_of_the_camera_frame_stops_the_staging(world_text, figures):
    """Кадр камеры - часть проверки мест: мир, где собеседника не видно с точки кабинета, команда не напишет."""
    talker = _figure(figures, "person_room_201_1")
    point = bf.room_point(_room("room_201"))
    close = [replace(talker, y=point.y + 1.6) if figure is talker else figure for figure in figures]
    assert any("person_room_201_1" in problem and "не видит собеседника" in problem
               for problem in sp.check_figures(close))
    with pytest.raises(ValueError, match="не видит собеседника"):
        sp.overlay(world_text, close)


def test_rooms_where_nobody_can_stand_in_the_frame_are_named():
    """За точками лестницы и санузла сразу марш и кабинки: человека в 3,5 м прямо по курсу поставить негде."""
    assert sp.ROOMS_WITHOUT_VIEW == ("stairs", "wc")
    for room_id in sp.ROOMS_WITHOUT_VIEW:
        point = bf.room_point(_room(room_id))
        ahead = Pose2D(point.x + 3.5 * math.cos(point.yaw), point.y + 3.5 * math.sin(point.yaw))
        assert clearance(ahead, bf.floor_boxes(), ROBOT_FOOTPRINT) < 0, room_id


# ── модель и мир ─────────────────────────────────────────────────────────────


def test_staged_world_keeps_the_building_and_adds_one_box_per_figure(world_text, staged, figures):
    before = boxes_from_sdf(world_text)
    after = boxes_from_sdf(staged)
    assert after[: len(before)] == before
    added = after[len(before):]
    assert len(added) == len(figures)
    for figure, box in zip(figures, added):
        expected = figure.box
        assert box.name == f"{figure.name}::body::collision"
        assert (box.cx, box.cy) == pytest.approx((expected.cx, expected.cy), abs=1e-3)
        assert (box.sx, box.sy) == pytest.approx((expected.sx, expected.sy), abs=1e-3)
        assert box.height == pytest.approx(figure.top, abs=1e-3)  # верх коллизии - макушка
        assert box.yaw == pytest.approx(figure.yaw, abs=1e-3)


def test_standing_and_sitting_boxes():
    standing = sp.Figure("a", "r", "", 2.0, 3.0, 0.0, sp.REFERENCE_HEIGHT, sp.LOOKS[0])
    assert (standing.box.cx, standing.box.cy, standing.box.sx, standing.box.sy, standing.box.height) == (
        2.0, 3.0, sp.BODY_DEPTH, sp.BODY_WIDTH, sp.REFERENCE_HEIGHT)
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


def _visuals(staged, name):
    root = ET.fromstring(staged)
    model = root.find(f"world/model[@name='{name}']")
    out = {}
    for visual in model.findall("link/visual"):
        pose = [float(value) for value in visual.findtext("pose").split()]
        out[visual.get("name")] = (pose, visual.find("geometry")[0], visual.findtext("material/diffuse"))
    return out


def test_lidar_plane_crosses_every_figure(staged, figures):
    """gpu_lidar рендерит визуалы: на высоте луча у стоящего ноги, у сидящего спинка стула - иначе робот его не увидит."""
    for figure in figures:
        visuals = _visuals(staged, figure.name)
        if figure.sits:
            pose, geometry, _ = visuals["chair_back"]
            half = float(geometry.findtext("size").split()[2]) / 2
            assert pose[2] - half < LIDAR_Z < pose[2] + half, (figure.name, pose[2], half)
            continue
        for side in ("left", "right"):
            pose, geometry, _ = visuals[f"leg_{side}"]
            assert geometry.tag == "cylinder"
            half = float(geometry.findtext("length")) / 2
            assert pose[2] - half < LIDAR_Z < pose[2] + half, (figure.name, pose[2], half)


def test_top_of_the_head_is_the_top_of_the_figure(staged, figures):
    sitting = next(figure for figure in figures if figure.sits)
    for figure in (figures[0], _figure(figures, "person_aud_101_1"), sitting):
        pose, geometry, _ = _visuals(staged, figure.name)["head"]
        radii = [float(value) for value in geometry.findtext("radii").split()]
        assert pose[2] + radii[2] == pytest.approx(figure.top, abs=2e-3)
    assert sitting.top == pytest.approx(sp.SIT_TOP * sitting.height / sp.REFERENCE_HEIGHT, abs=1e-4)


def test_sitting_figure_sits_on_a_chair_with_knees_forward(staged, figures):
    sitting = next(figure for figure in figures if figure.sits)
    visuals = _visuals(staged, sitting.name)
    assert {"chair_seat", "chair_back", "thigh_left", "thigh_right"} <= set(visuals)
    thigh, shin, torso = visuals["thigh_left"][0], visuals["leg_left"][0], visuals["torso"][0]
    assert thigh[4] == pytest.approx(math.pi / 2, abs=1e-3)  # бедро лежит вдоль взгляда
    assert shin[0] > thigh[0] > torso[0] == 0.0  # голень впереди бедра, бедро впереди торса
    assert visuals["chair_back"][0][0] < 0  # спинка стула за спиной
    standing = next(figure for figure in figures if not figure.sits)
    assert not {"chair_seat", "chair_back", "thigh_left"} & set(_visuals(staged, standing.name))


def test_coat_is_worn_only_by_standing_looks_with_a_coat(staged, figures):
    with_coat = {figure.name for figure in figures if "coat" in _visuals(staged, figure.name)}
    assert with_coat == {figure.name for figure in figures if figure.look.coat and not figure.sits}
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
        "name": "person_hall_boss", "room": "hall", "role": "начальник", "x": 3.4, "y": 1.3,
        "yaw": figures[0].yaw, "height": figures[0].height, "sits": False, "look": figures[0].look.name,
    }
    assert sum(row["sits"] for row in rows) == 13


def test_command_does_not_overwrite_the_source_world(tmp_path):
    copy = tmp_path / "building.sdf"
    copy.write_bytes(BUILDING.read_bytes())
    with pytest.raises(SystemExit, match="не переписываем"):
        sp.main(["--world", str(copy), "--out", str(copy)])
    assert copy.read_bytes() == BUILDING.read_bytes()
