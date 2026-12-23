"""Мир building (#4468): этаж учебного корпуса и точки-кабинеты.

Геометрия проверяется по коробкам, прочитанным обратно из SDF (то, что увидит Gazebo), а точки — по
файлу building.goals.yaml (то, что прочтут nav_bench и route.py). ROS не нужен.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from collections import deque
from pathlib import Path

import pytest
import yaml
from rob_box_core.object_classes import STATIC_INANIMATE_CLASSES

from rob_box_sim import building_floor as bf
from rob_box_sim import worlds_catalog as wc
from rob_box_sim.geometry2d import ROBOT_BODY_BOTTOM_Z, ROBOT_FOOTPRINT, Footprint, Pose2D, clearance
from rob_box_sim.grid_to_sdf import NAV_CENTER_CLEARANCE, center_clearance
from rob_box_sim.world_sdf import check_color, load_world_boxes, render_world

REPO = Path(__file__).resolve().parents[3]
WORLDS = REPO / "src" / "rob_box_sim" / "worlds"
PADDING = 0.03  # footprint_padding Nav2 (docker/main/config/nav2/nav2_params.yaml)
LIDAR_Z = 0.1143 + 0.4765  # rob_box.xacro: base_link над полом + лидар над base_link
RES = 0.05


@pytest.fixture(scope="module")
def boxes():
    return load_world_boxes(WORLDS / "building.sdf")


@pytest.fixture(scope="module")
def points():
    doc = yaml.safe_load((WORLDS / "building.goals.yaml").read_text(encoding="utf-8"))
    return doc["goals"]


def test_committed_goals_equal_generator():
    committed = (WORLDS / "building.goals.yaml").read_text(encoding="utf-8").replace("\r\n", "\n")
    assert committed == wc.CATALOG["building"].goals, f"перегенерируй: python3 -m rob_box_sim.worlds_catalog {WORLDS}"


def test_sdf_parses_and_every_box_has_collision(boxes):
    root = ET.fromstring((WORLDS / "building.sdf").read_text(encoding="utf-8"))
    walls = root.find("world/model[@name='building_walls']")
    assert walls is not None
    collisions = walls.findall("link/collision")
    visuals = walls.findall("link/visual")
    assert len(collisions) == len(visuals) == len(bf.floor_boxes()) == len(boxes)
    assert all(c.find("geometry/box/size") is not None for c in collisions)


def test_wall_constants_match_other_worlds():
    assert (bf.WALL_T, bf.WALL_H) == (wc.WALL_T, wc.WALL_H)


def test_floor_size_and_room_count(boxes):
    xs = [b.cx - b.sx / 2 for b in boxes] + [b.cx + b.sx / 2 for b in boxes]
    ys = [b.cy - b.sy / 2 for b in boxes] + [b.cy + b.sy / 2 for b in boxes]
    long_side = bf.X_EAST - bf.X_WEST
    assert 40 <= long_side <= 60
    assert max(xs) - min(xs) == pytest.approx(bf.X_EAST - bf.VESTIBULE_X0 + bf.WALL_T)
    assert max(ys) - min(ys) == pytest.approx(2 * bf.Y_OUT + bf.WALL_T)
    assert 10 <= len(bf.ROOMS) <= 20
    assert len({r.id for r in bf.ROOMS}) == len({r.label for r in bf.ROOMS}) == len(bf.ROOMS)


@pytest.mark.parametrize("side", ["north", "south"])
def test_rooms_tile_the_row_without_gaps(side):
    rooms = sorted((r for r in bf.ROOMS if r.side == side), key=lambda r: r.x0)
    assert rooms[0].x0 == bf.CORRIDOR_X0 and rooms[-1].x1 == bf.X_EAST
    for a, b in zip(rooms, rooms[1:]):
        assert a.x1 == b.x0, (a.id, b.id)


def _span_at(boxes, door: bf.Door) -> float:
    """Ширина просвета в стене двери по коробкам SDF: ближайшие коробки слева и справа от центра проёма."""
    along, across, size_along, size_across = ("cx", "cy", "sx", "sy") if door.axis == "x" else ("cy", "cx", "sy", "sx")
    spans = [
        (getattr(b, along) - getattr(b, size_along) / 2, getattr(b, along) + getattr(b, size_along) / 2)
        for b in boxes
        if abs(getattr(b, across) - door.at) < getattr(b, size_across) / 2
    ]
    c = door.center
    assert all(not (lo < c < hi) for lo, hi in spans), f"{door.name}: проём закрыт коробкой"
    left = max(hi for lo, hi in spans if hi <= c)
    right = min(lo for lo, hi in spans if lo >= c)
    return right - left


def test_every_door_is_at_least_min_width_in_sdf(boxes):
    doors = bf.all_doors()
    assert len(doors) == sum(len(r.doors) for r in bf.ROOMS) + 1
    for door in doors:
        width = _span_at(boxes, door)
        assert width >= bf.MIN_DOOR - 1e-6, (door.name, width)
        assert width == pytest.approx(door.width, abs=1e-6), door.name


def test_narrow_door_is_rejected():
    room = bf.Room("x", "x", "north", 0.0, 4.0, ((0.5, 0.9),))
    with pytest.raises(ValueError, match="уже"):
        bf.room_doors(room)


def test_furniture_is_above_lidar_plane(boxes):
    furniture = [b for b in boxes if min(b.sx, b.sy) > bf.WALL_T + 1e-6]
    assert furniture
    assert all(b.height >= bf.FURNITURE_MIN_H > LIDAR_Z for b in furniture)


def test_east_wing_repeats_every_4_m(boxes):
    """Похожие места: x 28..48 — пять одинаковых пар кабинетов, коридор между ними неразличим."""

    def window(k: int) -> list[tuple]:
        x0 = 28.0 + 4.0 * k
        return sorted(
            (round(b.cx - x0, 3), round(b.cy, 3), round(b.sx, 3), round(b.sy, 3), b.height)
            for b in boxes
            if x0 <= b.cx < x0 + 4.0 and b.sx < 4.5
        )

    first = window(0)
    assert len(first) >= 8  # перегородки, куски стен коридора, мебель двух кабинетов
    for k in range(1, 5):
        assert window(k) == first, k


def _padded(fp: Footprint, pad: float) -> Footprint:
    return Footprint(fp.x_min - pad, fp.x_max + pad, fp.y_min - pad, fp.y_max + pad)


def test_points_are_free_for_padded_footprint_at_any_yaw(boxes, points):
    fp = _padded(ROBOT_FOOTPRINT, PADDING)
    assert len(points) == len(bf.ROOMS) + len(bf.EXTRA_POINTS)
    for p in points:
        assert center_clearance(Pose2D(p["x"], p["y"]), boxes) >= NAV_CENTER_CLEARANCE, p["name"]
        for k in range(16):
            yaw = k * math.pi / 8
            assert clearance(Pose2D(p["x"], p["y"], yaw), boxes, fp) > 0, (p["name"], yaw)


def _free_cells(boxes, radius: float, bounds=(-9.0, 53.0, -8.5, 8.5)):
    """Сетка RES: клетка свободна, если её центр дальше ``radius`` от всех коробок (эрозия на радиус)."""
    x0, x1, y0, y1 = bounds
    nx, ny = int(round((x1 - x0) / RES)), int(round((y1 - y0) / RES))
    blocked = bytearray(nx * ny)
    for b in boxes:
        if b.height < ROBOT_BODY_BOTTOM_Z:
            continue
        assert abs(math.sin(b.yaw)) < 1e-9
        bx0, bx1, by0, by1 = b.cx - b.sx / 2, b.cx + b.sx / 2, b.cy - b.sy / 2, b.cy + b.sy / 2
        i0, i1 = max(0, int((bx0 - radius - x0) / RES)), min(nx, int((bx1 + radius - x0) / RES) + 1)
        j0, j1 = max(0, int((by0 - radius - y0) / RES)), min(ny, int((by1 + radius - y0) / RES) + 1)
        for i in range(i0, i1):
            cx = x0 + (i + 0.5) * RES
            dx = max(bx0 - cx, 0.0, cx - bx1)
            for j in range(j0, j1):
                cy = y0 + (j + 0.5) * RES
                dy = max(by0 - cy, 0.0, cy - by1)
                if dx * dx + dy * dy < radius * radius:
                    blocked[i * ny + j] = 1
    return blocked, (x0, y0, nx, ny)


def _reachable(boxes, radius: float):
    blocked, (x0, y0, nx, ny) = _free_cells(boxes, radius)

    def cell(x, y):
        return int((x - x0) / RES), int((y - y0) / RES)

    start = cell(0.0, 0.0)
    assert not blocked[start[0] * ny + start[1]]
    seen = bytearray(nx * ny)
    seen[start[0] * ny + start[1]] = 1
    queue = deque([start])
    while queue:
        i, j = queue.popleft()
        for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if 0 <= a < nx and 0 <= b < ny and not seen[a * ny + b] and not blocked[a * ny + b]:
                seen[a * ny + b] = 1
                queue.append((a, b))
    return seen, cell, (nx, ny)


@pytest.fixture(scope="module")
def reach(boxes):
    # Эрозия на полуширину корпуса + padding: центр робота, едущего вдоль прохода, не ближе к стене.
    return _reachable(boxes, ROBOT_FOOTPRINT.y_max + PADDING)


def test_every_point_reachable_from_spawn(reach, points):
    seen, cell, (_, ny) = reach
    for p in points:
        i, j = cell(p["x"], p["y"])
        assert seen[i * ny + j], p["name"]


def test_floor_is_closed(reach):
    """Из этажа наружу не выехать: свободная область не касается края сетки."""
    seen, _, (nx, ny) = reach
    border = [(0, j) for j in range(ny)] + [(nx - 1, j) for j in range(ny)]
    border += [(i, 0) for i in range(nx)] + [(i, ny - 1) for i in range(nx)]
    assert not any(seen[i * ny + j] for i, j in border)


def test_bfs_sees_doors_too_wide_robot_stays_in_corridor(boxes, points):
    """Контроль самого теста: робот шире самой узкой двери (0.95) в кабинеты с ней не попадает."""
    seen, cell, (_, ny) = _reachable(boxes, bf.MIN_DOOR / 2 + 0.02)
    narrow = {r.id for r in bf.ROOMS if min(w for _, w in r.doors) < bf.MIN_DOOR + 0.02}
    assert narrow == {"dept_103", "wc"}
    for p in points:
        i, j = cell(p["x"], p["y"])
        if p["name"] in narrow:
            assert not seen[i * ny + j], p["name"]
    i, j = cell(50.5, 0.0)
    assert seen[i * ny + j]  # коридор 2.2 м проходим и для такого робота


def test_world_to_map_from_other_spawn():
    spawn = Pose2D(2.0, 1.0, math.pi / 2)
    at_spawn = bf.world_to_map(bf.NamedPoint("s", "s", 2.0, 1.0, math.pi / 2), spawn)
    assert (at_spawn.x, at_spawn.y, at_spawn.yaw) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
    ahead = bf.world_to_map(bf.NamedPoint("a", "a", 2.0, 3.0, math.pi / 2), spawn)
    assert (ahead.x, ahead.y) == pytest.approx((2.0, 0.0), abs=1e-9)  # 2 м вперёд по оси робота


def test_goals_file_feeds_nav_bench_scenario():
    from rob_box_sim.nav_bench import load_scenario

    sc = load_scenario(REPO / "src" / "rob_box_sim" / "scenarios" / "baseline.yaml", "building", WORLDS)
    assert [g["name"] for g in sc["goals"]] == [p.name for p in bf.named_points()]
    assert sc["stop_on_failure"] is False


def test_route_py_reads_goals_file_in_degrees():
    """scripts/hil/video/route.py без ROS: функция load_goals из исходника читает файл точек мира."""
    import ast

    src = (REPO / "scripts" / "hil" / "video" / "route.py").read_text(encoding="utf-8")
    fn = next(n for n in ast.parse(src).body if isinstance(n, ast.FunctionDef) and n.name == "load_goals")
    ns: dict = {"math": math}
    exec(compile(ast.Module(body=[fn], type_ignores=[]), "route.py", "exec"), ns)  # noqa: S102
    goals = ns["load_goals"](WORLDS / "building.goals.yaml")
    by_name = {g[0]: g for g in goals}
    assert by_name["aud_101"] == ("aud_101", 5.6, 2.6, 90.0)
    assert by_name["entrance"] == ("entrance", -7.0, 0.0, 180.0)
    assert [g[0] for g in goals] == [p.name for p in bf.named_points()]


# Старые Depot-цели западнее внешней грани map x=−4.8398 (issue #4694; R7 — depot4694_plugin_20261117T2027Z).
_DEPOT_WEST_WALL_MAP_X = -4.8398
_OLD_DEPOT_OUTSIDE = {
    "M1": (-6.0, 4.0),
    "M4": (-6.0, -4.5),
    "R3": (-9.0, 4.0),
    "R4": (-9.0, -4.5),
    "R7": (-10.5, 0.0),
}


def _route_goals_tuples():
    """Кортежи GOALS из scripts/hil/video/route.py без импорта ROS."""
    import ast

    src = (REPO / "scripts" / "hil" / "video" / "route.py").read_text(encoding="utf-8")
    tree = ast.parse(src)
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(getattr(t, "id", None) == "GOALS" for t in node.targets):
            return ast.literal_eval(node.value)
    raise AssertionError("GOALS не найден в route.py")


def test_depot_goals_east_of_west_wall():
    """Цели Depot восточнее сплошной западной стены; бывшие наружные не на старых точках."""
    tuples = _route_goals_tuples()
    goals = {name: (x, y, yaw) for name, x, y, yaw in tuples}
    for name, x, _y, _yaw in tuples:
        assert x > _DEPOT_WEST_WALL_MAP_X, name
    for name, (old_x, old_y) in _OLD_DEPOT_OUTSIDE.items():
        x, y, _yaw = goals[name]
        assert x > -4.0, name
        assert (x, y) != (old_x, old_y), name


# ------------------------------------------------------------------------------------------- палитра этажа (#5682)
# Оператор смотрит на этаж камерой сима с мостика шлема. Палитра обязана помогать глазу и не трогать геометрию:
# gpu_lidar рендерит визуалы, сдвинутый или лишний визуал изменил бы сканы.


def _without_materials(text: str) -> str:
    root = ET.fromstring(text)
    for parent in root.iter():
        for child in list(parent):
            if child.tag == "material":
                parent.remove(child)
    return ET.tostring(root, encoding="unicode")


def _luma(color: str) -> float:
    red, green, blue, _ = (float(value) for value in color.split())
    return 0.2126 * red + 0.7152 * green + 0.0722 * blue


def test_palette_names_every_box_and_nothing_else():
    assert set(bf.box_colors()) == {box.name for box in bf.floor_boxes()}
    for color in list(bf.box_colors().values()) + [bf.FLOOR_COLOR]:
        check_color(color)


def test_palette_changes_materials_and_nothing_else():
    """Тот же этаж без палитры отличается от файла мира только материалами."""
    plain = wc.World(
        "building",
        bf.description(),
        tuple(bf.floor_boxes()),
        single_link=True,
        ambient=bf.SCENE_AMBIENT,
        background=bf.SCENE_BACKGROUND,
    ).sdf()
    committed = (WORLDS / "building.sdf").read_text(encoding="utf-8")
    assert plain != committed
    assert _without_materials(plain) == _without_materials(committed)


def test_scene_light_and_sky_are_set_for_the_building_only():
    """Солнце мира светит сверху: без рассеянного света стены в кадре почти чёрные. Остальные миры — как были."""
    scene = ET.fromstring((WORLDS / "building.sdf").read_text(encoding="utf-8")).find("world/scene")
    assert scene is not None
    assert scene.find("ambient").text == bf.SCENE_AMBIENT
    assert scene.find("background").text == bf.SCENE_BACKGROUND
    for name, world in wc.CATALOG.items():
        if name != "building":
            assert "<scene>" not in world.sdf(), name
            assert (world.colors, world.ambient, world.background) == (None, None, None), name


def test_every_visual_is_exactly_its_collision_box():
    link = ET.fromstring((WORLDS / "building.sdf").read_text(encoding="utf-8")).find(
        "world/model[@name='building_walls']/link"
    )
    collisions = [(c.find("pose").text, c.find("geometry/box/size").text) for c in link.findall("collision")]
    visuals = [(v.find("pose").text, v.find("geometry/box/size").text) for v in link.findall("visual")]
    assert visuals == collisions


def test_floor_is_darker_than_any_wall():
    """Линия, где стена встаёт на пол, — главная опора глазу: пол заметно темнее стен."""
    colors = bf.box_colors()
    walls = {colors[box.name] for box in bf._shell() + bf._corridor_walls() + bf._partitions()}
    assert _luma(bf.FLOOR_COLOR) < min(_luma(color) for color in walls) - 0.2
    ground = ET.fromstring((WORLDS / "building.sdf").read_text(encoding="utf-8")).find(
        "world/model[@name='ground_plane']/link/visual/material"
    )
    assert ground.find("ambient").text == ground.find("diffuse").text == bf.FLOOR_COLOR


def test_corridor_sides_and_wings_are_told_apart_by_colour():
    """Север тёплый, юг холодный — видно, куда смотрит робот; у крыльев свой тон."""
    colors = bf.box_colors()
    north = {colors[box.name] for box in bf._corridor_walls() if box.cy > 0}
    south = {colors[box.name] for box in bf._corridor_walls() if box.cy < 0}
    assert len(north) == len(south) == 2 and not north & south
    for red, _, blue, _ in (tuple(float(value) for value in color.split()) for color in north):
        assert red > blue + 0.2
    for red, _, blue, _ in (tuple(float(value) for value in color.split()) for color in south):
        assert blue > red
    west = {colors[box.name] for box in bf._corridor_walls() if box.cx < bf.WING_SPLIT_X}
    east = {colors[box.name] for box in bf._corridor_walls() if box.cx >= bf.WING_SPLIT_X}
    assert not west & east


def test_east_wing_rooms_stay_alike_in_colour():
    """Похожие места остаются похожими и для глаза: мебель двенадцати кабинетов одного цвета."""
    colors = bf.box_colors()
    east = [room for room in bf.ROOMS if room.id.startswith("room_2")]
    assert len(east) == 12
    per_room = {tuple(colors[box.name] for box in bf.room_items(room)) for room in east}
    assert len(per_room) == 1


def test_furniture_is_named_as_the_detector_names_it():
    """Слой карты берёт не всё, что находит детектор: мебель этажа — из того, что берёт (#4369)."""
    assert set(bf.ITEM_CLASSES.values()) <= set(STATIC_INANIMATE_CLASSES)
    classes = bf.item_classes()
    assert classes.keys() <= {box.name for box in bf.floor_boxes()}
    assert classes["room_203_desk"] == classes["aud_101_desks_2"] == "dining table"
    assert "room_203_cabinet" not in classes


def test_new_furniture_kind_must_get_a_colour():
    with pytest.raises(ValueError, match="ITEM_COLORS"):
        bf._item_color("aquarium_1")


@pytest.mark.parametrize("color", ["1.2 0 0 1", "0.5 0.5 0.5", "red", "0.5,0.5,0.5,1", "-0.1 0 0 1", ""])
def test_malformed_colour_is_rejected(color):
    with pytest.raises(ValueError):
        check_color(color)
    box = bf.floor_boxes()[0]
    with pytest.raises(ValueError):
        render_world("w", [box], "описание", colors={box.name: color})


def test_palette_for_a_missing_box_is_rejected():
    box = bf.floor_boxes()[0]
    with pytest.raises(ValueError, match="которых нет"):
        render_world("w", [box], "описание", colors={"нет_такой_коробки": "0 0 0 1"})
