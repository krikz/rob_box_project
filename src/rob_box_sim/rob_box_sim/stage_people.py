"""Люди на этаже для съёмки (#5773): манекены в кабинетах и холле мира ``building``.

Ролик с этажа снимается камерой сима, и в кадре нужны «жители»: преподаватель у доски, студенты между партами,
вахтёр за стойкой. Манекен - статическая модель Gazebo: фигура из примитивов (ноги, торс, руки, голова) и одна
коробка-коллизия. gpu_lidar рендерит визуалы, поэтому робот видит манекен лидаром как человека: на высоте луча
(0,59 м над полом) - две ноги или подол, и объезжает его, как объезжал бы стоящего человека.

Исходный ``building.sdf`` не меняется. Этаж с людьми - КОПИЯ мира (:func:`overlay`), её пишет сюда же, в
``worlds/local/`` (не в git), команда::

    python3 -m rob_box_sim.stage_people --world src/rob_box_sim/worlds/building.sdf \
        --out src/rob_box_sim/worlds/local/building_people.sdf --list people.json

Имя мира внутри файла остаётся ``building``: сервисы ``/world/building/...`` и точки ``building.goals.yaml`` те же.
Карты стенда сняты без манекенов - это проверяется стендом, а не здесь (#5773).

Места манекенов - данные (:data:`ROOM_SPOTS`, :data:`HALL_SPOTS`), в системе комнаты, как мебель в
``building_floor.Item``: ``u`` - вдоль коридора от оси западной стены комнаты, ``v`` - вглубь от оси стены коридора.
Что место годится, проверяет :func:`check_figures`: манекен не стоит в мебели и стене, не занимает точку кабинета и
не перекрывает путь от двери к точке. ROS не нужен.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Sequence

from rob_box_sim import building_floor as bf
from rob_box_sim.geometry2d import Box, signed_distance
from rob_box_sim.world_sdf import check_color

Point = tuple[float, float]

#: Рост манекена, по которому заданы размеры частей тела ниже, м (макушка).
REFERENCE_HEIGHT = 1.745
#: Коллизия манекена в плане: глубина (вдоль взгляда) и ширина в плечах с руками, м.
BODY_DEPTH = 0.36
BODY_WIDTH = 0.56

#: Манекен не ближе этого к точке кабинета (центр манекена - точка), м. Робот на точке разворачивается на месте:
#: описанный радиус 0,43 м и стоп сторожа близости 0,20 м (``coverage_plan``), плюс половина ширины манекена 0,28 м
#: и запас.
POINT_CLEARANCE = 1.2
#: Манекен не ближе этого к пути «дверь -> точка кабинета» и к проходам холла (центр манекена - ось пути), м.
PATH_CLEARANCE = 0.9
#: Зазор коллизии манекена до стен и мебели, м.
BOX_CLEARANCE = 0.12
#: Зазор между коллизиями двух манекенов, м.
PAIR_CLEARANCE = 0.15

SHOE_COLOR = "0.12 0.1 0.1 1"
EYE_COLOR = "0.08 0.08 0.1 1"


@dataclass(frozen=True)
class Look:
    """Одежда и внешность манекена: цвета визуалов. ``coat`` - длинная одежда, подол закрывает ноги до колен."""

    name: str
    top: str
    bottom: str
    skin: str
    hair: str
    coat: bool = False


LOOKS: tuple[Look, ...] = (
    Look("red_shirt", "0.82 0.16 0.14 1", "0.16 0.2 0.42 1", "0.96 0.8 0.67 1", "0.2 0.12 0.06 1"),
    Look("blue_coat", "0.15 0.35 0.75 1", "0.2 0.2 0.22 1", "0.9 0.72 0.58 1", "0.1 0.08 0.07 1", coat=True),
    Look("green_shirt", "0.2 0.62 0.3 1", "0.35 0.28 0.2 1", "0.98 0.84 0.72 1", "0.78 0.62 0.3 1"),
    Look("yellow_shirt", "0.95 0.78 0.15 1", "0.25 0.25 0.3 1", "0.62 0.44 0.32 1", "0.08 0.06 0.05 1"),
    Look("white_coat", "0.95 0.95 0.97 1", "0.3 0.32 0.4 1", "0.95 0.78 0.66 1", "0.55 0.3 0.12 1", coat=True),
    Look("purple_shirt", "0.55 0.25 0.7 1", "0.14 0.14 0.16 1", "0.88 0.68 0.52 1", "0.3 0.3 0.32 1"),
    Look("orange_shirt", "0.95 0.5 0.12 1", "0.2 0.3 0.25 1", "0.97 0.82 0.7 1", "0.6 0.6 0.62 1"),
    Look("teal_coat", "0.1 0.55 0.58 1", "0.18 0.18 0.2 1", "0.7 0.5 0.38 1", "0.12 0.1 0.08 1", coat=True),
)
#: Рост по кругу, м: люди на этаже не одного роста.
HEIGHTS: tuple[float, ...] = (1.72, 1.64, 1.8, 1.68, 1.76, 1.6, 1.84, 1.7)


@dataclass(frozen=True)
class Spot:
    """Место манекена в системе комнаты (``u``, ``v`` - как у мебели) и куда он смотрит.

    ``faces`` - точка в той же системе, к которой повёрнуто лицо; ``None`` - на точку кабинета (на гостя).
    """

    u: float
    v: float
    role: str
    faces: Optional[Point] = None


@dataclass(frozen=True)
class HallSpot:
    """Место манекена в холле, координаты мира. ``faces`` - точка мира, к которой повёрнуто лицо."""

    key: str
    x: float
    y: float
    role: str
    faces: Point


@dataclass(frozen=True)
class Figure:
    """Манекен в мире: поза (x, y, yaw) - центр на полу и направление взгляда."""

    name: str
    room: str
    role: str
    x: float
    y: float
    yaw: float
    height: float
    look: Look

    @property
    def box(self) -> Box:
        return Box(self.name, self.x, self.y, BODY_DEPTH, BODY_WIDTH, self.height, self.yaw)


def _east_spots(index: int) -> tuple[Spot, ...]:
    """Двенадцать одинаковых кабинетов восточного крыла: три расстановки по кругу, чтобы комнаты различались."""
    host = Spot(2.5, 3.9, "хозяин кабинета")
    if index % 3 == 0:
        return (host,)
    if index % 3 == 1:
        return (host, Spot(3.2, 1.7, "посетитель", faces=(2.5, 3.9)))
    return (Spot(2.0, 5.15, "сотрудник у шкафа", faces=(2.0, 6.3)), Spot(1.0, 3.9, "сотрудник"))


ROOM_SPOTS: dict[str, tuple[Spot, ...]] = {
    # Две двери: полоса между стеной коридора и партами - проход от двери к двери, манекенов в ней нет.
    "aud_101": (
        Spot(0.75, 2.9, "преподаватель"),
        Spot(2.5, 3.6, "студент", faces=(2.5, 0.0)),
        Spot(4.0, 3.6, "студент", faces=(4.0, 0.0)),
        Spot(5.5, 3.6, "студент", faces=(5.5, 0.0)),
    ),
    "aud_102": (
        Spot(4.2, 1.5, "преподаватель"),
        Spot(2.6, 3.8, "студент", faces=(4.2, 1.5)),
        Spot(4.4, 3.8, "студент", faces=(4.2, 1.5)),
    ),
    "dept_103": (
        Spot(3.8, 3.9, "заведующий кафедрой"),
        Spot(2.4, 5.15, "лаборант у шкафа", faces=(2.4, 6.3)),
    ),
    "stairs": (Spot(3.3, 1.2, "человек у лестницы"),),
    "canteen": (
        Spot(1.1, 5.6, "повар"),
        Spot(4.0, 3.9, "посетитель столовой", faces=(3.0, 3.0)),
        Spot(6.0, 3.9, "посетитель столовой", faces=(7.0, 4.8)),
    ),
    "dean": (
        Spot(3.2, 4.6, "декан"),
        Spot(1.1, 4.3, "секретарь"),
    ),
    "library": (
        Spot(1.2, 3.6, "библиотекарь"),
        Spot(3.3, 3.2, "читатель", faces=(4.0, 3.2)),
    ),
    "wc": (Spot(3.4, 1.25, "человек у раковины", faces=(3.4, 2.0)),),
    **{room.id: _east_spots(index) for index, room in enumerate(r for r in bf.ROOMS if r.id.startswith("room_"))},
}

HALL_SPOTS: tuple[HallSpot, ...] = (
    HallSpot("boss", 1.7, 1.5, "начальник", faces=(0.0, 0.0)),
    HallSpot("guard", -2.0, -6.6, "вахтёр", faces=(-2.0, 0.0)),
    HallSpot("reader", 2.0, 5.45, "человек у стенда", faces=(2.0, 6.2)),
)

#: Проходы холла (оси, координаты мира): вход - холл - коридор и холл - вахта.
HALL_PATHS: tuple[tuple[Point, ...], ...] = (
    ((-7.0, 0.0), (bf.CORRIDOR_X0, 0.0)),
    ((0.0, 0.0), (-2.0, -4.2)),
)


def _room_xy(room: bf.Room, u: float, v: float) -> Point:
    sign = 1.0 if room.side == "north" else -1.0
    return room.x0 + u, sign * (bf.CORRIDOR_AXIS + v)


def _yaw_towards(src: Point, dst: Point) -> float:
    if math.hypot(dst[0] - src[0], dst[1] - src[1]) < 1e-6:
        raise ValueError(f"манекен в {src} смотрит сам на себя")
    return math.atan2(dst[1] - src[1], dst[0] - src[0])


def default_figures() -> list[Figure]:
    """Манекены этажа по :data:`ROOM_SPOTS` и :data:`HALL_SPOTS`. Внешность и рост - по кругу, порядок постоянный."""
    rooms = {room.id: room for room in bf.ROOMS}
    unknown = sorted(set(ROOM_SPOTS) - set(rooms))
    if unknown:
        raise ValueError(f"манекены в комнатах, которых нет на этаже: {', '.join(unknown)}")
    figures: list[Figure] = []

    def add(name: str, room: str, role: str, at: Point, faces: Point) -> None:
        index = len(figures)
        figures.append(
            Figure(
                name,
                room,
                role,
                round(at[0], 3),
                round(at[1], 3),
                round(_yaw_towards(at, faces), 4),
                HEIGHTS[index % len(HEIGHTS)],
                LOOKS[index % len(LOOKS)],
            )
        )

    for spot in HALL_SPOTS:
        add(f"person_hall_{spot.key}", "hall", spot.role, (spot.x, spot.y), spot.faces)
    for room in bf.ROOMS:
        point = bf.room_point(room)
        for number, spot in enumerate(ROOM_SPOTS.get(room.id, ()), start=1):
            at = _room_xy(room, spot.u, spot.v)
            faces = (point.x, point.y) if spot.faces is None else _room_xy(room, *spot.faces)
            add(f"person_{room.id}_{number}", room.id, spot.role, at, faces)
    return figures


def _to_polyline(point: Point, line: Sequence[Point]) -> float:
    best = math.inf
    for (ax, ay), (bx, by) in zip(line, line[1:]):
        dx, dy = bx - ax, by - ay
        length2 = dx * dx + dy * dy
        t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((point[0] - ax) * dx + (point[1] - ay) * dy) / length2))
        best = min(best, math.hypot(point[0] - ax - t * dx, point[1] - ay - t * dy))
    return best


def entry_paths() -> list[tuple[str, tuple[Point, ...]]]:
    """Оси путей, которые манекены не занимают: от каждой двери кабинета вглубь и к точке кабинета, проходы холла.

    В кабинете с двумя дверями робот может войти в любую, поэтому путь к точке идёт от обеих.
    """
    paths: list[tuple[str, tuple[Point, ...]]] = [(f"холл {index + 1}", line) for index, line in enumerate(HALL_PATHS)]
    for room in bf.ROOMS:
        point = bf.room_point(room)
        for door in bf.room_doors(room):
            paths.append((door.name, ((door.center, door.at), (door.center, point.y), (point.x, point.y))))
    return paths


def check_figures(figures: Sequence[Figure], boxes: Optional[Sequence[Box]] = None) -> list[str]:
    """Что не так с местами манекенов: пустой список - все места годятся.

    ``boxes`` - стены и мебель этажа (по умолчанию ``building_floor.floor_boxes``).
    """
    boxes = bf.floor_boxes() if boxes is None else boxes
    points = bf.named_points()
    paths = entry_paths()
    problems: list[str] = []
    names = [figure.name for figure in figures]
    if len(set(names)) != len(names):
        problems.append("имена манекенов повторяются")
    for figure in figures:
        corners = figure.box.corners()
        for box in boxes:
            if abs(box.cx - figure.x) > 8.0 + box.sx / 2 or abs(box.cy - figure.y) > 8.0 + box.sy / 2:
                continue
            gap = signed_distance(corners, box.corners())
            if gap < BOX_CLEARANCE:
                problems.append(f"{figure.name}: до {box.name} {gap:.2f} м, нужно не меньше {BOX_CLEARANCE}")
        for point in points:
            distance = math.hypot(point.x - figure.x, point.y - figure.y)
            if distance < POINT_CLEARANCE:
                problems.append(f"{figure.name}: до точки «{point.label}» {distance:.2f} м, нужно {POINT_CLEARANCE}")
        for name, line in paths:
            distance = _to_polyline((figure.x, figure.y), line)
            if distance < PATH_CLEARANCE:
                problems.append(f"{figure.name}: до пути {name} {distance:.2f} м, нужно {PATH_CLEARANCE}")
        if figure.x >= bf.CORRIDOR_X0 and abs(figure.y) < bf.CORRIDOR_AXIS:
            problems.append(f"{figure.name}: стоит в коридоре")
    for index, first in enumerate(figures):
        for second in figures[index + 1:]:
            if math.hypot(first.x - second.x, first.y - second.y) > 2.0:
                continue
            gap = signed_distance(first.box.corners(), second.box.corners())
            if gap < PAIR_CLEARANCE:
                problems.append(f"{first.name} и {second.name}: между ними {gap:.2f} м, нужно {PAIR_CLEARANCE}")
    return problems


def _n(value: float) -> str:
    text = f"{value:.4f}".rstrip("0").rstrip(".")
    return "0" if text in ("-0", "") else text


def _visual(name: str, pose: str, geometry: str, color: str) -> str:
    check_color(color)
    return (
        f'        <visual name="{name}">\n'
        f"          <pose>{pose}</pose>\n"
        f"          <geometry>{geometry}</geometry>\n"
        f"          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>\n"
        f"        </visual>\n"
    )


def figure_model(figure: Figure) -> str:
    """SDF-модель манекена: статическая, одно звено, коллизия-коробка и фигура из примитивов (лицом по +X модели)."""
    k = figure.height / REFERENCE_HEIGHT
    look = figure.look

    def pose(x: float, y: float, z: float, roll: float = 0.0) -> str:
        return f"{_n(x * k)} {_n(y * k)} {_n(z * k)} {_n(roll)} 0 0"

    def box(sx: float, sy: float, sz: float) -> str:
        return f"<box><size>{_n(sx * k)} {_n(sy * k)} {_n(sz * k)}</size></box>"

    def cylinder(radius: float, length: float) -> str:
        return f"<cylinder><radius>{_n(radius * k)}</radius><length>{_n(length * k)}</length></cylinder>"

    def capsule(radius: float, length: float) -> str:
        return f"<capsule><radius>{_n(radius * k)}</radius><length>{_n(length * k)}</length></capsule>"

    def sphere(radius: float) -> str:
        return f"<sphere><radius>{_n(radius * k)}</radius></sphere>"

    def ellipsoid(rx: float, ry: float, rz: float) -> str:
        return f"<ellipsoid><radii>{_n(rx * k)} {_n(ry * k)} {_n(rz * k)}</radii></ellipsoid>"

    parts = []
    for side, sign in (("left", 1.0), ("right", -1.0)):
        parts.append(_visual(f"shoe_{side}", pose(0.035, sign * 0.095, 0.035), box(0.25, 0.1, 0.07), SHOE_COLOR))
        parts.append(_visual(f"leg_{side}", pose(0.0, sign * 0.095, 0.46), cylinder(0.062, 0.78), look.bottom))
        parts.append(
            _visual(f"arm_{side}", pose(0.0, sign * 0.235, 1.13, -sign * 0.12), capsule(0.045, 0.46), look.top)
        )
        parts.append(_visual(f"hand_{side}", pose(0.0, sign * 0.27, 0.83), sphere(0.048), look.skin))
        parts.append(_visual(f"eye_{side}", pose(0.09, sign * 0.033, 1.645), sphere(0.013), EYE_COLOR))
    if look.coat:
        parts.append(_visual("coat", pose(0.0, 0.0, 0.72), cylinder(0.19, 0.6), look.top))
    parts.append(_visual("torso", pose(0.0, 0.0, 1.16), ellipsoid(0.125, 0.2, 0.31), look.top))
    parts.append(_visual("neck", pose(0.0, 0.0, 1.5), cylinder(0.048, 0.09), look.skin))
    parts.append(_visual("head", pose(0.0, 0.0, 1.63), ellipsoid(0.098, 0.088, 0.115), look.skin))
    parts.append(_visual("hair", pose(-0.018, 0.0, 1.665), ellipsoid(0.103, 0.093, 0.1), look.hair))
    size = f"{_n(BODY_DEPTH)} {_n(BODY_WIDTH)} {_n(figure.height)}"
    return (
        f'    <model name="{figure.name}">\n'
        f"      <static>true</static>\n"
        f"      <pose>{_n(figure.x)} {_n(figure.y)} 0 0 0 {_n(figure.yaw)}</pose>\n"
        f'      <link name="body">\n'
        f'        <collision name="collision">\n'
        f"          <pose>0 0 {_n(figure.height / 2)} 0 0 0</pose>\n"
        f"          <geometry><box><size>{size}</size></box></geometry>\n"
        f"        </collision>\n" + "".join(parts) + "      </link>\n"
        "    </model>\n"
    )


def overlay(world_text: str, figures: Sequence[Figure]) -> str:
    """Мир с манекенами, вставленными перед последним ``</world>``. Места проверяются: плохое место - ошибка."""
    problems = check_figures(figures)
    if problems:
        raise ValueError("манекены стоят плохо: " + "; ".join(problems[:8]))
    index = world_text.rfind("</world>")
    if index < 0:
        raise ValueError("в SDF нет </world>")
    if 'name="person_' in world_text:
        raise ValueError("в мире уже есть манекены")
    extra = "".join(figure_model(figure) for figure in figures)
    return world_text[:index] + extra.lstrip("\n") + "  " + world_text[index:].lstrip()


def figures_json(figures: Sequence[Figure]) -> str:
    """Список манекенов для подписей и вида сверху: имя, комната, роль, поза, рост, внешность."""
    rows = [
        {
            "name": figure.name,
            "room": figure.room,
            "role": figure.role,
            "x": figure.x,
            "y": figure.y,
            "yaw": figure.yaw,
            "height": figure.height,
            "look": figure.look.name,
        }
        for figure in figures
    ]
    return json.dumps(rows, ensure_ascii=False, indent=1) + "\n"


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Копия мира building с манекенами в кабинетах и холле")
    parser.add_argument("--world", type=Path, required=True, help="исходный building.sdf")
    parser.add_argument("--out", type=Path, required=True, help="куда писать мир с манекенами")
    parser.add_argument("--list", type=Path, help="куда писать список манекенов (JSON)")
    args = parser.parse_args(argv)
    if args.out.resolve() == args.world.resolve():
        raise SystemExit("--out совпадает с --world: исходный мир не переписываем")
    figures = default_figures()
    text = overlay(args.world.read_text(encoding="utf-8"), figures)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_bytes(text.encode("utf-8"))
    if args.list is not None:
        args.list.parent.mkdir(parents=True, exist_ok=True)
        args.list.write_bytes(figures_json(figures).encode("utf-8"))
    print(f"[stage] {args.out}: манекенов {len(figures)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
