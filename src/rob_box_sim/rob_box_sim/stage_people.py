"""Люди на этаже для съёмки (#5773): манекены в кабинетах и холле мира ``building``.

Ролик с этажа снимается камерой сима, и в кадре нужны «жители»: преподаватель у доски, студенты между партами,
вахтёр за стойкой. Манекен - статическая модель Gazebo: три текстурированные сетки (одежда, кисти и голова) и одна
коробка-коллизия. gpu_lidar рендерит визуалы, поэтому робот видит манекен лидаром как человека: на высоте луча
(0,59 м над полом) - две ноги или спинка стула, и объезжает его, как объезжал бы стоящего человека.

Исходный ``building.sdf`` не меняется. Этаж с людьми - КОПИЯ мира (:func:`overlay`), её пишет сюда же, в
``worlds/local/`` (не в git), команда::

    python3 -m rob_box_sim.stage_people --world src/rob_box_sim/worlds/building.sdf \
        --out src/rob_box_sim/worlds/local/building_people.sdf --list people.json

Флаг ``--recess`` включает перемену. Пять студентов ходят между аудиториями, столовой и библиотекой.
Остальные работают за столами, едят, осматриваются или переминаются с ноги на ногу.
Флаг ``--guests`` (включает ``--recess``) добавляет двух гостей для сценария «гид»: входят с улицы, ждут в холле и идут
за роботом (``recess.GUESTS``, команды - тема ``/rob_box/guests``).
Флаг ``--interior`` оформляет этаж для камеры, сохраняя физику и контур стен и мебели на высоте лидара.
Флаг ``--new-year`` включает этот интерьер с ёлкой в холле и украшениями во всех комнатах.
Флаг ``--ceiling-tags`` включает интерьер с AprilTag, раскладка рядом с миром в ``<имя>.tags.json``.
Вместе с SDF переносим ``people/`` и при наличии ``interior/``. Флаг ``--close-up`` сажает собеседников ближе
к камере для знакомства: у стоящего в 4 м ширина лица в кадре 1280×720 меньше порога vision-face (48 пикселей).
Имя мира внутри файла остаётся ``building``: сервисы ``/world/building/...`` и точки ``building.goals.yaml`` те же.
Карты стенда сняты без манекенов - это проверяется стендом, а не здесь (#5773).

Места манекенов - данные (:data:`ROOM_SPOTS`, :data:`HALL_SPOTS`), в системе комнаты, как мебель в
``building_floor.Item``: ``u`` - вдоль коридора от оси западной стены комнаты, ``v`` - вглубь от оси стены коридора.
Что место годится, проверяет :func:`check_figures`: манекен не стоит в мебели и стене, не занимает точку кабинета и
не перекрывает путь от двери к точке. ROS не нужен.

По умолчанию сохраняется расстановка для съёмки с мостика. Передняя камера робота стоит на высоте 0,57 м
и с 15.12.2026 смотрит на 15° вверх (проставка, #5790), парты и столы этажа выше неё (0,8 м). Вплотную от человека в
кадре одни ноги. Горизонтальная камера видела голову стоящего с 3,3 м (замер кадром сима 14.12.2026), с наклоном
15° - с 1,6 м (:func:`camera_blind_to`). Первый манекен кабинета - «собеседник»: он
стоит прямо по курсу точки кабинета в 3,5-4 м, и камера видит его целиком (:func:`camera_blind_to`); студенты за
партами сидят - над партой видны голова и плечи.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Sequence

from rob_box_sim.geometry2d import Box, Pose2D, signed_distance

from rob_box_sim import building_floor as bf
from rob_box_sim import stage_interior, stage_mesh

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
#: Зазор коллизии манекена до стен и мебели, м. Сидящий сидит у самой парты: больше в проход между рядами не влезает.
BOX_CLEARANCE = 0.08
#: Зазор между коллизиями двух манекенов, м.
PAIR_CLEARANCE = 0.15

#: Сидящий манекен в размерах эталонного роста: макушка и коллизия (от спинки стула до носков, по взгляду).
SIT_TOP = 1.36
SIT_BACK = 0.22
SIT_FRONT = 0.52
SIT_WIDTH = 0.5

#: Передняя камера робота (rob_box.xacro: макрос oak_d_camera на base_link и сенсор oak_rgb_sensor): место
#: относительно центра робота, высота над полом, наклон оси вверх (проставка 15°, camera_mount_tilt_deg, #5790) и поле
#: зрения. Тест сверяет числа с xacro.
CAMERA_X = -0.1079
CAMERA_Z = 0.1143 + 0.4567
CAMERA_TILT = math.radians(15.0)
CAMERA_HFOV = 1.2165
CAMERA_ASPECT = 16 / 9
#: Запас кадра: манекен «виден», если до края кадра остаётся эта доля половины поля зрения.
VIEW_MARGIN = 0.05
#: Где робот может встать вместо точки кабинета: допуск цели Nav2 по месту и по курсу (nav2_params.yaml:
#: xy_goal_tolerance 0.25, yaw_goal_tolerance 0.22). Собеседник должен быть в кадре при любой такой остановке.
#: Недоезд бывает двойным: точки реестра стенда записаны там, где робот встал при записи, - на 0,24 м ближе к двери
#: (аудитория 101: y 2,36 вместо 2,60), и до такой точки он снова не доезжает на допуск (стенд 14.12.2026: встал в
#: y 2,14).
STOP_SHORT_M = 0.25
STOP_YAW_RAD = 0.22
#: За точкой лестницы сразу марш. Перед кабинками санузла стоящий сантехник уже помещается в кадр.
ROOMS_WITHOUT_VIEW = ("stairs",)

CHAIR_COLOR = "0.19 0.22 0.25 1"

# Идентичность привязана к имени в мире, а не порядку обхода комнат.
# Значения — номер портрета и комплект одежды из атласов stage_mesh.
CAST = {
    "person_hall_boss": (0, "suit"),
    "person_hall_guard": (1, "cardigan"),
    "person_hall_reader": (2, "suit"),
    "person_aud_101_1": (3, "blazer"),
    "person_aud_101_2": (4, "overshirt"),
    "person_aud_101_3": (5, "sweater"),
    "person_aud_101_4": (14, "plaid"),
    "person_aud_102_1": (7, "blouse"),
    "person_aud_102_2": (15, "overshirt"),
    "person_aud_102_3": (9, "sweater"),
    "person_dept_103_1": (8, "suit"),
    "person_dept_103_2": (11, "cardigan"),
    "person_stairs_1": (13, "plaid"),
    "person_canteen_1": (6, "lab_coat"),
    "person_canteen_2": (10, "overshirt"),
    "person_canteen_3": (18, "blouse"),
    "person_dean_1": (16, "blazer"),
    "person_dean_2": (17, "suit"),
    "person_library_1": (12, "sweater"),
    "person_library_2": (19, "lab_coat"),
    "person_wc_1": (stage_mesh.PLUMBER, "plumber"),
    "person_room_201_1": (21, "sweater"),
    "person_room_207_1": (22, "overshirt"),
    "person_room_207_2": (23, "sweater"),
    "person_room_202_1": (24, "plaid"),
    "person_room_202_2": (25, "suit"),
    "person_room_208_1": (26, "blazer"),
    "person_room_203_1": (27, "suit"),
    "person_room_203_2": (28, "cardigan"),
    "person_room_209_1": (29, "suit"),
    "person_room_209_2": (30, "blouse"),
    "person_room_204_1": (31, "plaid"),
    "person_room_210_1": (32, "cardigan"),
    "person_room_210_2": (33, "overshirt"),
    "person_room_205_1": (34, "sweater"),
    "person_room_205_2": (35, "blazer"),
    "person_room_211_1": (36, "suit"),
    "person_room_206_1": (37, "blouse"),
    "person_room_206_2": (41, "plaid"),
    "person_room_212_1": (39, "blazer"),
    "person_room_212_2": (40, "sweater"),
}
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
    sits: bool = False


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
    look: int
    sits: bool = False
    portrait: int = 0

    @property
    def scale(self) -> float:
        return self.height / REFERENCE_HEIGHT

    @property
    def top(self) -> float:
        """Макушка над полом, м: рост стоящего, у сидящего ниже."""
        return round(SIT_TOP * self.scale, 4) if self.sits else self.height

    @property
    def box(self) -> Box:
        """Коллизия в плане. У стоящего центр - под головой; у сидящего коробка от спинки стула до носков."""
        if not self.sits:
            return Box(self.name, self.x, self.y, BODY_DEPTH, BODY_WIDTH, self.top, self.yaw)
        k = self.scale
        shift = (SIT_FRONT - SIT_BACK) / 2 * k
        return Box(
            self.name,
            self.x + shift * math.cos(self.yaw),
            self.y + shift * math.sin(self.yaw),
            (SIT_FRONT + SIT_BACK) * k,
            SIT_WIDTH * k,
            self.top,
            self.yaw,
        )


def _east_spots(index: int) -> tuple[Spot, ...]:
    """Двенадцать одинаковых кабинетов восточного крыла: три расстановки по кругу, чтобы комнаты различались.

    Первый во всех - собеседник у шкафа, прямо по курсу точки кабинета.
    """
    talker = Spot(1.0 + 0.1 * (index % 4), 5.2, "хозяин кабинета")
    if index % 3 == 0:
        return (talker,)
    if index % 3 == 1:
        return (talker, Spot(2.5, 4.0, "сотрудник за столом", faces=(2.5, 0.0), sits=True))
    return (talker, Spot(3.2, 1.7, "посетитель", faces=(2.5, 3.0)))


#: Первый манекен кабинета - собеседник: стоит прямо по курсу точки кабинета, камера робота видит его целиком.
ROOM_SPOTS: dict[str, tuple[Spot, ...]] = {
    # Две двери: полоса между стеной коридора и партами - проход от двери к двери, манекенов в ней нет.
    # Преподаватель стоит в проходе западнее парт: с точки кабинета он виден мимо торца первого ряда.
    "aud_101": (
        Spot(0.7, 5.3, "преподаватель"),
        Spot(2.4, 3.75, "студент", faces=(2.4, 0.0), sits=True),
        Spot(3.6, 3.75, "студент", faces=(3.6, 0.0), sits=True),
        Spot(4.8, 3.75, "студент", faces=(4.8, 0.0), sits=True),
    ),
    "aud_102": (
        Spot(0.7, 5.4, "преподаватель"),
        Spot(2.4, 3.95, "студент", faces=(2.4, 0.0), sits=True),
        Spot(3.8, 3.95, "студент", faces=(3.8, 0.0), sits=True),
    ),
    "dept_103": (
        Spot(1.0, 5.2, "заведующий кафедрой"),
        Spot(3.8, 4.0, "лаборант за столом", faces=(3.8, 0.0), sits=True),
    ),
    "stairs": (Spot(3.3, 1.2, "человек у лестницы"),),
    "canteen": (
        Spot(1.9, 5.2, "повар"),
        Spot(5.0, 4.04, "посетитель столовой", faces=(5.0, 3.0), sits=True),
        Spot(7.0, 3.8, "посетитель столовой", faces=(7.0, 4.8), sits=True),
    ),
    "dean": (
        Spot(1.1, 5.2, "секретарь"),
        Spot(3.2, 4.6, "декан", faces=(3.2, 0.0), sits=True),
    ),
    "library": (
        Spot(1.15, 5.2, "библиотекарь"),
        Spot(3.3, 3.2, "читатель", faces=(4.0, 3.2)),
    ),
    "wc": (Spot(1.38, 3.80, "сантехник с гаечным ключом"),),
    **{room.id: _east_spots(index) for index, room in enumerate(r for r in bf.ROOMS if r.id.startswith("room_"))},
}

#: Начальник стоит в кадре камеры робота со старта стенда (0; 0), лицом к роботу.
HALL_SPOTS: tuple[HallSpot, ...] = (
    HallSpot("boss", 3.4, 1.3, "начальник", faces=(0.0, 0.0)),
    HallSpot("guard", -2.0, -6.6, "вахтёр", faces=(-2.0, 0.0)),
    HallSpot("reader", 2.0, 5.45, "человек у стенда", faces=(2.0, 6.2)),
)
#: Старт стенда: поза спавна робота, из неё камера должна видеть начальника.
HALL_START = (0.0, 0.0, 0.0)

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


def default_figures(close_up: bool = False) -> list[Figure]:
    """Манекены этажа по :data:`ROOM_SPOTS` и :data:`HALL_SPOTS`. Портрет по имени, рост по кругу."""
    rooms = {room.id: room for room in bf.ROOMS}
    unknown = sorted(set(ROOM_SPOTS) - set(rooms))
    if unknown:
        raise ValueError(f"манекены в комнатах, которых нет на этаже: {', '.join(unknown)}")
    figures: list[Figure] = []

    def next_height() -> float:
        return HEIGHTS[len(figures) % len(HEIGHTS)]

    def add(name: str, room: str, role: str, at: Point, faces: Point, sits: bool = False) -> None:
        portrait, outfit = CAST[name]
        figures.append(
            Figure(
                name,
                room,
                role,
                round(at[0], 3),
                round(at[1], 3),
                round(_yaw_towards(at, faces), 4),
                next_height(),
                stage_mesh.OUTFIT_NAMES.index(outfit),
                sits,
                portrait,
            )
        )

    for spot in HALL_SPOTS:
        add(f"person_hall_{spot.key}", "hall", spot.role, (spot.x, spot.y), spot.faces)
    for room in bf.ROOMS:
        point = bf.room_point(room)
        for number, spot in enumerate(ROOM_SPOTS.get(room.id, ()), start=1):
            at = _room_xy(room, spot.u, spot.v)
            sits = spot.sits
            if close_up and number == 1 and room.id not in ROOMS_WITHOUT_VIEW and room.id != "wc":
                # В аудиториях сдвигаем стул к оси кадра, иначе при недовороте робот не увидит плечо.
                u = {"aud_101": 1.02, "aud_102": 0.84}.get(room.id, spot.u)
                height = next_height()
                # При росте 1,60…1,84 м расстояние 2,21…2,51 м оставляет в кадре и макушку, и плечи.
                depth = 2.21 + (height - 1.60) * 1.25
                at = (room.x0 + u, point.y + math.copysign(depth, point.y))
                sits = True
            faces = (point.x, point.y) if spot.faces is None else _room_xy(room, *spot.faces)
            add(f"person_{room.id}_{number}", room.id, spot.role, at, faces, sits)
    return figures


def _inside(box: Box, x: float, y: float) -> bool:
    dx, dy = x - box.cx, y - box.cy
    c, s = math.cos(box.yaw), math.sin(box.yaw)
    return abs(c * dx + s * dy) <= box.sx / 2 and abs(-s * dx + c * dy) <= box.sy / 2


def camera_blind_to(figure: Figure, robot: Pose2D, obstacles: Sequence[Box]) -> Optional[str]:
    """Почему передняя камера робота в позе ``robot`` не видит манекен целиком; ``None`` - видит.

    «Целиком» для ролика - это голова и грудь: макушка и плечи в кадре (с запасом :data:`VIEW_MARGIN`), и луч от
    камеры к голове и к груди не упирается в мебель, стену или другого манекена. Ноги может закрывать парта.
    ``obstacles`` - стены, мебель и коллизии остальных манекенов.
    """
    camera_x = robot.x + CAMERA_X * math.cos(robot.yaw)
    camera_y = robot.y + CAMERA_X * math.sin(robot.yaw)
    dx, dy = figure.x - camera_x, figure.y - camera_y
    forward = dx * math.cos(robot.yaw) + dy * math.sin(robot.yaw)
    left = -dx * math.sin(robot.yaw) + dy * math.cos(robot.yaw)
    if forward < 0.5:
        return "манекен сбоку или позади камеры"
    half_width = math.tan(CAMERA_HFOV / 2) * (1 - VIEW_MARGIN)
    half_height = math.tan(CAMERA_HFOV / 2) / CAMERA_ASPECT * (1 - VIEW_MARGIN)
    if (abs(left) + BODY_WIDTH / 2) / forward > half_width:
        return f"не помещается в кадр по ширине: {math.degrees(math.atan2(left, forward)):.0f}° от оси камеры"
    # Ось камеры поднята на CAMERA_TILT: верхний край кадра - под углом CAMERA_TILT + atan(half_height) к горизонту.
    # Нижний край голову и грудь не режет: они выше камеры, а он ниже горизонта меньше чем на 5°.
    if math.atan2(figure.top - CAMERA_Z, forward) > CAMERA_TILT + math.atan(half_height):
        return f"макушка ({figure.top:.2f} м) выше кадра с {forward:.2f} м"
    k = figure.scale
    targets = (("голова", (1.245 if figure.sits else 1.63) * k), ("грудь", (0.9 if figure.sits else 1.25) * k))
    near = [
        box
        for box in obstacles
        if box.name != figure.name
        and min(camera_x, figure.x) - 1.0 <= box.cx + max(box.sx, box.sy) / 2
        and box.cx - max(box.sx, box.sy) / 2 <= max(camera_x, figure.x) + 1.0
        and min(camera_y, figure.y) - 1.0 <= box.cy + max(box.sx, box.sy) / 2
        and box.cy - max(box.sx, box.sy) / 2 <= max(camera_y, figure.y) + 1.0
    ]
    steps = max(2, int(math.hypot(dx, dy) / 0.02))
    for part, target_z in targets:
        for step in range(1, steps):
            t = step / steps
            x, y, z = camera_x + dx * t, camera_y + dy * t, CAMERA_Z + (target_z - CAMERA_Z) * t
            for box in near:
                if box.height > z and _inside(box, x, y):
                    return f"{part} закрыта: {box.name}"
    return None


def stop_poses(point: bf.NamedPoint) -> list[Pose2D]:
    """Где робот может встать у точки кабинета: сама точка, недоезд на один и на два допуска Nav2, курс в допуске."""
    poses = []
    for short in (0.0, STOP_SHORT_M, 2 * STOP_SHORT_M):
        x, y = point.x - short * math.cos(point.yaw), point.y - short * math.sin(point.yaw)
        for turn in (-STOP_YAW_RAD, 0.0, STOP_YAW_RAD):
            poses.append(Pose2D(x, y, point.yaw + turn))
    return poses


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
        for second in figures[index + 1 :]:
            if math.hypot(first.x - second.x, first.y - second.y) > 2.0:
                continue
            gap = signed_distance(first.box.corners(), second.box.corners())
            if gap < PAIR_CLEARANCE:
                problems.append(f"{first.name} и {second.name}: между ними {gap:.2f} м, нужно {PAIR_CLEARANCE}")
    problems += view_problems(figures, boxes)
    return problems


def view_problems(figures: Sequence[Figure], boxes: Optional[Sequence[Box]] = None) -> list[str]:
    """Кого камера робота не видит там, где должна: собеседника с точки кабинета и начальника со старта стенда.

    Собеседник - первый манекен кабинета. Он должен быть в кадре при любой остановке робота в допуске цели
    (:func:`stop_poses`). Кабинеты из :data:`ROOMS_WITHOUT_VIEW` не проверяются.
    """
    boxes = bf.floor_boxes() if boxes is None else boxes
    obstacles = [*boxes, *(figure.box for figure in figures)]
    problems: list[str] = []
    by_room: dict[str, list[Figure]] = {}
    for figure in figures:
        by_room.setdefault(figure.room, []).append(figure)
    for room in bf.ROOMS:
        if room.id in ROOMS_WITHOUT_VIEW:
            continue
        if room.id not in by_room:
            problems.append(f"{room.id}: в кабинете нет манекена - камере робота не на кого смотреть")
            continue
        talker = by_room[room.id][0]
        for pose in stop_poses(bf.room_point(room)):
            reason = camera_blind_to(talker, pose, obstacles)
            if reason is not None:
                problems.append(
                    f"{talker.name}: камера робота у точки кабинета ({pose.x:.2f}; {pose.y:.2f}; "
                    f"{math.degrees(pose.yaw):.0f}°) не видит собеседника - {reason}"
                )
                break
    hall = by_room.get("hall", [])
    if hall:
        reason = camera_blind_to(hall[0], Pose2D(*HALL_START), obstacles)
        if reason is not None:
            problems.append(f"{hall[0].name}: камера робота со старта стенда не видит его - {reason}")
    return problems


def _n(value: float) -> str:
    text = f"{value:.4f}".rstrip("0").rstrip(".")
    return "0" if text in ("-0", "") else text


def _mesh(name: str, model: str, k: float, z: float, yaw: float = 0) -> str:
    scale = " ".join([_n(k)] * 3)
    return (
        f'        <visual name="{name}">\n'
        f"          <pose>0 0 {_n(z)} 0 0 {_n(yaw)}</pose>\n"
        f"          <geometry><mesh><uri>people/{model}.obj</uri><scale>{scale}</scale></mesh></geometry>\n"
        f"        </visual>\n"
    )


def _chair(k: float) -> str:
    def plank(name, x, y, z, depth, width, height):
        pos = " ".join(_n(q * k) for q in (x, y, z))
        size = " ".join(_n(q * k) for q in (depth, width, height))
        return (
            f'        <visual name="chair_{name}">\n'
            f"          <pose>{pos} 0 0 0</pose>\n"
            f"          <geometry><box><size>{size}</size></box></geometry>\n"
            f"          <material><ambient>{CHAIR_COLOR}</ambient><diffuse>{CHAIR_COLOR}</diffuse></material>\n"
            f"        </visual>\n"
        )

    parts = [plank("seat", 0.035, 0, 0.409, 0.43, 0.43, 0.042), plank("back", -0.19, 0, 0.71, 0.038, 0.43, 0.6)]
    for i, x in enumerate((-0.15, 0.215)):
        for j, y in enumerate((-0.185, 0.185)):
            parts.append(plank(f"leg_{i}_{j}", x, y, 0.195, 0.026, 0.026, 0.39))
    return "".join(parts)


def figure_model(figure: Figure) -> str:
    """Сетка тела от уровня пола, голова от уровня глаз. Коллизия сохраняет габарит исходной фигуры."""
    k = figure.scale
    parts = [
        _mesh("clothes", stage_mesh.body_name(figure.look, figure.sits), k, 0),
        _mesh("hands", stage_mesh.hands_name(figure.portrait, figure.sits), k, 0),
        _mesh(
            "head",
            f"head_{figure.portrait}",
            k,
            figure.top - stage_mesh.crown(figure.portrait) * k,
            stage_mesh.glance(figure.portrait),
        ),
    ]
    if figure.sits:
        parts.append(_chair(k))
    centre = (SIT_FRONT - SIT_BACK) / 2 * k if figure.sits else 0
    box = figure.box
    size = f"{_n(box.sx)} {_n(box.sy)} {_n(box.height)}"
    return (
        f'    <model name="{figure.name}">\n'
        f"      <static>true</static>\n"
        f"      <pose>{_n(figure.x)} {_n(figure.y)} 0 0 0 {_n(figure.yaw)}</pose>\n"
        f'      <link name="body">\n'
        f'        <collision name="collision">\n'
        f"          <pose>{_n(centre)} 0 {_n(figure.top / 2)} 0 0 0</pose>\n"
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
            "sits": figure.sits,
            "look": stage_mesh.OUTFIT_NAMES[figure.look],
            "portrait": figure.portrait,
        }
        for figure in figures
    ]
    return json.dumps(rows, ensure_ascii=False, indent=1) + "\n"


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Копия мира building с манекенами в кабинетах и холле")
    parser.add_argument("--world", type=Path, required=True, help="исходный building.sdf")
    parser.add_argument("--out", type=Path, required=True, help="куда писать мир с манекенами")
    parser.add_argument("--list", type=Path, help="куда писать список манекенов (JSON)")
    parser.add_argument("--close-up", action="store_true", help="посадить собеседников ближе для знакомства по лицу")
    parser.add_argument("--interior", action="store_true", help="оформить помещения учебного корпуса для камеры")
    parser.add_argument("--new-year", action="store_true", help="новогоднее оформление этажа (включает --interior)")
    parser.add_argument("--ceiling-tags", action="store_true", help="AprilTag и <имя>.tags.json (включает --interior)")
    parser.add_argument("--recess", action="store_true", help="перемена: пять студентов идут из 101/102")
    parser.add_argument(
        "--guests", action="store_true", help="гости для сценария «гид»: входят с улицы и идут за роботом (с --recess)"
    )
    args = parser.parse_args(argv)
    args.recess = args.recess or args.guests
    if args.out.resolve() == args.world.resolve():
        raise SystemExit("--out совпадает с --world: исходный мир не переписываем")
    layout = args.out.with_suffix(".tags.json") if args.ceiling_tags else None
    if layout and layout.resolve() in {p.resolve() for p in (args.world, args.out, args.list) if p}:
        parser.error("файл раскладки .tags.json совпадает с другим файлом")
    figures = default_figures(args.close_up)
    source = args.world.read_text(encoding="utf-8")
    active_desks = set()
    if args.recess:
        from rob_box_sim import recess, stage_activity

        figures = recess.standing(figures) + (recess.guest_figures() if args.guests else [])
        stationary = [f for f in figures if not recess.walking(f)]
        active_desks = {f.room for f in stationary if stage_activity.activity_for(f) == "desk"}
    else:
        stationary = figures
    text = overlay(source, stationary)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    if args.interior or args.new_year or args.ceiling_tags:
        text = stage_interior.decorate(
            text,
            args.world.parent / "interior",
            args.out,
            stationary,
            new_year=args.new_year,
            tag_layout=layout,
            active_desks=active_desks,
        )
    stage_mesh.write_assets(args.world, args.out.parent / "people", figures, REFERENCE_HEIGHT - SIT_TOP)
    if args.recess:
        text = recess.populate(text, figures, args.out.parent / "people")
    args.out.write_bytes(text.encode("utf-8"))
    if args.list is not None:
        args.list.parent.mkdir(parents=True, exist_ok=True)
        args.list.write_bytes(figures_json(figures).encode("utf-8"))
    print(f"[stage] {args.out}: манекенов {len(figures)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
