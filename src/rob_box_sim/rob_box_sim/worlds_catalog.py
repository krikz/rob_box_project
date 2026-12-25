"""Синтетические миры сима: размеры заданы здесь и только здесь.

План: docs/research/2026-11-04-gazebo-sim-navigation.md §5, §6 шаг 3.
Во всех мирах робот спавнится в (0, 0) и смотрит по +X, поэтому система
``map`` rtabmap в начале прогона совпадает с мировой системой Gazebo.

Перегенерировать файлы ``worlds/*.sdf``::

    python3 -m rob_box_sim.worlds_catalog src/rob_box_sim/worlds

Тест tests/unit/sim/test_worlds_catalog.py сверяет файлы с этим модулем.
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping

from rob_box_sim.geometry2d import ROBOT_FOOTPRINT, Box, Pose2D, clearance
from rob_box_sim.world_sdf import FLOOR_COLOR, render_world

from rob_box_sim import building_floor

WALL_T = 0.1
WALL_H = 1.0


def wall_x(name: str, y: float, x0: float, x1: float, h: float = WALL_H) -> Box:
    """Стена вдоль X: ось стены y, от x0 до x1 (с учётом толщины — как задано)."""
    return Box(name, (x0 + x1) / 2, y, x1 - x0, WALL_T, h)


def wall_y(name: str, x: float, y0: float, y1: float, h: float = WALL_H) -> Box:
    return Box(name, x, (y0 + y1) / 2, WALL_T, y1 - y0, h)


def partition(name: str, x: float, gap: float, y_min: float, y_max: float) -> list[Box]:
    """Поперечная перегородка x=const с проёмом ``gap`` по центру (y=0).

    SDF пишется в миллиметрах (world_sdf._f). Если центр половины перегородки выходит на
    полмиллиметра (проём 0.95: (0.475 + 3.0) / 2), её дальний конец удлиняется на 1 мм —
    он и так внутри внешней стены, а край у проёма остаётся точным.
    """
    near = round(gap / 2, 3)
    ext = 0.001 if round((near + y_max) * 1000) % 2 else 0.0
    ext_min = 0.001 if round((-near - y_min) * 1000) % 2 else 0.0
    return [
        wall_y(f"{name}_left", x, near, y_max + ext),
        wall_y(f"{name}_right", x, y_min - ext_min, -near),
    ]


@dataclass(frozen=True)
class World:
    name: str
    description: str
    boxes: tuple[Box, ...]
    single_link: bool = False  # большой мир: все коробки одним звеном (world_sdf._single_link)
    goals: str | None = None  # текст файла ``<имя>.goals.yaml`` рядом с миром (точки-цели)
    colors: Mapping[str, str] | None = None  # палитра: имя коробки → цвет визуала; без неё — серые стены
    floor_color: str = FLOOR_COLOR
    ambient: str | None = None  # рассеянный свет сцены (для камер); None — как у Gazebo по умолчанию
    background: str | None = None  # фон сцены

    def sdf(self) -> str:
        return render_world(
            self.name,
            self.boxes,
            self.description,
            single_link=self.single_link,
            colors=self.colors,
            floor_color=self.floor_color,
            ambient=self.ambient,
            background=self.background,
        )


# Проходы полигона: (x перегородки, ширина проёма). Проём подбирался под круг
# robot_radius 0.45 (по расчёту ≥ 0.9 м); с 04.11 у робота прямоугольник
# 0.61 × 0.605 (nav2_params.yaml) — ширина корпуса 0.605 меньше всех проёмов.
# Минимальный проём робота — 0.90 м (решение Шифу 05.11–06.11, подобрано экспериментом HIL
# с footprint_padding 0.03: 0.90 проходит 2 из 2 в обе стороны, 0.85 — нет; безопасность
# не ослабляем, а вводим ограничение). Проёмы идут от узкого к широкому: при провале
# узкого на пути на запад роботу не мешают более широкие.
POLYGON_GAPS = ((2.0, 0.9), (4.0, 0.95), (6.0, 1.0), (8.0, 1.1))


def gap_label(gap: float) -> str:
    """1.2 → "1.2", 1.0 → "1.0", 1.1 → "1.1", 0.95 → "0.95": один знак, если второго нет."""
    s = f"{gap:.2f}"
    return s[:-1] if s.endswith("0") else s


def polygon() -> World:
    boxes = [
        wall_x("wall_north", 3.0, -1.55, 10.55),
        wall_x("wall_south", -3.0, -1.55, 10.55),
        wall_y("wall_west", -1.5, -3.0, 3.0),
        wall_y("wall_east", 10.5, -3.0, 3.0),
    ]
    for x, gap in POLYGON_GAPS:
        boxes += partition(f"gap_{gap_label(gap)}".replace(".", "_"), x, gap, -3.0, 3.0)
    return World(
        "polygon",
        "  Полигон проходимости РОББОКСА (план docs/research/2026-11-04-gazebo-sim-navigation.md §5).\n"
        "  Арена 12×6 м (x -1.5..10.5, y ±3.0), стены высотой 1.0 м, толщиной 0.1 м.\n"
        "  Поперечные перегородки с проёмом по центру (y=0):\n"
        "    x=2.0 — 0.9 м, x=4.0 — 0.95 м, x=6.0 — 1.0 м, x=8.0 — 1.1 м.\n"
        "  Робот спавнится в (0, 0), смотрит по +X — прямо в проёмы.",
        tuple(boxes),
    )


# Г-поворот: коридор шириной TURN90_WIDTH в свету, сначала по +X, потом налево по +Y.
TURN90_WIDTH = 1.2
TURN90_INNER_X = 3.0  # внутренний угол поворота (x стены ветки B со стороны робота)


def turn90() -> World:
    w = TURN90_WIDTH
    half = w / 2
    t2 = WALL_T / 2
    x_in = TURN90_INNER_X
    x_out = x_in + w
    y_end = 5.0
    boxes = (
        wall_x("leg_a_south", -half - t2, -1.0 - WALL_T, x_out + WALL_T),
        wall_x("leg_a_north", half + t2, -1.0 - WALL_T, x_in - t2),
        wall_y("leg_a_end", -1.0 - t2, -half - WALL_T, half + WALL_T),
        wall_y("leg_b_outer", x_out + t2, -half - t2, y_end + WALL_T),
        wall_y("leg_b_inner", x_in - t2, half, y_end + WALL_T),
        wall_x("leg_b_end", y_end + t2, x_in - WALL_T, x_out + WALL_T),
    )
    return World(
        "turn90",
        f"  Г-поворот на 90° налево: коридор {w:.1f} м в свету.\n"
        f"  Ветка A: x -1.0..{x_out:.1f}, y ±{half:.1f}. Ветка B: x {x_in:.1f}..{x_out:.1f}, y до {y_end:.1f}.\n"
        "  Робот спавнится в (0, 0), смотрит по +X.",
        boxes,
    )


# Длинный гладкий коридор. Лидар видит до 10 м (lslidar N10, в симе range_max 10),
# торцы дальше 10 м от участка езды: в скане только две параллельные линии и ICP
# вдоль коридора «не за что зацепиться» — на роботе 14–16.12.2025 icp_odometry
# в таком коридоре «думал, что стоит». Проверяем, повторяет ли это сим.
CORRIDOR_WIDTH = 1.4
CORRIDOR_X = (-12.0, 24.0)


def corridor() -> World:
    half = CORRIDOR_WIDTH / 2
    t2 = WALL_T / 2
    x0, x1 = CORRIDOR_X
    boxes = (
        wall_x("side_north", half + t2, x0 - WALL_T, x1 + WALL_T),
        wall_x("side_south", -half - t2, x0 - WALL_T, x1 + WALL_T),
        wall_y("end_west", x0 - t2, -half, half),
        wall_y("end_east", x1 + t2, -half, half),
    )
    return World(
        "corridor",
        f"  Гладкий коридор {CORRIDOR_WIDTH:.1f} м в свету, x {x0:.0f}..{x1:.0f}, без выступов.\n"
        "  От участка езды x 0..10 оба торца дальше 10 м (дальность лидара): ICP вдоль\n"
        "  коридора вырожден, как в реальном коридоре 14–16.12.2025.\n"
        "  Робот спавнится в (0, 0), смотрит по +X.",
        boxes,
    )


# Препятствие ниже плоскости лидара (на роботе лидар на 0.477 м над base_link):
# лидар его не видит, а корпус (низ на 0.080 м) в него упирается.
LOW_OBSTACLE = Box("low_box", 2.5, 0.0, 0.5, 0.8, 0.3)


def low_obstacle() -> World:
    boxes = (
        wall_x("wall_north", 2.0, -1.55, 6.55),
        wall_x("wall_south", -2.0, -1.55, 6.55),
        wall_y("wall_west", -1.5, -2.0, 2.0),
        wall_y("wall_east", 6.5, -2.0, 2.0),
        LOW_OBSTACLE,
    )
    return World(
        "low_obstacle",
        "  Комната 8×4 м (x -1.5..6.5, y ±2.0). На прямой от спавна к цели (5, 0) —\n"
        f"  коробка {LOW_OBSTACLE.sx:.1f}×{LOW_OBSTACLE.sy:.1f} м высотой {LOW_OBSTACLE.height:.1f} м "
        f"в ({LOW_OBSTACLE.cx:.1f}, {LOW_OBSTACLE.cy:.1f}):\n"
        "  ниже плоскости лидара, лидар её не видит (слепая зона).\n"
        "  Робот спавнится в (0, 0), смотрит по +X.",
        boxes,
    )


# Такой же предмет, но позади: задом робот едет вслепую - лидар поверх него, камера смотрит вперёд. До его грани
# метр с небольшим от корпуса, и путь мимо него короче границы «сдай назад» (turn_in_place.BACK_UP_MAX_M).
LOW_BEHIND = Box("low_box", -1.6, 0.0, 0.5, 0.8, 0.3)


def low_behind() -> World:
    boxes = (
        wall_x("wall_north", 2.0, -4.55, 2.55),
        wall_x("wall_south", -2.0, -4.55, 2.55),
        wall_y("wall_west", -4.5, -2.0, 2.0),
        wall_y("wall_east", 2.5, -2.0, 2.0),
        LOW_BEHIND,
    )
    return World(
        "low_behind",
        "  Комната 7×4 м (x -4.5..2.5, y ±2.0). Позади робота, на прямой к цели (-2.8, 0), —\n"
        f"  коробка {LOW_BEHIND.sx:.1f}×{LOW_BEHIND.sy:.1f} м высотой {LOW_BEHIND.height:.1f} м "
        f"в ({LOW_BEHIND.cx:.1f}, {LOW_BEHIND.cy:.1f}):\n"
        "  лидар её не видит, видят только задние дальномеры у пола (SIM_TOF=4).\n"
        "  Робот спавнится в (0, 0), смотрит по +X — к коробке спиной.",
        boxes,
    )


# Тупик: разворот на месте у стены. Коридор DEAD_END_WIDTH в свету, робот спавнится
# лицом в торец с зазором DEAD_END_FRONT.
#
# Центр вращения — задняя ось, не base_footprint. HIL 09.11 замерил (−0.144, 0.000)
# (docs/research/2026-11-05-nav2-hil-tuning.md §10); то же число ждёт
# tests/unit/sim/test_sim_turn_calibration.py. Круг углов вокруг base_footprint —
# 0.4306 м и до стены тупика даёт ~0.12 м; это не тот круг. Нос (x +0.3064) вокруг
# оси заметает 0.5426 м: до стены 1.1 м остаётся 7.5 мм по корпусу. footprint_padding
# (Spin «Collision Ahead», DWB ObstacleFootprint) раздувает углы наружу на padding,
# и при 0.03 этот круг стену уже пересекает. Padding и порог защиты здесь не задаются:
# их держит nav2_params.yaml и proximity, решение Шифу 05.11.
#: Задняя ось в системе base_footprint, м (x вперёд). Не порог и не запас.
TURN_CENTER_X = -0.144
DEAD_END_WIDTH = 1.1
DEAD_END_FRONT = 0.25
DEAD_END_LENGTH = 4.5  # от торца назад, до задней стены


def turn_swept_radius(
    center_x: float = TURN_CENTER_X, footprint=ROBOT_FOOTPRINT
) -> float:
    """Радиус круга, который заметают углы корпуса вокруг центра вращения, м.

    Вокруг base_footprint (center_x=0) это 0.4306 м. Вокруг задней оси — 0.5426 м:
    дальний угол — нос. Padding сюда не входит.
    """
    return max(
        math.hypot(x - center_x, y)
        for x in (footprint.x_min, footprint.x_max)
        for y in (footprint.y_min, footprint.y_max)
    )


def turn_body_clearance(
    boxes, center_x: float = TURN_CENTER_X, footprint=ROBOT_FOOTPRINT
) -> float:
    """Наименьший зазор корпуса за полный оборот вокруг оси, стоящей на месте.

    На спавне yaw=0 ось в мире — (center_x, 0), base_footprint ходит по кругу
    радиуса |center_x|. Это не clearance(Pose2D(0, 0, yaw)): та считает, что
    крутится base_footprint, и в тупике врёт на дециметр.
    """
    best = math.inf
    for step in range(72):
        yaw = step * math.tau / 72
        pose = Pose2D(
            center_x + -center_x * math.cos(yaw), -center_x * math.sin(yaw), yaw
        )
        best = min(best, clearance(pose, boxes, footprint))
    return best


def dead_end() -> World:
    half = DEAD_END_WIDTH / 2
    t2 = WALL_T / 2
    x_end = ROBOT_FOOTPRINT.x_max + DEAD_END_FRONT  # грань торца
    x_back = x_end - DEAD_END_LENGTH
    boxes = (
        wall_x("side_north", half + t2, x_back - WALL_T, x_end + WALL_T),
        wall_x("side_south", -half - t2, x_back - WALL_T, x_end + WALL_T),
        wall_y("end_wall", x_end + t2, -half, half),
        wall_y("back_wall", x_back - t2, -half, half),
    )
    return World(
        "dead_end",
        f"  Тупик: коридор {DEAD_END_WIDTH:.1f} м в свету, x {x_back:.3f}..{x_end:.3f}, y ±{half:.2f}.\n"
        f"  Робот спавнится в (0, 0) лицом в торец (+X), зазор до торца {DEAD_END_FRONT:.2f} м.\n"
        "  Сценарий: развернуться на месте у стены (DWB и Spin) и выехать.",
        boxes,
    )


def building() -> World:
    """Этаж учебного корпуса (#4468): план и точки-кабинеты — rob_box_sim.building_floor."""
    bf = building_floor
    return World(
        "building",
        bf.description(),
        tuple(bf.floor_boxes()),
        single_link=True,
        goals=bf.goals_yaml("building", bf.named_points()),
        colors=bf.box_colors(),
        floor_color=bf.FLOOR_COLOR,
        ambient=bf.SCENE_AMBIENT,
        background=bf.SCENE_BACKGROUND,
    )


CATALOG = {
    w.name: w
    for w in (polygon(), turn90(), corridor(), low_obstacle(), low_behind(), dead_end(), building())
}


def main(argv: list[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else argv
    if len(args) != 1:
        print("usage: python3 -m rob_box_sim.worlds_catalog <каталог worlds>", file=sys.stderr)
        return 2
    out = Path(args[0])
    for world in CATALOG.values():
        path = out / f"{world.name}.sdf"
        path.write_text(world.sdf(), encoding="utf-8", newline="\n")
        print(f"{path}: {len(world.boxes)} коробок")
        if world.goals is not None:
            goals = out / f"{world.name}.goals.yaml"
            goals.write_text(world.goals, encoding="utf-8", newline="\n")
            print(f"{goals}: точки-цели")
    return 0


if __name__ == "__main__":
    sys.exit(main())
