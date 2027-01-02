"""AprilTag tag36h11 в мирах сима: текстура тега, модель на стене, мир с тегами (#4346, вариант D).

Зачем: проверить в Gazebo, как rtabmap локализуется после перезапуска, с тегом в карте и без,
и как тег влияет на карту (docs/research/2026-11-09-sim-localization-restart.md).

Текстура генерируется здесь из открытого формата tag36h11, чужих картинок в репо нет
(решение Шифу 05.11 про сторонние текстуры). Коды и раскладка битов — из
AprilRobotics/apriltag ``tag36h11.c`` (BSD-2, (C) 2013-2016 The Regents of The University
of Michigan): ``codedata[id]``, ``bit_x``/``bit_y``, ``width_at_border=8``, ``total_width=10``.
Рисование — как ``apriltag_to_image()`` (apriltag.c): кольцо белого, кольцо чёрного,
36 бит внутри (1 — белая клетка).

Размер — как у тегов Шифу (#4346, 04.11): чёрный квадрат 0.119 м (это ``size`` в
docker/vision/config/apriltag/apriltag_config.yaml), с белой рамкой 0.179 м. Клетка
0.119 / 8 = 14.875 мм, рамка — 12 клеток = 0.1785 м.

Перегенерировать мир и текстуры::

    python3 -m rob_box_sim.apriltag_world src/rob_box_sim/worlds

Тест tests/unit/sim/test_sim_apriltag_world.py сверяет файлы с этим модулем.
"""

from __future__ import annotations

import json
import math
import struct
import sys
import zlib
from dataclasses import dataclass
from pathlib import Path

# ── формат tag36h11 (AprilRobotics/apriltag tag36h11.c) ───────────────────────
TAG36H11_BIT_X = (
    1,
    2,
    3,
    4,
    5,
    2,
    3,
    4,
    3,
    6,
    6,
    6,
    6,
    6,
    5,
    5,
    5,
    4,
    6,
    5,
    4,
    3,
    2,
    5,
    4,
    3,
    4,
    1,
    1,
    1,
    1,
    1,
    2,
    2,
    2,
    3,
)
TAG36H11_BIT_Y = (
    1,
    1,
    1,
    1,
    1,
    2,
    2,
    2,
    3,
    1,
    2,
    3,
    4,
    5,
    2,
    3,
    4,
    3,
    6,
    6,
    6,
    6,
    6,
    5,
    5,
    5,
    4,
    6,
    5,
    4,
    3,
    2,
    5,
    4,
    3,
    4,
)
TAG36H11_NBITS = 36
TAG36H11_WIDTH_AT_BORDER = 8
TAG36H11_TOTAL_WIDTH = 10
# codedata[id] для id, которые стоят в мирах сима (тег 21 — тот, что видит робот в #4346; 40–44 — над станцией).
TAG36H11_CODES = {
    0: 0x0000000D7E00984B,
    21: 0x000000086CC4A5C5,
    22: 0x00000008B64DF90F,
    23: 0x00000009C577B611,
    40: 0x0000000AFF6E5A8A,
    41: 0x0000000BAE46F029,
    42: 0x0000000D225B6D59,
    43: 0x0000000DF8BA8C01,
    44: 0x0000000E3744A22F,
}

# ── размеры тега Шифу ─────────────────────────────────────────────────────────
TAG_BLACK_M = 0.119
CELL_M = TAG_BLACK_M / TAG36H11_WIDTH_AT_BORDER
MARGIN_CELLS = 1  # белая рамка шире формата на клетку с каждой стороны: 12 клеток ≈ 0.179 м
TAG_TOTAL_CELLS = TAG36H11_TOTAL_WIDTH + 2 * MARGIN_CELLS
TAG_PLATE_M = TAG_TOTAL_CELLS * CELL_M
TAG_THICK_M = 0.002
PX_PER_CELL = 20
TEXTURE_DIR = "textures"
SIM_WORLDS_MOUNT = "/sim_worlds"  # docker/sim/compose.yaml: src/rob_box_sim/worlds → /sim_worlds


def tag_cells(tag_id: int) -> list[list[int]]:
    """Клетки tag36h11 ``tag_id`` 10×10, строки сверху вниз: 1 — белое, 0 — чёрное.

    То же, что ``apriltag_to_image()``: внешнее кольцо белое, следующее чёрное, биты кода
    от старшего к младшему в клетки ``(bit_x + 1, bit_y + 1)``.
    """
    if tag_id not in TAG36H11_CODES:
        raise KeyError(f"кода tag36h11 id={tag_id} нет в TAG36H11_CODES: {sorted(TAG36H11_CODES)}")
    code = TAG36H11_CODES[tag_id]
    n = TAG36H11_TOTAL_WIDTH
    cells = [[0] * n for _ in range(n)]
    for i in range(n):
        for row, col in ((0, i), (n - 1, i), (i, 0), (i, n - 1)):
            cells[row][col] = 1
    start = (n - TAG36H11_WIDTH_AT_BORDER) // 2
    for i in range(TAG36H11_NBITS):
        if code & (1 << (TAG36H11_NBITS - i - 1)):
            cells[TAG36H11_BIT_Y[i] + start][TAG36H11_BIT_X[i] + start] = 1
    return cells


def with_margin(cells: list[list[int]], margin: int = MARGIN_CELLS) -> list[list[int]]:
    """Добавить белую рамку ``margin`` клеток."""
    width = len(cells[0]) + 2 * margin
    pad = [[1] * width for _ in range(margin)]
    return pad + [[1] * margin + row + [1] * margin for row in cells] + [row[:] for row in pad]


def mirror_columns(cells: list[list[int]]) -> list[list[int]]:
    """Зеркало слева направо (если текстура на грани ложится зеркально)."""
    return [row[::-1] for row in cells]


def png_gray(cells: list[list[int]], px_per_cell: int = PX_PER_CELL) -> bytes:
    """PNG 8-бит серый без зависимостей: клетка → квадрат ``px_per_cell``; 1 → 255, 0 → 0."""
    rows = []
    for row in cells:
        line = b"\x00" + b"".join((b"\xff" if v else b"\x00") * px_per_cell for v in row)
        rows.extend([line] * px_per_cell)
    height, width = len(rows), len(cells[0]) * px_per_cell

    def chunk(kind: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0)
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", ihdr)
        + chunk(b"IDAT", zlib.compress(b"".join(rows), 9))
        + chunk(b"IEND", b"")
    )


@dataclass(frozen=True)
class TagPlacement:
    """Тег на стене: центр (x, y, z) в мире и ``yaw`` — куда смотрит лицо тега (нормаль).

    На потолке (``pitch`` = π/2) лицо смотрит вниз, а ``yaw`` — курс верха рисунка, если смотреть снизу: так же, как
    в раскладке ``rob_box_sim.ceiling_tags`` и у ``rob_box_perception.ceiling_relocalization.CeilingTag``.
    """

    tag_id: int
    x: float
    y: float
    z: float
    yaw: float
    pitch: float = 0.0

    @property
    def name(self) -> str:
        return f"tag36h11_{self.tag_id}"

    @property
    def texture(self) -> str:
        return f"{TEXTURE_DIR}/{self.name}.png"


def tag_model_sdf(tag: TagPlacement, texture_uri: str) -> str:
    """Статическая модель-пластина без collision (лидар её почти не видит: 2 мм от стены).

    Текстура и в albedo, и в emissive: тег светится сам, тень на грани не гасит контраст.
    """
    c, h = TAG_THICK_M, TAG_PLATE_M
    pitch = f"{tag.pitch:.6f}" if tag.pitch else "0"
    pose = f"{tag.x:.4f} {tag.y:.4f} {tag.z:.4f} 0 {pitch} {tag.yaw:.6f}"
    return f"""    <model name="{tag.name}">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>{c:.3f} {h:.4f} {h:.4f}</size></box></geometry>
          <material>
            <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>
            <pbr><metal>
              <albedo_map>{texture_uri}</albedo_map>
              <emissive_map>{texture_uri}</emissive_map>
              <metalness>0</metalness><roughness>1</roughness>
            </metal></pbr>
          </material>
        </visual>
      </link>
    </model>
"""


def add_tags(world_sdf: str, old_name: str, new_name: str, tags: list[TagPlacement], uri_root: str) -> str:
    """Мир ``old_name`` → ``new_name`` с моделями тегов перед ``</world>``."""
    head = f'<world name="{old_name}">'
    if world_sdf.count(head) != 1 or world_sdf.count("</world>") != 1:
        raise ValueError(f"в SDF нет ровно одного мира {old_name!r}")
    ids = [t.tag_id for t in tags]
    if len(set(ids)) != len(ids):
        raise ValueError(f"id тегов повторяются: {ids}")
    models = "".join(tag_model_sdf(t, f"{uri_root}/{t.texture}") for t in tags)
    note = f"<!-- Теги tag36h11 (rob_box_sim.apriltag_world, #4346): {', '.join(map(str, ids))} -->\n"
    return world_sdf.replace(head, f'<world name="{new_name}">', 1).replace(
        "  </world>", f"    {note}{models}  </world>", 1
    )


# ── теги в мирах ──────────────────────────────────────────────────────────────
# polygon (worlds_catalog.polygon): комната x -1.5..10.5, y -3..3, перегородки x=2,4,6,8.
# Высота центра тега 0.55 м — примерно высота камеры OAK-D (base_link z 0.4595 + колесо).
#   21 — западная грань перегородки x=2 (y=+1.0), лицом на запад: видна со спавна по ходу +X;
#   22 — восточная грань западной стены x=-1.5 (y=-1.0), лицом на восток: видна на пути домой;
#   23 — западная грань восточной стены x=10.5 (y=+1.0): видна у дальней цели маршрута.
_FACE = 0.05 + TAG_THICK_M / 2  # полстены + полпластины
POLYGON_TAGS = (
    TagPlacement(21, 2.0 - _FACE, 1.0, 0.55, math.pi),
    TagPlacement(22, -1.5 + _FACE, -1.0, 0.55, 0.0),
    TagPlacement(23, 10.5 - _FACE, 1.0, 0.55, math.pi),
)
# polygon_dock — докстанция (слово владельца 20.12.2026: «будет зарядная станция», «откатать в симе»; #6302).
#   0 — метка станции на восточной грани западной стены x=-1.5 (y=+1.0), лицом на восток, над базой станции;
#   база — низкий ящик у той же стены (лидар на 0.56 м его не видит: станцию находит камера по метке).
POLYGON_DOCK_TAG = TagPlacement(0, -1.5 + _FACE, 1.0, 0.55, 0.0)


@dataclass(frozen=True)
class DockPlacement:
    """База докстанции: ящик на полу у стены, ``yaw`` — куда смотрит его лицевая грань (в комнату)."""

    x: float
    y: float
    yaw: float
    depth: float = 0.12
    width: float = 0.40
    height: float = 0.15
    name: str = "charging_dock"

    def front(self) -> tuple[float, float]:
        """Середина лицевой грани на полу."""
        return (self.x + math.cos(self.yaw) * self.depth / 2, self.y + math.sin(self.yaw) * self.depth / 2)


POLYGON_DOCK = DockPlacement(-1.5 + 0.05 + 0.06, 1.0, 0.0)
# Задняя половина габарита робота (footprint в nav2_params.yaml: x от -0.3036) и зазор до базы в стыковке.
ROBOT_REAR_M = 0.3036
DOCK_GAP_M = 0.01


def docked_base_pose(dock: DockPlacement, rear: float = ROBOT_REAR_M, gap: float = DOCK_GAP_M) -> tuple[float, float, float]:
    """Поза base_footprint робота, стоящего на станции задом (лицом в комнату): x, y, курс."""
    fx, fy = dock.front()
    d = rear + gap
    return (fx + math.cos(dock.yaw) * d, fy + math.sin(dock.yaw) * d, dock.yaw)


def dock_model_sdf(dock: DockPlacement) -> str:
    """Статическая база станции с collision (робот упирается в неё, как в настоящую)."""
    size = f"{dock.depth:.3f} {dock.width:.3f} {dock.height:.3f}"
    pose = f"{dock.x:.4f} {dock.y:.4f} {dock.height / 2:.4f} 0 0 {dock.yaw:.6f}"
    return f"""    <model name="{dock.name}">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>{size}</size></box></geometry>
          <material><ambient>0.15 0.15 0.15 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material>
        </visual>
      </link>
    </model>
"""


# polygon_dock_ceiling — та же станция и метки на потолке над заездом (слово владельца 29.12.2026: «прилтаги, чтоб были
#   видны потолочной камерой»). Камера робота стоит на 0,17 м позади базы и на 6,5 см левее, смотрит вверх; с пола до
#   потолка 2,5 м она видит вдоль хода около 0,54 м (плашка целиком), поэтому метки идут рядом с шагом 0,45 м: на всём
#   заезде видна хотя бы одна. Первая — над камерой робота, стоящего на станции. Самого потолка в мире нет: плашки висят.
#   Пятая — запас на подъезд: Nav2 ставит робота в начало заезда с допуском, и до 1,23 м от места (проба 29.12) четырёх
#   меток не хватило: последняя ушла из кадра, сервер ответил отказом.
DOCK_CEILING_Z = 2.5
CEILING_CAMERA_IN_BASE = (-0.170663, 0.065)  # rob_box.xacro, звено ceiling_camera
DOCK_CEILING_STEP_M = 0.45
DOCK_CEILING_COUNT = 5
DOCK_CEILING_FIRST_ID = 40  # 100–151 заняты потолком здания (rob_box_sim.ceiling_tags)


def dock_ceiling_tags(dock: DockPlacement) -> tuple[TagPlacement, ...]:
    """Метки на потолке над линией заезда: первая — над потолочной камерой стоящего на станции робота."""
    x, y, yaw = docked_base_pose(dock)
    c, s = math.cos(yaw), math.sin(yaw)
    tags = []
    for i in range(DOCK_CEILING_COUNT):
        along = CEILING_CAMERA_IN_BASE[0] + i * DOCK_CEILING_STEP_M
        across = CEILING_CAMERA_IN_BASE[1]
        tags.append(
            TagPlacement(
                DOCK_CEILING_FIRST_ID + i,
                round(x + c * along - s * across, 4),
                round(y + s * along + c * across, 4),
                DOCK_CEILING_Z,
                yaw,
                math.pi / 2,
            )
        )
    return tuple(tags)


POLYGON_DOCK_CEILING_TAGS = dock_ceiling_tags(POLYGON_DOCK)


def dock_layout(dock: DockPlacement, tags: tuple[TagPlacement, ...]) -> dict:
    """Раскладка потолочных меток станции в кадре ``dock``: это ``base_footprint`` робота, стоящего на станции.

    Читает её ``rob_box_perception.dock_ceiling_pose``. На роботе такой файл снимают с места: робот стоит на станции.
    """
    x, y, yaw = docked_base_pose(dock)
    c, s = math.cos(yaw), math.sin(yaw)
    entries = {}
    for tag in tags:
        dx, dy = tag.x - x, tag.y - y
        entries[str(tag.tag_id)] = {
            "x": round(c * dx + s * dy, 4),
            "y": round(-s * dx + c * dy, 4),
            "z": tag.z,
            "yaw": round(math.atan2(math.sin(tag.yaw - yaw), math.cos(tag.yaw - yaw)), 6),
        }
    return {"version": 1, "frame": "dock", "family": "36h11", "size": TAG_BLACK_M, "tags": entries}


TAG_WORLDS = {
    "polygon_tags": ("polygon", POLYGON_TAGS),
    "polygon_dock": ("polygon", (POLYGON_DOCK_TAG,)),
    "polygon_dock_ceiling": ("polygon", (POLYGON_DOCK_TAG, *POLYGON_DOCK_CEILING_TAGS)),
}
WORLD_DOCKS = {"polygon_dock": POLYGON_DOCK, "polygon_dock_ceiling": POLYGON_DOCK}
WORLD_DOCK_LAYOUTS = {"polygon_dock_ceiling": (POLYGON_DOCK, POLYGON_DOCK_CEILING_TAGS)}


def write_tag_world(worlds_dir: Path, name: str) -> list[Path]:
    """Записать ``<name>.sdf`` и текстуры его тегов в ``worlds_dir``."""
    base, tags = TAG_WORLDS[name]
    text = (worlds_dir / f"{base}.sdf").read_text(encoding="utf-8").replace("\r\n", "\n")
    out = [worlds_dir / f"{name}.sdf"]
    world = add_tags(text, base, name, list(tags), SIM_WORLDS_MOUNT)
    if name in WORLD_DOCKS:
        note = "<!-- Докстанция (rob_box_sim.apriltag_world, #6302) -->\n"
        world = world.replace("  </world>", f"    {note}{dock_model_sdf(WORLD_DOCKS[name])}  </world>", 1)
    out[0].write_text(world, encoding="utf-8", newline="\n")
    if name in WORLD_DOCK_LAYOUTS:
        out.append(worlds_dir / f"{name}.dock_tags.json")
        layout = json.dumps(dock_layout(*WORLD_DOCK_LAYOUTS[name]), indent=2) + "\n"
        out[-1].write_text(layout, encoding="utf-8", newline="\n")
    (worlds_dir / TEXTURE_DIR).mkdir(exist_ok=True)
    for t in tags:
        path = worlds_dir / t.texture
        path.write_bytes(png_gray(with_margin(tag_cells(t.tag_id))))
        out.append(path)
    return out


def main(argv: list[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else argv
    if len(args) != 1:
        print("usage: python3 -m rob_box_sim.apriltag_world <каталог worlds>", file=sys.stderr)
        return 2
    for name in TAG_WORLDS:
        for path in write_tag_world(Path(args[0]), name):
            print(path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
