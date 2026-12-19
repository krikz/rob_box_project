"""Визуальный слой для съёмки в building. На высоте gpu_lidar (0,59 м) сохраняем все грани исходных коробок."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

from rob_box_sim.interior_mesh import Interior

from rob_box_sim import building_floor as bf
from rob_box_sim import ceiling_tags, stage_new_year

_HEIGHT = 3.12
# Ячейки signs.png закреплены за кабинетами, порядок обхода этажа не влияет на надписи.
_SIGNS = (
    "aud_101",
    "aud_102",
    "dept_103",
    "stairs",
    "canteen",
    "dean",
    "library",
    "wc",
    "room_201",
    "room_207",
    "room_202",
    "room_208",
    "room_203",
    "room_209",
    "room_204",
    "room_210",
    "room_205",
    "room_211",
    "room_206",
    "room_212",
)


def _finish_planes(s):
    # Швы терраццо и кассетного потолка. Шаг 75 см, центр прохода по шву.
    s.tile("stonegrey", 22, 0, _HEIGHT, 60, 15, down=True)
    for i in range(80):
        for j in range(20):
            x, y = -8 + 0.75 * (i + 0.5), -7.5 + 0.75 * (j + 0.5)
            if x < -6 and abs(y) > 1.5:
                continue
            s.tile("stone", x, y, 0.002, 0.746, 0.746)
            s.tile("chalkwhite", x, y, _HEIGHT - 0.004, 0.738, 0.738, down=True)
    for side in (-1, 1):
        for offset, width, finish in ((0.93, 0.085, "ink"), (0.85, 0.018, "brass")):
            s.tile(finish, 28, side * offset, 0.004, 48, width)
    for x in range(-5, 52, 3):
        for y in (-6, -3, 0, 3, 6):
            s.box("steel", x, y, 3.09, 1.25, 0.36, 0.065)
            s.tile("lamp", x, y, 3.055, 1.19, 0.30, down=True)


def _wall(s, b):
    x, w, tone = b.cx, b.sx, "linen"
    lobby = b.name.startswith("partition_") and b.cx == bf.CORRIDOR_X0
    if b.name.startswith("corridor_"):
        colors = ("sand", "clay") if b.cy > 0 else ("sky", "celadon")
        tone = colors[b.cx >= bf.WING_SPLIT_X]
        # Концы стены заняты косяками. У них тот же контур, отделка не накладывается на стену.
        left = 0.09 if b.cx - b.sx / 2 > bf.CORRIDOR_X0 else 0
        right = 0.09 if b.cx + b.sx / 2 < bf.X_EAST else 0
        x += (left - right) / 2
        w -= left + right
        if s.new_year:
            stage_new_year.corridor(s, x, b.cy, w)
    for finish, low, high, trim in (
        ("graphite", 0, 0.095, 0.014),
        (tone, 0.095, 0.96, 0),
        ("oak", 0.96, 1.025, 0.018),
        ("plaster", 1.025, _HEIGHT, 0),
        ("linen", 2.99, 3.08, 0.015),
    ):
        if lobby and low > 0:
            continue
        s.box(finish, x, b.cy, (low + high) / 2, w + trim, b.sy + trim, high - low)
    if lobby:
        s.box("slats", x, b.cy, (_HEIGHT + 0.095) / 2, w, b.sy, _HEIGHT - 0.095)
    if b.name.startswith("corridor_") and w > 3:
        sign = 1 if b.cy > 0 else -1
        s.panel("notice", x, b.cy - sign * 0.063, 1.66, 1.44, 0.95, 0, -sign)


def _doors(s, room, side):
    key = _SIGNS.index(room.id)
    for d in bf.room_doors(room):
        s.box("plaster", d.center, d.at, 2.71, d.width + 0.18, bf.WALL_T, 0.82)
        s.box("oak", d.center, d.at, 2.25, d.width + 0.18, 0.15, 0.10)
        for x in (d.lo - 0.045, d.hi + 0.045):
            s.box("oak", x, d.at, 1.1, 0.09, bf.WALL_T, 2.2)
            s.box("graphite", x, d.at, 0.066, 0.094, 0.12, 0.132)
        s.box("chalkwhite", d.hi + 0.21, d.at + side * 0.062, 1.14, 0.093, 0.025, 0.094)
        s.panel(key, d.center, d.at - side * 0.052, 2.53, 0.91, 0.34, 0, -side)
        s.panel(key, d.hi + 0.41, d.at - side * 0.062, 1.53, 0.49, 0.185, 0, -side)
        # Торцевой указатель читается по ходу движения в обе стороны.
        x, y = d.lo - 0.15, side * 0.865
        s.box("ink", x, y, 1.99, 0.052, 0.48, 0.21)
        for nx in (-1, 1):
            s.panel(key, x + 0.028 * nx, y, 1.99, 0.47, 0.18, nx, 0)


def _wayfinding(s):
    for x, key in ((4.3, 24), (27.1, 25)):
        for y in (-0.48, 0.48):
            s.box("graphite", x, y, 2.865, 0.018, 0.018, 0.51)
        s.box("ink", x, 0, 2.38, 0.085, 1.37, 0.5)
        s.panel(key, x - 0.045, 0, 2.38, 1.32, 0.48, -1, 0)
        s.panel(23 if x < 5 else 26, x + 0.045, 0, 2.38, 1.32, 0.48, 1, 0)
    for side, key in ((1, 20), (-1, 28)):
        s.box("brass", 3.912, side * 2.78, 1.43, 0.066, 1.95, 0.745)
        s.panel(key, 3.875, side * 2.78, 1.43, 1.91, 0.708, -1, 0)
        s.panel("notice", 3.945, side * 5.45, 1.64, 2.1, 1.36, -1, 0)
    s.box("plaster", -6, 0, 2.66, 0.1, 1.8, 0.92)
    s.panel(23, -5.945, 0, 2.48, 0.84, 0.32, 1, 0)
    s.panel("notice", 51.942, 0, 1.54, 1.78, 1.19, -1, 0)


def _plant(s, x, y, z, scale=1):
    r = 0.12 * scale
    s.tile("shade", x, y, z + 0.002, 3.8 * r, 3.8 * r)
    s.pot("rust", x, y, z, 0.71 * r, r, 1.48 * r)
    s.pot("sand", x, y, z + 1.37 * r, r, r, 0.16 * r)
    s.tile("coffee", x, y, z + 1.47 * r, 1.41 * r, 1.41 * r)
    for i in range(15):
        a = i * 2.4
        dx, dy = r * math.cos(a), r * math.sin(a)
        reach = 0.45 + i * 0.103
        h = z + r * (4.8 - 0.17 * i)
        u, v = x + dx * reach * 0.52, y + dy * reach * 0.52
        mid = z + (h - z) * 0.83
        points = (
            (x, y, z + r),
            (u - 0.34 * dy, v + 0.34 * dx, mid),
            (x + dx * reach, y + dy * reach, h),
            (u + 0.34 * dy, v - 0.34 * dx, mid),
        )
        for face in (points, points[::-1]):
            s.quad(("pine", "leaf", "olive")[i % 3], *face)


def _window(s, x, side, width):
    # Заглублённый вид во двор, рама со штапиком, импостами и подоконником.
    s.panel("snow" if s.new_year else "garden", x, side * 7.44, 1.98, width, 1.84, 0, -side)
    for z in (1.07, 2.45, 2.89):
        s.box("chalkwhite", x, side * 7.38, z, width + 0.09, 0.105, 0.055)
    for dx in (-0.5, -0.17, 0.17, 0.5):
        s.box("chalkwhite", x + dx * width, side * 7.37, 1.98, 0.065, 0.13, 1.86)
    s.box("oak", x, side * 7.31, 1.055, width + 0.22, 0.31, 0.06)
    s.box("linen", x, side * 7.32, 2.86, width + 0.18, 0.14, 0.13)


def _backdrop(s, r, side):
    x = (r.x0 + r.x1) / 2
    if r.id in ("aud_101", "aud_102"):
        q = r.x0 + 1.94
        s.box("oak", q, 7.40, 1.7, 3.43, 0.085, 1.59)
        s.panel("chalk", q, 7.35, 1.7, 3.34, 1.50)
        s.box("steel", q, 7.30, 0.98, 3.4, 0.15, 0.036)
        s.box("paper", q - 0.5, 7.26, 1.01, 0.12, 0.02, 0.02)
        _window(s, x + 1.78, side, r.x1 - x - 1)
        _plant(s, r.x1 - 0.67, 7.29, 1.09)
    elif r.id == "canteen":
        s.panel("slats", x, -7.435, 1.86, 5.9, 1.97, 0, 1)
        for key, dx in ((21, 0), (30, 1.96), ("chalk", -1.96)):
            s.panel(key, x + dx, -7.411, 1.99, 1.74, 0.71, 0, 1)
        for dx in (-3.95, 3.95):
            _window(s, x + dx, side, 1.45)
        for dx in (-2, 0, 2):
            s.box("graphite", x + dx, -4.41, 2.85, 0.018, 0.018, 0.53)
            s.pot("ink", x + dx, -4.41, 2.43, 0.22, 0.07, 0.17)
            s.tile("lamp", x + dx, -4.41, 2.435, 0.303, 0.303, down=True)
    elif r.id != "wc":
        _window(s, x, side, min(3.21, r.x1 - r.x0 - 0.55))
    if r.id.startswith("room_"):
        # У каждого преподавателя своя стена: доска, объявления или полка с книгами.
        key = _SIGNS.index(r.id)
        motif = ("books", "notice", "chalk")[key % 3]
        s.box("oak", r.x1 - 0.09, side * 4.85, 1.71, 0.075, 2.28, 1.46)
        s.panel(motif, r.x1 - 0.14, side * 4.85, 1.71, 2.19, 1.37, -1, 0)
        s.panel(key, r.x0 + 0.062, side * 2.69, 1.46, 0.63, 0.235, 1, 0)
    if r.id not in ("wc", "stairs"):
        s.panel("notice", r.x0 + 0.061, side * 4.32, 1.71, 1.65, 1.1, 1, 0)
        s.panel(31, r.x0 + 0.062, side * 4.32, 2.41, 0.7, 0.25, 1, 0)


def _mug(s, x, y, z, tone):
    s.tile("shade", x, y, z + 0.002, 0.18, 0.18)
    s.pot(tone, x, y, z, 0.037, 0.048, 0.114)
    s.pot("paper", x, y, z + 0.114, 0.049, 0.049, 0.007)
    s.tile("coffee", x, y, z + 0.116, 0.068, 0.068)
    s.box(tone, x + 0.06, y, z + 0.07, 0.04, 0.018, 0.05)


def _monitor(s, x, y, z, *, keyboard=True):
    s.box("graphite", x, y, z + 0.013, 0.27, 0.15, 0.026)
    s.box("steel", x, y, z + 0.138, 0.057, 0.044, 0.23)
    s.box("graphite", x, y, z + 0.332, 0.57, 0.055, 0.345)
    s.box("rubber", x, y, z + 0.339, 0.54, 0.06, 0.298)
    facing = 1 if y > 0 else -1
    if keyboard:
        s.box("seat", x, y + facing * 0.175, z + 0.014, 0.42, 0.133, 0.028)
    s.panel(20, x, y + facing * 0.032, z + 0.34, 0.515, 0.21, 0, facing)
    s.panel("steel", x, y - facing * 0.032, z + 0.34, 0.08, 0.025, 0, -facing)
    s.tile("shade", x, y, z + 0.002, 0.66, 0.35)


def _books(s, x, y, z):
    s.tile("shade", x, y, z + 0.002, 0.45, 0.32)
    for i, cover in enumerate(("ink", "rust", "blue")):
        s.box(cover, x + 0.022 * i, y, z + 0.013, 0.25, 0.185, 0.026)
        s.box("linen", x + 0.025 * i, y, z + 0.013, 0.244, 0.188, 0.018)
        z += 0.027


def _desk(s, b, kind, active=False):
    x, y, w, d, h = b.cx, b.cy, b.sx, b.sy, b.height
    # Цельный подстольный экран пересекает горизонтальный луч на исходном контуре стола.
    s.box("oak", x, y, h - 0.036, w, d, 0.072)
    s.box("seat" if kind == "desk" else "oak", x, y, h - 0.208, w, d, 0.272)
    s.box("graphite", x, y, h - 0.084, w + 0.006, d + 0.006, 0.021)
    for sign in (-1, 1):
        for end in (-1, 1):
            s.box("graphite", x + sign * (w / 2 - 0.06), y + end * (d / 2 - 0.06), 0.225, 0.059, 0.059, 0.45)
    if kind == "desk":
        if active:
            # В режиме перемены клавиатура закреплена перед руками сидящего.
            _monitor(s, x, y, h, keyboard=False)
        elif int(x / 4) % 3 == 0:
            s.box("paper", x, y, h + 0.01, 0.44, 0.28, 0.02)
            s.box("blue", x - 0.06, y - 0.02, h + 0.026, 0.017, 0.16, 0.013)
            _plant(s, x + 0.49, y + 0.09, h, 0.85)
        else:
            _monitor(s, x + 0.12, y - math.copysign(0.04, y), h)
        _books(s, x - 0.46, y - 0.05, h)
        _mug(s, x + 0.50, y - 0.17, h, "rust" if y > 0 else "blue")
    elif kind == "desks":
        for i in range(1, 4):
            q = x + w * (i / 4 - 0.5)
            s.box("graphite", q, y, 0.22, 0.043, d - 0.09, 0.44)
            s.box("brass", q, y, 0.792, 0.009, d, 0.021)
        _books(s, x + w * 0.31, y, h)
        s.box("paper", x - 0.38, y, h + 0.01, 0.46, 0.29, 0.02)
        s.box("blue", x - 0.27, y, h + 0.024, 0.15, 0.013, 0.012)
        _mug(s, x - 0.05, y, h, "ink")
    else:
        _mug(s, x + 0.22, y, h, "chalkwhite")
        if (x + y) % 3 < 1.6:
            _plant(s, x - 0.23, y + 0.08, h, 0.6)
        else:
            _books(s, x - 0.22, y - 0.01, h)
        s.box("linen", x + 0.03, y + 0.19, h + 0.065, 0.12, 0.064, 0.13)


def _shelves(s, b):
    x, y, w, d = b.cx, b.cy, b.sx, b.sy
    s.box("oak", x, y, 0.9, w, d, 1.8)
    s.box("ink", x, y, 0.059, w + 0.01, d + 0.01, 0.118)
    s.box("oak", x, y, 1.824, w + 0.056, d + 0.056, 0.048)
    along = w > d
    length = max(w, d)
    n = round(length / 2)
    for i in range(n):
        offset = length * ((i + 0.5) / n - 0.5)
        for side in (-1, 1):
            dx, dy = (0, side) if along else (side, 0)
            q = x + dx * (w / 2 + 0.002) + offset * abs(dy)
            t = y + dy * (d / 2 + 0.002) + offset * abs(dx)
            s.panel("books", q, t, 1.27, length / n - 0.076, 0.97, dx, dy)
            for sign in (-1, 1):
                s.box("brass", q + sign * 0.068 * dy, t + sign * 0.068 * dx, 0.703, 0.023, 0.023, 0.073)
    _plant(s, x - w * 0.21, y, 1.848, 1.23)
    if along:
        _books(s, x + w * 0.29, y, 1.848)


def _counter(s, b):
    x, y, h = b.cx, b.cy, b.height
    s.box("ink", x, y, (h - 0.07) / 2, b.sx, b.sy, h - 0.07)
    s.box("oak", x, y, h - 0.035, b.sx + 0.065, b.sy + 0.055, 0.07)
    s.box("brass", x, y, 0.174, b.sx + 0.012, b.sy + 0.012, 0.033)
    _plant(s, x - b.sx / 2 + 0.26, y, h, 1.42)
    _monitor(s, x + 0.68, y, h)
    if b.name == "hall_reception":
        s.panel(22, x, y + 0.409, 0.829, 0.704, 0.247, 0, 1)
        _books(s, x - 0.73, y, h)
    else:
        s.box("graphite", x - 1.42, y, h + 0.214, 0.71, 0.42, 0.428)
        for i in range(6):
            _mug(s, x + 1.6 + i * 0.16, y, h, "chalkwhite")


def _fixtures(s, b, kind):
    x, y, w, d, h = b.cx, b.cy, b.sx, b.sy, b.height
    if kind == "flight":
        # Раскраска подступёнка сохраняет на месте исходный торец пролёта.
        s.box("stone", x, y, 0.32, w, d, 0.64)
        for i in range(1, 4):
            s.box("steel", x, y - d / 2, 0.16 * i, w, 0.006, 0.02)
        for i in range(14):
            s.box("stone", x, y - d / 2 + (i + 0.5) * 0.28, 0.72 + i * 0.16, w, 0.28, 0.16)
            s.box("graphite", x, y - d / 2 + i * 0.28, 0.79 + i * 0.16, w, 0.026, 0.032)
        q = x - w / 2 + 0.1
        for i in range(0, 11, 2):
            s.box("steel", q, y - d / 2 + i * 0.28, 1.2 + i * 0.16, 0.04, 0.04, 0.92)
        for side in (-1, 1):
            s.quad(
                "oak",
                (q, -side * 1.4 + y - 0.6, 2.43 - side * 0.8),
                (q, side * 1.4 + y - 0.6, 2.43 + side * 0.8),
                (q, side * 1.4 + y - 0.6, 2.50 + side * 0.8),
                (q, -side * 1.4 + y - 0.6, 2.50 - side * 0.8),
            )
    elif kind == "stand":
        s.box("oak", x, y, 0.9, w, d, h)
        s.panel("notice", x, y - d / 2 - 0.005, 1.265, 1.43, 0.97)
        s.panel(31, x, y - d / 2 - 0.005, 1.88, 0.8, 0.25)
    elif kind == "column":
        s.box("slats", x, y, _HEIGHT / 2, w, d, _HEIGHT)
        for z in (0.1, 2.96):
            s.box("ink", x, y, z, 0.44, 0.44, 0.2)
    else:
        s.box("celadon", x, y, h / 2, w, d, h)
        if kind == "stall":
            s.box("steel", x - 0.31, y + 0.78, 1.03, 0.04, 0.06, 0.16)
        else:
            s.box("paper", x, y, h, w, d, 0.16)
            s.box("steel", x + 0.35, y, h + 0.16, 0.052, 0.045, 0.22)


def _furniture(s, b, kind, *, active_desk=False):
    s.tile("shade", b.cx, b.cy, 0.006, b.sx * 1.35 + 0.53, b.sy * 1.35 + 0.53)
    if kind in ("desk", "desks", "table"):
        _desk(s, b, kind, active_desk)
    elif kind in ("shelf", "cabinet"):
        _shelves(s, b)
    elif kind in ("reception", "counter"):
        _counter(s, b)
    else:
        _fixtures(s, b, kind)


def _hall(s):
    _wayfinding(s)
    for x in (-3.54, 1.54):
        _window(s, x, 1, 3.8)
    s.panel("slats", -2, -7.44, 2.00, 4.23, 1.95, 0, 1)
    s.panel(20, -2, -7.41, 2.18, 2.38, 0.88, 0, 1)
    _window(s, 1.93, -1, 2.75)
    for b in bf.HALL_ITEMS:
        if s.new_year and b.name == "hall_column_ne":
            stage_new_year.tree(s, b)
        else:
            _furniture(s, b, b.name.split("_")[1])


def _walls_link(root):
    link = root.find("world/model[@name='building_walls']/link[@name='walls']")
    if link is None:
        raise ValueError("--interior требует мир building")
    boxes = bf.floor_boxes()
    visuals = link.findall("visual")
    if len(visuals) != len(boxes):
        raise ValueError("изменилось количество объектов building")
    for visual, b in zip(visuals, boxes):
        size = tuple(map(float, visual.findtext("geometry/box/size", "").split()))
        pose = tuple(map(float, visual.findtext("pose", "").split()))
        if size != (b.sx, b.sy, b.height) or pose != (round(b.cx, 3), round(b.cy, 3), b.height / 2, 0, 0, 0):
            raise ValueError(f"изменился план building возле {b.name}")
        link.remove(visual)
    return link


def decorate(
    text: str, source: Path, out: Path, figures, *, new_year=False, tag_layout: Path | None = None, active_desks=()
) -> str:
    """Заменяет только визуалы building_walls. Коллизии и исходный SDF остаются без изменений."""
    root = ET.fromstring(text)
    link = _walls_link(root)
    s = Interior(new_year=new_year)
    _finish_planes(s)
    layout = ceiling_tags.add(s, _HEIGHT) if tag_layout is not None else None
    for b in bf.floor_boxes():
        if b.name.startswith(("corridor_", "partition_", "outer_", "vestibule_")):
            _wall(s, b)
    _hall(s)
    if new_year:
        stage_new_year.common_areas(s)
    for room in bf.ROOMS:
        side = 1 if room.side == "north" else -1
        _doors(s, room, side)
        _backdrop(s, room, side)
        if new_year:
            stage_new_year.room_decor(s, room, side)
        for item, b in zip(room.items, bf.room_items(room)):
            _furniture(s, b, item.name.split("_")[0], active_desk=room.id in active_desks)
    for f in figures:
        ahead = 0.19 if f.sits else 0.03
        s.tile("shade", f.x + ahead * math.cos(f.yaw), f.y + ahead * math.sin(f.yaw), 0.007, 1.16, 1.24)
    s.write(link, out.parent / "interior", source, out.stem)
    if tag_layout is not None and layout is not None:
        tag_layout.write_bytes(layout)
    ET.indent(root)
    return ET.tostring(root, encoding="unicode") + "\n"
