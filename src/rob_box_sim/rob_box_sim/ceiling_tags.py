"""Потолочные AprilTag в building (#5877). Позиции для OBJ и для потребителя в системе world."""

from __future__ import annotations

import json
import math
from collections.abc import Iterable

from rob_box_sim.interior_mesh import Interior

from rob_box_sim import apriltag_world as aw
from rob_box_sim import building_floor as bf

FIRST_ID = 100
# В атласе 8 × 8 мест. В каждом 16 × 16 клеток, из них 12 × 12 идут на табличку.
_COLS, _ROWS, _PITCH = 8, 8, 16


def _centers() -> Iterable[tuple[float, float]]:
    # 100–107. Минимальный интервал по коридору 5 м. Шаг 6 м проходит между светильниками.
    for x in range(6, 52, 6):
        yield x, 0
    # 108–111. Старт, проход от тамбура, вахта, северная сторона холла.
    yield from ((0, 0), (-4, 0), (-2, -4.05), (-1.2, 4))
    # 112–151. Первая над остановкой с учётом смещения камеры назад и недоезда Nav2.
    # Вторая над проходом вглубь, у второй двери либо в свободной части площадки.
    for room in bf.ROOMS:
        doors = bf.room_doors(room)
        x = bf.room_point(room).x
        y = math.copysign(2.25, doors[0].at)
        yield x, y
        if len(doors) > 1:
            yield doors[1].center, y
        elif room.id == "stairs":
            yield room.x0 + 0.9, y
        elif room.id == "aud_102":
            yield room.x1 - 1, y
        else:
            yield x, math.copysign(3.75, y)


def _uv(index: int) -> tuple[float, float, float, float]:
    row, col = divmod(index, _COLS)
    if row >= _ROWS:
        raise ValueError("закончились ID потолочных меток 36h11")
    pad = (1 - aw.TAG_TOTAL_CELLS / _PITCH) / 2
    return (col + pad) / _COLS, 1 - (row + 1 - pad) / _ROWS, (col + 1 - pad) / _COLS, 1 - (row + pad) / _ROWS


def add(scene: Interior, height: float) -> bytes:
    """Смотрим снизу. Верх рисунка вдоль +X, вправо +Y, нормаль -Z. Курс верха в радианах."""
    z = round(height - 0.010, 3)  # 6 мм ниже кассет, без совпадающих поверхностей
    h = aw.TAG_PLATE_M / 2
    tags = {}
    for i, (cx, cy) in enumerate(_centers()):
        x, y = round(cx, 4), round(cy, 4)
        tags[FIRST_ID + i] = {"x": x, "y": y, "z": z, "yaw": 0.0}
        scene.quad(
            "ceiling_tags",
            (x - h, y - h, z),
            (x - h, y + h, z),
            (x + h, y + h, z),
            (x + h, y - h, z),
            uv=_uv(i),
        )
    layout = {"version": 1, "frame": "world", "family": "36h11", "size": aw.TAG_BLACK_M, "tags": tags}
    return (json.dumps(layout, indent=2) + "\n").encode("ascii")


def atlas_png() -> bytes:
    """Только для пересборки worlds/interior/ceiling_tags.png. Генератору мира OpenCV не нужен."""
    import cv2

    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    cells = [[1] * (_COLS * _PITCH) for _ in range(_ROWS * _PITCH)]
    size = aw.TAG36H11_WIDTH_AT_BORDER
    offset = (_PITCH - size) // 2
    for index in range(_ROWS * _COLS):
        tag_id = FIRST_ID + index
        row, col = divmod(index, _COLS)
        start = col * _PITCH + offset
        # У OpenCV рисунок повёрнут на 180° относительно apriltag_to_image (см. apriltag_world.tag_cells).
        bits = cv2.aruco.generateImageMarker(dictionary, tag_id, size)[::-1, ::-1]
        for j, line in enumerate(bits):
            cells[row * _PITCH + offset + j][start : start + size] = line.tolist()
    return aw.png_gray(cells, px_per_cell=8)
