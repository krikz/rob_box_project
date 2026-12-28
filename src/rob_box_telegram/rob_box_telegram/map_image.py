"""Карта робота картинкой: решётка RTAB-Map (``nav_msgs/OccupancyGrid``) - PNG; где робот - красная точка со стрелкой.

Для /photo_map и «покажи карту», «где ты на карте?» (``camera_photo``). PNG пишет сам: numpy и zlib, без Pillow -
его нет в окружении тестов бота.
"""

from __future__ import annotations

import math
import struct
import zlib
from typing import NamedTuple, Optional, Tuple

import numpy as np

#: Короткая сторона картинки - не меньше, длинная - не больше, пикс.
MIN_SIDE, MAX_SIDE = 400, 1200
#: Робот на карте: круг такого радиуса, м (не меньше :data:`MIN_DOT_PX`), стрелка курса - вдвое длиннее.
DOT_M, MIN_DOT_PX = 0.18, 4
ROBOT, HEADING = (220, 40, 40), (120, 0, 0)


class Pose(NamedTuple):
    """Где робот в кадре карты: метры и курс в радианах (``map_pose.MapPose`` тула)."""

    x: float
    y: float
    theta: float


def occupancy_png(grid) -> bytes:
    """Решётка - PNG без отметки (/photo_map)."""
    return marked_png(grid, None)[0]


def marked_png(grid, pose: Optional[Pose]) -> Tuple[bytes, bool]:
    """Решётка - PNG: серое - неизвестно (-1), светлое - свободно (0), тёмное - занято (100), между ними - оттенки;
    и отмечен ли робот. Отметки нет, если позы нет, робот вне карты или карта повёрнута (``origin`` с поворотом:
    где он, не посчитать честно).

    В ROS ось y смотрит вверх - картинку переворачиваем. Маленькую карту увеличиваем, большую уменьшаем:
    «пиксель» карты остаётся квадратом. Размеры не сходятся с данными - ``ValueError``."""
    h, w = grid.info.height, grid.info.width
    data = np.array(grid.data, dtype=np.int8).reshape(h, w)
    rgb = np.full((h, w, 3), 128, dtype=np.uint8)
    rgb[data == 0] = (235, 235, 235)
    rgb[data == 100] = (20, 20, 20)
    mask = (data > 0) & (data < 100)
    if mask.any():
        shade = (235 - data[mask].astype(np.float32) * 2.1).clip(0, 235).astype(np.uint8)
        rgb[mask] = np.stack([shade, shade, shade], axis=-1)
    picture, scale = _scaled(np.flipud(rgb))
    spot = _spot(grid, pose, scale)
    if spot is not None:
        _mark(picture, *spot)
    return _png(picture), spot is not None


def _spot(grid, pose: Optional[Pose], scale: float) -> Optional[Tuple[float, float, float, float]]:
    """Где на картинке робот: строка, столбец, курс и радиус точки, пикс. Нельзя отметить - ``None``."""
    origin = getattr(grid.info, "origin", None)
    if pose is None or origin is None or not _upright(origin):
        return None
    resolution = float(grid.info.resolution) or 1.0
    col = (pose.x - origin.position.x) / resolution
    row = grid.info.height - 1 - (pose.y - origin.position.y) / resolution
    if not (0 <= col < grid.info.width and 0 <= row < grid.info.height):
        return None
    return (row + 0.5) * scale, (col + 0.5) * scale, pose.theta, max(MIN_DOT_PX, DOT_M / resolution * scale)


def _upright(origin) -> bool:
    """Карта не повёрнута: поворот ``origin`` - единичный."""
    turn = getattr(origin, "orientation", None)
    return turn is None or abs(abs(float(turn.w)) - 1.0) < 1e-3


def _mark(picture: np.ndarray, row: float, col: float, theta: float, radius: float) -> None:
    """Красный круг и тёмная стрелка курса от него; ось y карты на картинке смотрит вверх."""
    rows, cols = np.ogrid[: picture.shape[0], : picture.shape[1]]
    picture[(rows - row) ** 2 + (cols - col) ** 2 <= radius**2] = ROBOT
    for step in np.linspace(radius, 2.4 * radius, num=int(3 * radius) + 2):  # от края круга наружу
        r, c = int(round(row - step * math.sin(theta))), int(round(col + step * math.cos(theta)))
        picture[max(0, r - 1) : r + 2, max(0, c - 1) : c + 2] = HEADING


def _scaled(rgb: np.ndarray) -> Tuple[np.ndarray, float]:
    """Без сглаживания: увеличить в целое число раз до ``MIN_SIDE`` по длинной стороне или прорядить до ``MAX_SIDE``;
    и во сколько раз изменилась клетка."""
    longest = max(rgb.shape[0], rgb.shape[1], 1)
    if longest > MAX_SIDE:
        step = math.ceil(longest / MAX_SIDE)
        return np.ascontiguousarray(rgb[::step, ::step]), 1.0 / step
    times = max(1, min(MIN_SIDE // longest, MAX_SIDE // longest))
    return (rgb.repeat(times, axis=0).repeat(times, axis=1) if times > 1 else rgb.copy()), float(times)


def _png(rgb: np.ndarray) -> bytes:
    """RGB 8 бит без фильтров строк: заголовок, сжатые строки, конец."""
    h, w = rgb.shape[0], rgb.shape[1]
    rows = np.concatenate([np.zeros((h, 1), dtype=np.uint8), np.ascontiguousarray(rgb).reshape(h, w * 3)], axis=1)

    def chunk(kind: bytes, body: bytes) -> bytes:
        return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body) & 0xFFFFFFFF)

    head = struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)
    body = zlib.compress(rows.tobytes(), 6)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", head) + chunk(b"IDAT", body) + chunk(b"IEND", b"")
