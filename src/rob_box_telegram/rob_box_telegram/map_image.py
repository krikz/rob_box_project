"""Карта робота картинкой: решётка RTAB-Map (``nav_msgs/OccupancyGrid``) - PNG; где робот - красная точка со стрелкой.

Для /photo_map и «покажи карту», «где ты на карте?» (``camera_photo``). PNG пишет сам: numpy и zlib, без Pillow -
его нет в окружении тестов бота.
"""

from __future__ import annotations

import math
import struct
import zlib
from typing import List, NamedTuple, Optional, Sequence, Tuple

import numpy as np

#: Длинная сторона картинки - не меньше (увеличение в целое число раз) и не больше, пикс. Карта мастерской 28.12.2026 -
#: 76×88 клеток: при 400 картинка выходила 304×352 и в Телеграме на телефоне была мелкой и мыльной при увеличении.
MIN_SIDE, MAX_SIDE = 800, 1200
#: Кружки и цифры точек рисуются в своих пикселях на каждые столько пикселей длинной стороны (на 800 - вдвое крупнее).
MARK_SIDE = 400
#: Робот на карте: круг такого радиуса, м (не меньше :data:`MIN_DOT_PX`), стрелка курса - вдвое длиннее.
DOT_M, MIN_DOT_PX = 0.18, 4
ROBOT, HEADING = (220, 40, 40), (120, 0, 0)
#: Точка маршрута: синий кружок и номер рядом на белом; сколько точек рисовать, не больше.
POINT, POINT_PX, LABEL_INK, LABEL_PAPER, MOST_POINTS = (30, 90, 200), 4, (20, 40, 110), (255, 255, 255), 12
#: Цифры 3×5 точек: номера точек без шрифтов (Pillow в окружении тестов бота нет).
_DIGITS = {
    "0": ("111", "101", "101", "101", "111"),
    "1": ("010", "110", "010", "010", "111"),
    "2": ("111", "001", "111", "100", "111"),
    "3": ("111", "001", "111", "001", "111"),
    "4": ("101", "101", "111", "001", "001"),
    "5": ("111", "100", "111", "001", "111"),
    "6": ("111", "100", "111", "101", "111"),
    "7": ("111", "001", "001", "001", "001"),
    "8": ("111", "101", "111", "101", "111"),
    "9": ("111", "101", "111", "001", "111"),
}


class Pose(NamedTuple):
    """Где робот в кадре карты: метры и курс в радианах (``map_pose.MapPose`` тула)."""

    x: float
    y: float
    theta: float


class Point(NamedTuple):
    """Точка маршрута в кадре карты (тема ``/navigation/waypoints``): имя и метры."""

    name: str
    x: float
    y: float


class Picture(NamedTuple):
    """Карта картинкой: PNG, отмечен ли робот и какие точки пронумерованы - по порядку, с единицы."""

    png: bytes
    marked: bool
    points: Tuple[str, ...] = ()


def occupancy_png(grid) -> bytes:
    """Решётка - PNG без отметок (/photo_map)."""
    return marked_png(grid, None).png


def marked_png(grid, pose: Optional[Pose], points: Sequence[Point] = ()) -> Picture:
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
    named = _named(picture, grid, points, scale)
    spot = _spot(grid, pose, scale)
    if spot is not None:
        _mark(picture, *spot)
    return Picture(_png(picture), spot is not None, named)


def _named(picture: np.ndarray, grid, points: Sequence[Point], scale: float) -> Tuple[str, ...]:
    """Точки маршрута - синие кружки с номерами; какие нарисованы. Вне карты или карта повёрнута - не рисуются."""
    drawn: List[str] = []
    unit = _unit(picture)
    radius = POINT_PX * unit
    for point in points:
        spot = _spot(grid, Pose(point.x, point.y, 0.0), scale)
        if spot is None or len(drawn) >= MOST_POINTS:
            continue
        row, col = spot[0], spot[1]
        rows, cols = np.ogrid[: picture.shape[0], : picture.shape[1]]
        picture[(rows - row) ** 2 + (cols - col) ** 2 <= radius**2] = POINT
        drawn.append(point.name)
        _number(picture, len(drawn), int(round(row)) - 5 * unit, int(round(col)) + radius + 2 * unit, 2 * unit)
    return tuple(drawn)


def _unit(picture: np.ndarray) -> int:
    """Во сколько раз крупнее рисовать кружки и цифры точек: по пикселю на каждые :data:`MARK_SIDE` длинной стороны."""
    return max(1, round(max(picture.shape[0], picture.shape[1]) / MARK_SIDE))


def _number(picture: np.ndarray, number: int, top: int, left: int, size: int = 2) -> None:
    """Номер цифрами 3×5, каждая точка - ``size``×``size`` пикселей, на белой подложке; что не влезло
    в картинку - обрезано."""
    text = str(number)
    height, width = 5 * size + 2, (4 * len(text) - 1) * size + 2
    top, left = max(0, min(top, picture.shape[0] - height)), max(0, min(left, picture.shape[1] - width))
    picture[top : top + height, left : left + width] = LABEL_PAPER
    for place, digit in enumerate(text):
        for y, line in enumerate(_DIGITS[digit]):
            for x, ink in enumerate(line):
                if ink == "1":
                    r, c = top + 1 + y * size, left + 1 + (place * 4 + x) * size
                    picture[r : r + size, c : c + size] = LABEL_INK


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
    half = _unit(picture)  # толщина стрелки растёт с картинкой: 3 пикселя на 400, 5 на 800
    for step in np.linspace(radius, 2.4 * radius, num=int(3 * radius) + 2):  # от края круга наружу
        r, c = int(round(row - step * math.sin(theta))), int(round(col + step * math.cos(theta)))
        picture[max(0, r - half) : r + half + 1, max(0, c - half) : c + half + 1] = HEADING


def _scaled(rgb: np.ndarray) -> Tuple[np.ndarray, float]:
    """Без сглаживания: увеличить в целое число раз, чтобы длинная сторона была не меньше ``MIN_SIDE`` (и не больше
    ``MAX_SIDE``), или прорядить до ``MAX_SIDE``; и во сколько раз изменилась клетка."""
    longest = max(rgb.shape[0], rgb.shape[1], 1)
    if longest > MAX_SIDE:
        step = math.ceil(longest / MAX_SIDE)
        return np.ascontiguousarray(rgb[::step, ::step]), 1.0 / step
    times = max(1, min(math.ceil(MIN_SIDE / longest), MAX_SIDE // longest))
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
