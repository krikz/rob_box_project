"""Карта робота картинкой: решётка RTAB-Map (``nav_msgs/OccupancyGrid``) - PNG.

Для /photo_map и «покажи карту» (``camera_photo``). PNG пишет сам: numpy и zlib, без Pillow -
его нет в окружении тестов бота.
"""

from __future__ import annotations

import math
import struct
import zlib

import numpy as np

#: Короткая сторона картинки - не меньше, длинная - не больше, пикс.
MIN_SIDE, MAX_SIDE = 400, 1200


def occupancy_png(grid) -> bytes:
    """Решётка - PNG: серое - неизвестно (-1), светлое - свободно (0), тёмное - занято (100), между ними - оттенки.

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
    return _png(_scaled(np.flipud(rgb)))


def _scaled(rgb: np.ndarray) -> np.ndarray:
    """Без сглаживания: увеличить в целое число раз до ``MIN_SIDE`` по длинной стороне или прорядить до ``MAX_SIDE``."""
    longest = max(rgb.shape[0], rgb.shape[1], 1)
    if longest > MAX_SIDE:
        step = math.ceil(longest / MAX_SIDE)
        return rgb[::step, ::step]
    times = max(1, min(MIN_SIDE // longest, MAX_SIDE // longest))
    return rgb.repeat(times, axis=0).repeat(times, axis=1) if times > 1 else rgb


def _png(rgb: np.ndarray) -> bytes:
    """RGB 8 бит без фильтров строк: заголовок, сжатые строки, конец."""
    h, w = rgb.shape[0], rgb.shape[1]
    rows = np.concatenate([np.zeros((h, 1), dtype=np.uint8), np.ascontiguousarray(rgb).reshape(h, w * 3)], axis=1)

    def chunk(kind: bytes, body: bytes) -> bytes:
        return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body) & 0xFFFFFFFF)

    head = struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)
    body = zlib.compress(rows.tobytes(), 6)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", head) + chunk(b"IDAT", body) + chunk(b"IEND", b"")
