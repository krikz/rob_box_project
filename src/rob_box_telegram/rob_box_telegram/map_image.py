"""Карта робота картинкой: решётка RTAB-Map (``nav_msgs/OccupancyGrid``) - PNG.

Для /photo_map и «покажи карту» (``camera_photo``).
"""

from __future__ import annotations

import io

import numpy as np
from PIL import Image


def occupancy_png(grid) -> bytes:
    """Render nav_msgs/OccupancyGrid as a PNG image.

    Color scheme:
        gray  — unknown (-1)
        white — free (0)
        black — occupied (100)
    """
    h = grid.info.height
    w = grid.info.width
    data = np.array(grid.data, dtype=np.int8).reshape(h, w)

    rgb = np.full((h, w, 3), 128, dtype=np.uint8)  # unknown = gray
    rgb[data == 0] = [235, 235, 235]  # free = light
    rgb[data == 100] = [20, 20, 20]  # occupied = dark
    # Partial occupancy gradient
    mask = (data > 0) & (data < 100)
    if mask.any():
        vals = data[mask].astype(np.float32)
        col = (235 - vals * 2.1).clip(0, 235).astype(np.uint8)
        rgb[mask] = np.stack([col, col, col], axis=-1)

    # ROS maps are y-up, flip for correct display
    rgb = np.flipud(rgb)

    img = Image.fromarray(rgb, mode="RGB")
    # Scale: min 400px on the short side, max 1200px on the long side
    min_dim, max_dim = 400, 1200
    scale = max(min_dim / max(w, h, 1), 1.0)
    scale = min(scale, max_dim / max(w, h, 1))
    if abs(scale - 1.0) > 0.05:
        img = img.resize((max(1, int(w * scale)), max(1, int(h * scale))), Image.NEAREST)

    buf = io.BytesIO()
    img.save(buf, format="PNG")
    return buf.getvalue()
