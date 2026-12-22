"""Статистика ``/rtabmap/info``: где робот на карте, поправка карты и пройденный путь.

``rtabmap_msgs/Info`` несёт её двумя списками, ``stats_keys`` и ``stats_values``. Читатели — тул навигации (скачок
поправки за поездку, #4495) и слой карты (верить ли позе кадра, #4369).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

#: x и y в метрах, курс в градусах — как их отдаёт rtabmap.
Planar = Tuple[float, float, float]


@dataclass(frozen=True)
class MapUpdate:
    """Одно обновление узла карты; чего в статистике нет, то ``None``."""

    #: Поза робота, ``map → base``: есть в каждом обновлении.
    base: Optional[Planar] = None
    #: Поправка ``map → odom``: только в обновлении, где узел привязался к карте.
    correction: Optional[Planar] = None
    #: Путь по одометрии с её начала, м. Убыл — одометрия началась заново.
    path_m: Optional[float] = None


def map_update(info: Any) -> MapUpdate:
    """Обновление из ``rtabmap_msgs/Info``."""
    stats = dict(zip(info.stats_keys, info.stats_values))
    return MapUpdate(
        base=_planar(stats, "Loop/MapToBase"),
        correction=_planar(stats, "Loop/MapToOdom"),
        path_m=_number(stats, "Odometry/Distance/m"),
    )


def _planar(stats: Dict[str, float], name: str) -> Optional[Planar]:
    x, y, yaw = (_number(stats, f"{name}_{field}") for field in ("x/m", "y/m", "yaw/deg"))
    return None if x is None or y is None or yaw is None else (x, y, yaw)


def _number(stats: Dict[str, float], key: str) -> Optional[float]:
    value = stats.get(key)
    return float(value) if value is not None and math.isfinite(value) else None
