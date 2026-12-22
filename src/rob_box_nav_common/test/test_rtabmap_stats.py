"""Разбор статистики ``/rtabmap/info`` (#4495, #4369). Ключи и числа — из живого сообщения робота 22.12.2026."""

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest

from rob_box_nav_common.rtabmap_stats import MapUpdate, map_update

LINKED = {
    "Loop/Id/": 0.0,
    "Loop/MapToBase_x/m": -0.31,
    "Loop/MapToBase_y/m": 0.12,
    "Loop/MapToBase_z/m": 0.0,
    "Loop/MapToBase_yaw/deg": 87.5,
    "Loop/MapToOdom_x/m": 0.8,
    "Loop/MapToOdom_y/m": 4.2,
    "Loop/MapToOdom_yaw/deg": -25.7,
    "Odometry/Distance/m": 41.5,
}


def _info(stats):
    return SimpleNamespace(stats_keys=list(stats), stats_values=list(stats.values()))


def test_update_with_a_link():
    assert map_update(_info(LINKED)) == MapUpdate((-0.31, 0.12, 87.5), (0.8, 4.2, -25.7), 41.5)


def test_update_without_a_link_has_no_correction():
    stats = {key: value for key, value in LINKED.items() if "MapToOdom" not in key}
    assert map_update(_info(stats)) == MapUpdate((-0.31, 0.12, 87.5), None, 41.5)


def test_empty_statistics():
    """Так выглядит сообщение, пока у узла не включена статистика."""
    assert map_update(_info({})) == MapUpdate()


@pytest.mark.parametrize(
    "key, part",
    [("Loop/MapToBase_yaw/deg", "base"), ("Loop/MapToOdom_x/m", "correction"), ("Odometry/Distance/m", "path_m")],
)
@pytest.mark.parametrize("value", [math.nan, math.inf, None], ids=["nan", "inf", "нет ключа"])
def test_half_known_is_unknown(key, part, value):
    stats = {**LINKED, key: value}
    if value is None:
        del stats[key]
    assert map_update(_info(stats)) == replace(map_update(_info(LINKED)), **{part: None})
