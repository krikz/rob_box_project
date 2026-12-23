"""``base_footprint`` лежит на полу: его ноль — низ колёс (#6983).

Ноль ``base_link`` — днище из Fusion, а не ось колёс: отверстия под валы в ``meshes/base_link.stl`` на 28.9 мм выше.
До 23.12.2026 ``base_link`` стоял над ``base_footprint`` на полный радиус колеса, и все высоты «от пола» — лидар,
камеры, лица, метки — выходили на 29 мм больше настоящих.

Тест читает эталон ``golden/rob_box_real.urdf`` — он обязан совпадать с выводом xacro (test_xacro_sim_arg.py),
поэтому xacro здесь не нужен.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

GOLDEN = Path(__file__).resolve().parent / "golden" / "rob_box_real.urdf"
WHEEL_RADIUS_M = 0.1143  # rob_box.xacro, замер 23.02.2026


@pytest.fixture(scope="module")
def heights() -> dict:
    """Соединение → высота его начала в осях родителя."""
    root = ET.parse(GOLDEN).getroot()
    return {
        joint.get("name"): float(joint.find("origin").get("xyz").split()[2])
        for joint in root.findall("joint")
        if joint.find("origin") is not None
    }


@pytest.mark.parametrize("wheel", ["left_front", "right_front", "left_rear", "right_rear"])
def test_wheels_stand_on_the_zero_of_base_footprint(heights, wheel):
    axle = heights["base_footprint_joint"] + heights[f"{wheel}_wheel_joint"]
    assert axle - WHEEL_RADIUS_M == pytest.approx(0.0, abs=0.0002)
