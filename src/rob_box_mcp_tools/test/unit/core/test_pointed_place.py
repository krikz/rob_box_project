"""На что показали (``core.pointed_place``, #7602): предмет и точка у луча важнее места на полу.

Сколько раз угадывает предмет в тесной комнате - ``docs/research/2027-01-01-go-there.md``.
"""

from __future__ import annotations

import math

import pytest

from rob_box_mcp_tools.core import map_signs
from rob_box_mcp_tools.core import pointed_place as pp
from rob_box_nav_common import map_layer_status

pytestmark = pytest.mark.unit

#: Человек посреди комнаты; стены - с запада и с севера, за северной - кухня.
MAN, EYES = (0.0, 0.0), 1.63
WALLS = [{"x1": -4.0, "y1": 4.0, "x2": 4.0, "y2": 4.0}, {"x1": -4.0, "y1": -4.0, "x2": -4.0, "y2": 4.0}]
KITCHEN = {"name": "кухня", "x": 0.5, "y": 6.0, "theta": 0.0}
DESK = {"name": "стол Маши", "x": -2.5, "y": -2.0, "theta": 1.0}


def thing(class_name, x, y, extent=1.0, state=map_layer_status.CONFIRMED):
    return {"item_id": f"{class_name}@{x},{y}", "class_name": class_name, "state": state, "x": x, "y": y, "extent_m": extent}


SOFA, FRIDGE = thing("couch", 3.0, 0.3, 1.8), thing("refrigerator", 2.0, -2.0, 0.7)


def aimed(x, y, miss=0.0, tall=0.0, items=(SOFA, FRIDGE), points=(KITCHEN, DESK), walls=WALLS, level=False):
    """Показал на ``(x, y)``: мимо на ``miss`` градусов и не на пол, а на высоту ``tall``."""
    rise = 0.0 if level else math.atan2(tall - EYES, math.dist(MAN, (x, y)))
    return pp.aimed_at(pp.Ray(MAN, math.atan2(y, x) + math.radians(miss), rise, EYES), items, points, walls)


@pytest.mark.parametrize("miss", [-8.0, 0.0, 8.0])
@pytest.mark.parametrize("tall", [0.0, 0.5])
def test_the_thing_by_the_ray_is_what_was_meant(miss, tall):
    """Показывают на спинку дивана, а не на пол под ним, и мимо градусов на десять."""
    target = aimed(SOFA["x"], SOFA["y"], miss, tall)
    assert target.item is SOFA and target.going == "Еду к предмету «диван»."


def test_between_two_things_the_one_closer_to_the_ray():
    sofa, fridge = thing("couch", 3.0, 0.0), thing("refrigerator", 3.0, 1.2, 0.6)
    assert aimed(3.0, 0.2, items=(sofa, fridge), points=()).item is sofa
    assert aimed(3.0, 1.1, items=(sofa, fridge), points=()).item is fridge


def test_one_behind_the_other_the_height_tells_which():
    """Стул, холодильник за ним и табличка над холодильником - в одной стороне: руку поднимают по-разному."""
    chair, fridge = thing("chair", 2.0, 0.0, 0.5), thing("refrigerator", 3.2, 0.0, 0.7)
    sign = {**thing(map_signs.SIGN, 3.6, 0.0, 0.4), "portrait": {"nickname": "«СТОЛОВАЯ»", "features": []}}
    shown = [aimed(x, 0.0, tall=tall, items=(chair, fridge, sign), points=()).item for x, tall in ((2.0, 0.45), (3.2, 0.9), (3.6, 1.8))]
    assert [item["class_name"] for item in shown] == ["chair", "refrigerator", map_signs.SIGN]


def test_far_behind_the_shown_place_is_not_it():
    """Показал себе под ноги, а на том же луче, в трёх метрах, стоит диван."""
    target = aimed(1.0, 0.1)
    assert target.item is None and target.point is None and target.at == pytest.approx((1.0, 0.1), abs=0.01)
    assert target.going == "Еду туда."


def test_a_level_hand_tells_only_the_side():
    """Рука вровень с горизонтом расстояния не говорит: едем к тому, что в той стороне."""
    assert aimed(3.0, 0.3, level=True).item is SOFA
    nothing = aimed(0.0, -3.0, level=True)
    assert nothing.item is None and math.dist(MAN, nothing.at) == pytest.approx(pp.LEVEL_SPOT_M)


def test_the_room_behind_the_wall_is_shown_by_its_point():
    target = aimed(KITCHEN["x"], KITCHEN["y"])
    assert target.point is KITCHEN and target.going == "Еду к точке «кухня»."


def test_a_thing_behind_the_wall_is_not_shown():
    """Мебель соседней комнаты человек не видит; ничего другого там нет - место на полу у самой стены."""
    stove = thing("oven", 0.0, 5.0)
    target = aimed(0.0, 5.0, items=(stove,), points=())
    assert target.item is None and target.at[1] == pytest.approx(4.0 - pp.OFF_WALL_M)


def test_what_is_gone_or_under_the_feet_does_not_count():
    gone, near = thing("couch", 3.0, 0.3, state=map_layer_status.GONE), thing("chair", 0.5, 0.05, 0.4)
    assert aimed(3.0, 0.3, items=(gone, near), points=()).item is None


def test_the_spot_is_not_too_far():
    assert math.dist(MAN, aimed(0.5, -6.0, points=()).at) == pytest.approx(pp.SPOT_M[1])
