"""На что показали (#7602): луч руки на карте → предмет, точка или место на полу.

Показывают на вещь, а не на координату, и мимо градуса на три-четыре: так у всех, и столько же добавляет камера. Поэтому сначала ищем у
луча то, что робот знает, - мебель и технику, прочитанную табличку, точку с именем, - и только потом едем туда, где луч упирается в пол.

Сколько мимо, считаем в разбросах показа, вбок и вверх-вниз. Вверх-вниз важно не меньше: стул перед холодильником и сам холодильник - в
одной стороне, а руку к ним поднимают по-разному. Насколько предмет высок, карта не знает - берём обычный для таких вещей
(:data:`TALL`). Проверка на расчётных комнатах - ``docs/research/2027-01-01-go-there.md``.

Мебель за стеной не видна, на неё не показывают; а на комнату за стеной - показывают, и точка с именем за стеной годится.
"""

from __future__ import annotations

import math
from typing import Any, Dict, Iterable, Iterator, Mapping, NamedTuple, Optional, Tuple

from rob_box_nav_common import map_layer_status

from . import map_items, map_signs

Vec2 = Tuple[float, float]

#: На сколько градусов промахиваются рука и камера вместе: вбок и вверх-вниз.
SPREAD, SPREAD_UP = 4.5, 3.5
#: Мимо предмета больше стольких разбросов (сумма квадратов) - показали не на него.
MOST = 6.0
#: Точка с именем - круг такого радиуса на полу, м. Рядом с предметом показывают скорее на предмет; на комнату за стеной - реже всего.
POINT_M, POINT_COST, WALL_COST = 0.5, 1.0, 1.0
#: Ближе к человеку, чем столько от края предмета, - он сам там стоит; дальше - уже не показывают, м.
NEAREST_M, FARTHEST_M = 0.6, 12.0
#: От чего и до чего над полом бывают такие предметы, м; другие - :data:`USUAL`.
TALL: Mapping[str, Tuple[float, float]] = {
    "couch": (0.0, 0.85), "bed": (0.0, 0.6), "dining table": (0.0, 0.75), "refrigerator": (0.0, 1.8), "oven": (0.0, 0.9),
    "sink": (0.6, 1.0), "toilet": (0.0, 0.8), "tv": (0.6, 1.4), "bench": (0.0, 0.6), "potted plant": (0.0, 0.9),
    "microwave": (0.9, 1.3), "chair": (0.0, 0.9), map_signs.SIGN: (1.1, 1.9),
}
USUAL = (0.0, 0.9)
#: Пол на луче дальше этого - рука почти вровень с горизонтом и говорит больше о стороне, м: вверх-вниз мимо - не дороже этого.
LEVEL_M, LEVEL_COST = 8.0, 3.0
#: Место на полу - не ближе и не дальше от человека, м; рука вровень с горизонтом - столько.
SPOT_M, LEVEL_SPOT_M = (0.8, 4.0), 3.0
#: Не доходя до стены, м.
OFF_WALL_M = 0.6

#: Место на полу - словами о поездке.
SPOT = map_items.Goal("место, куда показали", "месту, куда ты показал", "места, куда ты показал", "него")


class Ray(NamedTuple):
    """Луч руки на карте: где человек, куда показывает, рад, насколько выше горизонта, рад, и как высоко над полом его глаза, м."""

    at: Vec2
    side: float
    rise: float
    eyes_m: float

    @property
    def floor_m(self) -> float:
        """Через сколько метров по полу луч упирается в него; не вниз - бесконечность."""
        return self.eyes_m / math.tan(-self.rise) if self.rise < -1e-3 else math.inf

    def spot(self, reach: float) -> Vec2:
        return self.at[0] + reach * math.cos(self.side), self.at[1] + reach * math.sin(self.side)


class Target(NamedTuple):
    """Куда ехать. ``item`` - предмет карты, ``point`` - точка реестра; ни того, ни другого - место на полу."""

    goal: map_items.Goal
    at: Vec2
    item: Optional[Dict[str, Any]] = None
    point: Optional[Dict[str, Any]] = None

    @property
    def going(self) -> str:
        """Что сказать, трогаясь."""
        return f"Еду к {self.goal.to}." if self.item or self.point else "Еду туда."


def aimed_at(
    ray: Ray, items: Iterable[Dict[str, Any]], points: Iterable[Dict[str, Any]], walls: Iterable[Dict[str, float]] = ()
) -> Target:
    """Предмет или точка, на которые показали; ничего знакомого там нет - место на полу."""
    walls = list(walls)
    known = [*_items(ray, items, walls), *_points(ray, points, walls)]
    _miss, target = min(known, key=lambda one: one[0], default=(math.inf, None))
    return target if target is not None else Target(SPOT, ray.spot(_reach(ray, walls)))


def _items(ray: Ray, items: Iterable[Dict[str, Any]], walls: Iterable[Dict[str, float]]) -> Iterator[Tuple[float, Target]]:
    man = {"x": ray.at[0], "y": ray.at[1]}
    for item in items:
        place, half = (item["x"], item["y"]), float(item.get("extent_m") or 0.0) / 2.0
        away = math.dist(ray.at, place)
        if item["state"] == map_layer_status.GONE or not NEAREST_M + half <= away <= FARTHEST_M:
            continue
        low, high = (math.atan2(tall - ray.eyes_m, away) for tall in TALL.get(item["class_name"], USUAL))
        miss = _miss(ray, place, half, low, high)
        if miss <= MOST and not map_items.behind_wall(item, man, walls):
            yield miss, Target(map_items.on_the_road(item), place, item=item)


def _points(ray: Ray, points: Iterable[Dict[str, Any]], walls: Iterable[Dict[str, float]]) -> Iterator[Tuple[float, Target]]:
    man = {"x": ray.at[0], "y": ray.at[1]}
    for point in points:
        place = (point["x"], point["y"])
        away = math.dist(ray.at, place)
        if not NEAREST_M + POINT_M <= away <= FARTHEST_M:
            continue
        hidden = map_items.behind_wall(point, man, walls)
        low, high = -math.atan2(ray.eyes_m, away - POINT_M), -math.atan2(ray.eyes_m, away + POINT_M)
        miss = _miss(ray, place, POINT_M, low, 0.0 if hidden else high)  # за стену показывают поверх неё: пола там не видно
        if miss <= MOST:
            name = f"точка «{point['name']}»"
            goal = map_items.Goal(name, f"точке «{point['name']}»", f"точки «{point['name']}»", "неё")
            yield miss + POINT_COST + WALL_COST * hidden, Target(goal, place, point=point)


def _miss(ray: Ray, place: Vec2, half_m: float, low: float, high: float) -> float:
    """Насколько луч мимо середины, в разбросах: 0 - в неё и показали. ``low`` и ``high`` - низ и верх от глаз, рад."""
    away = math.dist(ray.at, place)
    aside = math.remainder(math.atan2(place[1] - ray.at[1], place[0] - ray.at[0]) - ray.side, 2.0 * math.pi)
    spread = math.hypot(math.radians(SPREAD), math.atan2(half_m, away) / 2.0)
    spread_up = math.hypot(math.radians(SPREAD_UP), (high - low) / 4.0)
    up = ((ray.rise - (low + high) / 2.0) / spread_up) ** 2
    return (aside / spread) ** 2 + (min(up, LEVEL_COST) if ray.floor_m > LEVEL_M else up)


def _reach(ray: Ray, walls: Iterable[Dict[str, float]]) -> float:
    """Сколько метров от человека до места на полу: сквозь стену не показывают."""
    reach = LEVEL_SPOT_M if ray.floor_m > LEVEL_M else min(SPOT_M[1], ray.floor_m)
    for wall in walls:
        hit = _meets(ray, wall)
        if hit is not None:
            reach = min(reach, hit - OFF_WALL_M)
    return max(SPOT_M[0], reach)


def _meets(ray: Ray, wall: Dict[str, float]) -> Optional[float]:
    """Через сколько метров луч упрётся в стену; мимо - ``None``."""
    ahead = (math.cos(ray.side), math.sin(ray.side))
    along = (wall["x2"] - wall["x1"], wall["y2"] - wall["y1"])
    turn = ahead[0] * along[1] - ahead[1] * along[0]
    if abs(turn) < 1e-9:
        return None
    to = (wall["x1"] - ray.at[0], wall["y1"] - ray.at[1])
    hit = (to[0] * along[1] - to[1] * along[0]) / turn
    share = (to[0] * ahead[1] - to[1] * ahead[0]) / turn
    return hit if hit > 0.0 and 0.0 <= share <= 1.0 else None


__all__ = ["Ray", "SPOT", "Target", "aimed_at"]
