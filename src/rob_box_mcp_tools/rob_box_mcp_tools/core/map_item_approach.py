"""Где встать у предмета карты (#4369, ADR-0169 §2.5): места вокруг него, свободные из них, лучшее из свободных.

Без ROS. Предмет - запись слоя карты (``rob_box_nav_common.map_layer_status``), цену места даёт глобальный костмап Nav2,
длину пути - его планировщик; собирает всё тул ``go_to_map_item``.

Точка предмета лежит на той его стороне, с которой он виден: глубина камеры - это ближняя поверхность, а не середина.
Со знакомой стороны край предмета в самой точке, с обратной - на весь его размах дальше. Поэтому подъезжаем оттуда,
откуда на предмет уже смотрели: там и край известен, и робот там бывал.
"""

from __future__ import annotations

import json
import math
from itertools import islice
from typing import Any, Callable, Dict, List, NamedTuple, Optional, Sequence, Tuple

#: Сторон вокруг предмета - через 15°.
SIDES = 24
#: Насколько сторона подъезда может отличаться от той, откуда предмет видели: сбоку и сзади может быть стена. Порог -
#: между сторонами 45° и 60°: ровно 45° терялись бы на округлении.
SEEN_WITHIN_RAD = math.radians(50.0)
#: Зазоры от корпуса до края предмета, м. Корпус здесь - описанная окружность: повернуться можно на месте. Ближе 0,15
#: не встаём: край стола идёт к нашей стороне и под 45°, и с меньшим зазором угол корпуса зашёл бы за него, а
#: столешницы лидар не видит (стенд S5, ADR-0169 §7.2).
GAPS_M: Tuple[float, ...] = (0.15, 0.30, 0.45, 0.60, 0.75, 0.90)
#: Зазор не больше - робот уже у предмета, ехать незачем, м.
HERE_GAP_M = 0.35
#: Метр зазора стоит стольких метров пути: в объезд ради места поближе - можно, но не вокруг всей комнаты.
GAP_WEIGHT = 3.0
#: К скольким точкам луча, которым предмет видели, смотрим с места (:func:`walled_off`).
SIGHT_POINTS = 5
#: Шаг вдоль такой прямой, м - клетка костмапа: тоньше стены не бывает.
SIGHT_STEP_M = 0.05

#: Цены клетки костмапа Nav2: ``NO_INFORMATION``, ``LETHAL_OBSTACLE`` и у самого борта вписанной окружности корпуса -
#: ``INSCRIBED_INFLATED_OBSTACLE - 1``.
UNKNOWN_COST = 255
OBSTACLE_COST = 254
_INFLATION_COST = 252.0

Vec2 = Tuple[float, float]


class Body(NamedTuple):
    """Корпус робота, каким его знает костмап."""

    #: Описанная окружность, м: в ней корпус при любом развороте.
    radius_m: float
    #: Цена клетки, при которой до препятствия ещё не ближе ``radius_m``.
    cost_limit: int

    def fits(self, cost: float) -> bool:
        """Помещается ли корпус на клетке с такой ценой, как его ни поверни. На неизвестной (255) - нет."""
        return cost <= self.cost_limit


class Stand(NamedTuple):
    """Место у предмета, лицом к нему."""

    x: float
    y: float
    heading: float
    #: Зазор от описанной окружности корпуса до края предмета, м.
    gap_m: float


class Route(NamedTuple):
    """Место, куда ехать. Ни к одному не проехать - ``stand`` пуст."""

    stand: Optional[Stand]
    #: Планировщик не ответил - ``None``.
    path_m: Optional[float]
    #: Сколько мест проверили.
    asked: int


def body_of(footprint: str, padding: float, scaling: float, inflation_m: float) -> Optional[Body]:
    """Корпус по параметрам костмапа Nav2: ``footprint``, ``footprint_padding``, ``cost_scaling_factor`` и
    ``inflation_radius`` слоя раздувания.

    Цена клетки убывает с расстоянием ``d`` до препятствия: ``252 * exp(-scaling * (d - r))``, ``r`` - вписанная
    окружность корпуса; дальше ``inflation_m`` цены нет. Раздувание уже корпуса или контур не разобрать - ``None``:
    по цене такого костмапа не узнать, помещается ли робот.
    """
    try:
        corners = [(_padded(float(x), padding), _padded(float(y), padding)) for x, y in json.loads(footprint)]
    except (TypeError, ValueError):
        return None
    if not corners:
        return None
    outer = max(math.hypot(x, y) for x, y in corners)
    inner = min(_to_edge(start, end) for start, end in zip(corners, corners[1:] + corners[:1]))
    if inflation_m < outer:
        return None
    return Body(outer, int(_INFLATION_COST * math.exp(-scaling * (outer - inner))))


def _padded(value: float, padding: float) -> float:
    """Координата угла корпуса с запасом костмапа (``nav2_costmap_2d::padFootprint``)."""
    return value + math.copysign(padding, value) if value else value


def _to_edge(start: Vec2, end: Vec2) -> float:
    """От центра корпуса до борта ``start - end``."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    along = -(start[0] * dx + start[1] * dy) / ((dx * dx + dy * dy) or 1.0)
    along = min(1.0, max(0.0, along))
    return math.hypot(start[0] + along * dx, start[1] + along * dy)


def own_place(item: Dict[str, Any], body: Body, robot: Vec2) -> Optional[Stand]:
    """Место, где робот стоит, если оно уже у предмета: останется повернуться. Далеко или не с той стороны - ``None``."""
    side = _side(item, robot)
    distance = math.dist(robot, (item["x"], item["y"]))
    gap = distance - body.radius_m - _edge_m(item, side)
    if distance < body.radius_m or gap > HERE_GAP_M or not _seen_from(item, side):
        return None
    return Stand(robot[0], robot[1], _towards(side), max(0.0, gap))


def places(item: Dict[str, Any], body: Body) -> List[Stand]:
    """Места вокруг предмета; с каждой стороны - от ближнего к дальнему."""
    stands = []
    for number in range(SIDES):
        side = 2.0 * math.pi * number / SIDES
        if not _seen_from(item, side):
            continue
        for gap in GAPS_M:
            distance = _edge_m(item, side) + body.radius_m + gap
            x, y = item["x"] + distance * math.cos(side), item["y"] + distance * math.sin(side)
            stands.append(Stand(x, y, _towards(side), gap))
    return stands


def _side(item: Dict[str, Any], point: Vec2) -> float:
    """С какой стороны предмета точка: направление на неё."""
    return math.atan2(point[1] - item["y"], point[0] - item["x"])


def _towards(side: float) -> float:
    """Курс на предмет от места со стороны ``side``, в [-π, π]."""
    return math.atan2(-math.sin(side), -math.cos(side))


def _seen_angles(item: Dict[str, Any]) -> List[float]:
    """Направления от предмета туда, откуда робот его видел."""
    return [_side(item, (view["x"], view["y"])) for view in item["seen_from"]]


def _seen_from(item: Dict[str, Any], side: float) -> bool:
    """С этой ли стороны предмет видели. Откуда видели, неизвестно - годится любая."""
    angles = _seen_angles(item)
    return not angles or max(math.cos(side - angle) for angle in angles) >= math.cos(SEEN_WITHIN_RAD)


def _edge_m(item: Dict[str, Any], side: float) -> float:
    """От точки предмета до его края в сторону ``side``: со знакомой стороны - ноль, с обратной - весь размах."""
    angles = _seen_angles(item)
    facing = sum(math.cos(side - angle) for angle in angles) / len(angles) if angles else 0.0
    return item["extent_m"] / 2.0 * (1.0 - facing)


def walled_off(item: Dict[str, Any], stand: Stand, costs: Callable[[List[Vec2]], Sequence[float]]) -> bool:
    """За стеной ли предмет от места: нет ни одной прямой без препятствий к лучу, которым его видели.

    Луч берём не дальше от предмета, чем само место: там, где стена кончилась, он виден и из-за неё. Прямая к самому
    предмету не годится: его точка бывает в глубине дивана, и место закрывал бы его же край. Столик перед диваном не
    стена - закроет не все прямые. Откуда предмет видели, неизвестно - сверять не с чем.
    """
    if not item["seen_from"]:
        return False
    lines = _lines_to_sight(item, (stand.x, stand.y))
    answers = iter(costs([point for line in lines for point in line]))
    return all(OBSTACLE_COST in list(islice(answers, len(line))) for line in lines)


def _lines_to_sight(item: Dict[str, Any], place: Vec2) -> List[List[Vec2]]:
    """Прямые от места к точкам луча, которым предмет видели с ближайшей к месту стороны."""
    side = _side(item, place)
    view = max(((seen["x"], seen["y"]) for seen in item["seen_from"]), key=lambda at: math.cos(side - _side(item, at)))
    middle = (item["x"], item["y"])
    angle, reach = _side(item, view), min(math.dist(view, middle), math.dist(place, middle))
    steps = [reach * number / SIGHT_POINTS for number in range(1, SIGHT_POINTS + 1)]
    return [_line(place, (item["x"] + along * math.cos(angle), item["y"] + along * math.sin(angle))) for along in steps]


def _line(start: Vec2, end: Vec2) -> List[Vec2]:
    """Точки прямой с шагом :data:`SIGHT_STEP_M`."""
    count = math.ceil(math.dist(start, end) / SIGHT_STEP_M)
    dx, dy = end[0] - start[0], end[1] - start[1]
    return [(start[0] + dx * number / count, start[1] + dy * number / count) for number in range(1, count + 1)]


def stop_of(path: Sequence[Vec2], tolerance: float) -> Vec2:
    """Где Nav2 остановит робота: он не едет до конца пути, ему хватает ``tolerance`` до цели."""
    return next(point for point in path if math.dist(point, path[-1]) <= tolerance)


def best(stands: Sequence[Stand], robot: Vec2, ask: Callable[[Stand], Any], out_of_time: Callable[[], bool]) -> Route:
    """Место с самым коротким путём; зазор до предмета тоже считается путём (:data:`GAP_WEIGHT`).

    ``ask`` - ответ о дороге до места: ``reachable`` и ``length_m`` (``tools.approach.PathVerdict``); ``None`` - доехать
    можно, а встать нельзя, и спросить надо место подальше с той же стороны. Спрашиваем по одному, начиная с лучшего по
    прямой: путь не короче прямой, и когда уже она не обещает выигрыша, остальные места хуже найденного. Ответа о дороге
    хватает одного на сторону: места на ней соединяет свободный пол, и дальнее не лучше ближнего. Планировщик молчит с
    первого вопроса - берём первое место, дорогу решит Nav2.
    """
    found, path_m, price = None, None, math.inf
    asked, answered = 0, set()
    for promise, stand in sorted((_price(math.dist(robot, (stand.x, stand.y)), stand), stand) for stand in stands):
        if promise >= price or (asked and out_of_time()):
            break
        if stand.heading in answered:
            continue
        verdict = ask(stand)
        asked += 1
        if verdict is None:
            continue
        if verdict.reachable is None:
            if not answered:
                return Route(stand, None, asked)
            break
        answered.add(stand.heading)
        if verdict.reachable and _price(verdict.length_m, stand) < price:
            found, path_m, price = stand, verdict.length_m, _price(verdict.length_m, stand)
    return Route(found, path_m, asked)


def _price(path_m: float, stand: Stand) -> float:
    return path_m + GAP_WEIGHT * stand.gap_m
