"""Точка карты держится за узлы графа rtabmap рядом с ней.

Пока робот снимает карту, узлы сдвигаются: он вернулся в начало, петля замкнулась - и комната, названная десять минут назад,
уже не там, где записана. Поэтому точка помнит узлы рядом и где она от каждого (:func:`hold`). Карту дописали или
оптимизировали - точка встаёт туда, где теперь её узел (:func:`settle`).
"""

from __future__ import annotations

import json
import math
from typing import Any, Dict, Mapping, Optional, Tuple

#: Место на карте: x, y, курс.
Place = Tuple[float, float, float]
#: Узлы графа: номер и место.
Nodes = Mapping[int, Place]

#: Узел годится не дальше этого от точки, м.
NEAR_M = 1.5
#: Сколько узлов помнит точка: один граф может и выбросить.
HOLDERS = 3


def hold(place: Place, nodes: Nodes) -> Optional[str]:
    """За что точке держаться: номера узлов и где она от каждого, строкой для базы. Узлов рядом нет - ``None``.

    Узлы - последние снятые: след прошлого захода сюда лежит рядом, но пока петля не замкнулась, бывает сдвинут.
    """
    last = sorted(nodes, reverse=True)[:HOLDERS]
    return json.dumps([[node, *_seen_from(nodes[node], place)] for node in last]) if last else None


def held_at(holders: str, nodes: Nodes) -> Optional[Place]:
    """Где точка теперь - по первому из её узлов, что остался в графе; не осталось ни одного - ``None``."""
    for node, *seen in json.loads(holders):
        if node in nodes:
            return _standing_at(nodes[node], seen)
    return None


def settle(store: Any, nodes: Nodes) -> Dict[str, float]:
    """Переставить точки загруженной карты вслед за узлами: имя и на сколько сдвинулась, м."""
    moved = {}
    for point in store.held_waypoints():
        place = held_at(point["holders"], nodes)
        if place is not None:
            store.move_waypoint(point["name"], *place)
            moved[point["name"]] = math.dist(place[:2], (point["x"], point["y"]))
    return moved


def _seen_from(node: Place, place: Place) -> Place:
    dx, dy = place[0] - node[0], place[1] - node[1]
    cos, sin = math.cos(node[2]), math.sin(node[2])
    return cos * dx + sin * dy, cos * dy - sin * dx, place[2] - node[2]


def _standing_at(node: Place, seen: Place) -> Place:
    cos, sin = math.cos(node[2]), math.sin(node[2])
    x = node[0] + cos * seen[0] - sin * seen[1]
    y = node[1] + sin * seen[0] + cos * seen[1]
    return x, y, math.remainder(node[2] + seen[2], 2 * math.pi)
