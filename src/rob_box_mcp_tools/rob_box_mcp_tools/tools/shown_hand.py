#!/usr/bin/env python3
"""shown_hand.py - куда показывает рука человека: общее у «поезжай туда» и «посмотри туда» (#7602).

Смотрит на позу человека с глубиной (``core.pointing``), пока рука не покажет в одну сторону три кадра подряд; не показывают - один раз
просит. Куда это на карте, решает ``core.pointed_place``: предмет, точка с именем или место на полу.
"""

from __future__ import annotations

import math
import queue
import time
from typing import TYPE_CHECKING, Any, Callable, Dict, Optional

from rob_box_nav_common import people_pose

from ..core import map_items, map_signs, pointed_place, pointing
from ..map_pose import MapPose
from ..motion_calls import CALLS

if TYPE_CHECKING:
    from ..waypoint_adapter import WaypointAdapter

#: Сколько ждём руку и через сколько просим показать, с.
LOOK_S, ASK_S = 12.0, 3.0
ASK, STEP_BACK = "Покажи рукой, куда.", "Отойди на шаг и покажи рукой, куда."
#: Почему не поняли - ``reason`` данных, сверх отказов движения.
POSE_OFF = "pose_off"
NOBODY = "nobody"
NO_DEPTH = "no_depth"
CLOSE = "too_close"
NO_HAND = "no_hand"
WHY = {
    POSE_OFF: "Куда ты показываешь, не увижу: позу людей я сейчас не разбираю",
    NOBODY: "Не вижу, кто показывает. Встань передо мной",
    NO_DEPTH: "Руку вижу, а далеко ли она - нет, и куда показываешь, не пойму",
    CLOSE: "Ты слишком близко: руку целиком не вижу. Отойди на пару шагов",
    NO_HAND: "Не понял, куда ты показываешь. Покажи прямой рукой",
}


class Unseen(Exception):
    """Не поняли, куда показывают: ``reason`` из :data:`WHY`."""

    def __init__(self, reason: str) -> None:
        super().__init__(reason)
        self.reason = reason


class ShownHand:
    """Рука человека перед роботом и то, на что она показывает."""

    def __init__(
        self,
        node: Any,
        waypoints: "WaypointAdapter",
        layer_source: Callable[[], Optional[Dict[str, Any]]],
        say: Callable[[str], Any],
    ) -> None:
        self._node, self._waypoints, self._layer_source, self._say = node, waypoints, layer_source, say

    def wait(self) -> pointing.Shown:
        """Куда показывает рука. Не показывают - попросит и подождёт ещё; не дождался - :class:`Unseen`."""
        if self._node.count_publishers(people_pose.TOPIC) == 0:
            raise Unseen(POSE_OFF)
        from std_msgs.msg import String  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        inbox: "queue.Queue[str]" = queue.Queue()
        watch, began, asked = pointing.PointWatch(), time.monotonic(), False
        eyes = self._node.create_subscription(String, people_pose.TOPIC, lambda message: inbox.put(message.data), 5)
        try:
            while CALLS.ended() is None and time.monotonic() - began < LOOK_S:
                shown = _seen(watch, inbox)
                if shown is not None:
                    return shown
                if not asked and time.monotonic() - began > ASK_S:
                    asked = True
                    self._say(STEP_BACK if watch.close else ASK)
        finally:
            self._node.destroy_subscription(eyes)
        raise Unseen(_unseen(watch))

    def target(self, ray: pointed_place.Ray) -> pointed_place.Target:
        """На что показали. Слой карты молчит или о другой карте - знаем только точки, а то и один пол."""
        layer, points = self._layer_source(), self._waypoints.list_waypoints()
        if layer is None:
            return pointed_place.aimed_at(ray, (), points)
        place = map_items.place_of(layer["map"], self._waypoints.get_active_map(), points)
        if place.trouble:
            return pointed_place.aimed_at(ray, (), points)
        return pointed_place.aimed_at(ray, [*layer["items"], *map_signs.as_items(layer)], place.points, layer.get("walls", ()))


def on_map(shown: pointing.Shown, pose: MapPose) -> pointed_place.Ray:
    """Луч из осей робота - на карту."""
    turn = pose.theta or 0.0
    x, y = shown.eyes[:2]
    at = (pose.x + x * math.cos(turn) - y * math.sin(turn), pose.y + x * math.sin(turn) + y * math.cos(turn))
    eyes_m = shown.eyes[2] - pointing.FLOOR_Z
    return pointed_place.Ray(at, math.remainder(shown.side + turn, 2.0 * math.pi), math.asin(shown.line[2]), eyes_m)


def _seen(watch: pointing.PointWatch, inbox: "queue.Queue[str]") -> Optional[pointing.Shown]:
    try:
        frame = people_pose.parse(inbox.get(timeout=0.3))
    except queue.Empty:
        return None
    return watch.see(frame) if frame is not None else None


def _unseen(watch: pointing.PointWatch) -> str:
    """Почему не увидел, куда показывают."""
    if not watch.people:
        return NOBODY
    if not watch.deep:
        return NO_DEPTH
    return CLOSE if watch.close else NO_HAND


__all__ = ["ShownHand", "Unseen", "WHY", "on_map"]
