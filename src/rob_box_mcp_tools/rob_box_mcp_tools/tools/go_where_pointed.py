#!/usr/bin/env python3
"""go_where_pointed.py - тул ``go_where_pointed``: «поезжай туда» - и рука (#7602).

Смотрит на позу человека с глубиной (``core.pointing``), пока рука не покажет в одну сторону три кадра подряд; не показывают - один раз
просит. Куда это на карте, решает ``core.pointed_place``: предмет, точка с именем или место на полу. Говорит, куда едет, - и едет тем же
путём, что к предмету карты (``go_to_map_item``): костмап, планировщик, замок руля, «стой».
"""

from __future__ import annotations

import math
import queue
import time
from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional

from rob_box_nav_common import people_pose

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import map_item_approach, map_items, map_signs, pointed_place, pointing
from ..core.action_outcome import NAV_SERVER_UNAVAILABLE, trip_ceiling_s
from ..costmap_probe import CostmapProbe
from ..map_pose import MapPose
from ..motion_calls import CALLS
from .approach import RosPathCheck
from .map_item_trip import NO_PATH, NO_ROOM, GoToMapItemTool, _NotGoing, _refused, _Trip
from .navigation import _lock_refusal, _nav_failure, _pose_failure

if TYPE_CHECKING:
    from ..waypoint_adapter import WaypointAdapter

#: Сколько ждём руку и через сколько просим показать, с.
LOOK_S, ASK_S = 12.0, 3.0
ASK, STEP_BACK = "Покажи рукой, куда.", "Отойди на шаг и покажи рукой, куда."
#: Почему не поехал - ``reason`` данных, сверх отказов поездки.
POSE_OFF, NOBODY, NO_DEPTH, CLOSE, NO_HAND = "pose_off", "nobody", "no_depth", "too_close", "no_hand"
WHY = {
    POSE_OFF: "Куда ты показываешь, не увижу: позу людей я сейчас не разбираю. Назови место",
    NOBODY: "Не вижу, кто показывает. Встань передо мной - или назови место",
    NO_DEPTH: "Руку вижу, а далеко ли она - нет, и куда показываешь, не пойму. Назови место",
    CLOSE: "Ты слишком близко: руку целиком не вижу. Отойди на пару шагов - или назови место",
    NO_HAND: "Не понял, куда ты показываешь. Покажи прямой рукой - или назови место",
}
#: Место на полу занято - встанем рядом, не дальше, м; с каждого круга столько сторон.
RINGS_M, SIDES = (0.3, 0.6, 0.9), 8
#: Сколько мест спросить у планировщика.
ASKED = 8


class GoWherePointedTool(GoToMapItemTool, MCPTool):
    """Поехать туда, куда человек показывает рукой."""

    event_source = "action:/navigate_to_pose"

    def __init__(
        self,
        node: Any,
        waypoint_store: "WaypointAdapter",
        pose_source: Callable[[], MapPose],
        layer_source: Callable[[], Optional[Dict[str, Any]]],
        say: Callable[[str], Any],
        costmap: Optional[CostmapProbe] = None,
        path_check: Optional[RosPathCheck] = None,
    ) -> None:
        super().__init__(node, waypoint_store, pose_source, layer_source, costmap=costmap, path_check=path_check)
        self._say = say

    @property
    def name(self) -> str:
        return "go_where_pointed"

    @property
    def description(self) -> str:
        return (
            "Поехать туда, куда человек показывает рукой. Звать, когда место не назвали, а показали: «поезжай туда», «езжай вон туда», "
            "«подъедь вон к тому», «встань там, где показываю». Сам посмотрит на руку, поймёт, на что показали - предмет, точка или "
            "место на полу, - скажет и поедет. Место названо словом или понятно из разговора - navigate_to_waypoint, go_to_map_item."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return []

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.LONG

    def execute(self) -> MCPToolResult:
        started = time.monotonic()
        refusal = _lock_refusal(self, "Туда не поехал")
        if refusal is not None:
            return refusal
        try:
            trip, target = self._trip(self._hand())
        except _NotGoing as refused:
            self.log_warning(f"👉 {refused}")
            return refused.result
        self._say(target.going)
        return self._drive(trip, trip_ceiling_s() - (time.monotonic() - started))

    def _hand(self) -> pointing.Shown:
        """Куда показывает рука. Не показывают - попросит и подождёт ещё."""
        if self.node.count_publishers(people_pose.TOPIC) == 0:
            raise _refused(POSE_OFF, WHY[POSE_OFF])
        from std_msgs.msg import String  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        inbox: "queue.Queue[str]" = queue.Queue()
        watch, began, asked = pointing.PointWatch(), time.monotonic(), False
        eyes = self.node.create_subscription(String, people_pose.TOPIC, lambda message: inbox.put(message.data), 5)
        try:
            while CALLS.ended() is None and time.monotonic() - began < LOOK_S:
                shown = self._seen(watch, inbox)
                if shown is not None:
                    return shown
                if not asked and time.monotonic() - began > ASK_S:
                    asked = True
                    self._say(STEP_BACK if watch.close else ASK)
        finally:
            self.node.destroy_subscription(eyes)
        reason = _unseen(watch)
        raise _refused(reason, WHY[reason])

    def _seen(self, watch: pointing.PointWatch, inbox: "queue.Queue[str]") -> Optional[pointing.Shown]:
        try:
            frame = people_pose.parse(inbox.get(timeout=0.3))
        except queue.Empty:
            return None
        return watch.see(frame) if frame is not None else None

    def _trip(self, shown: pointing.Shown) -> "tuple[_Trip, pointed_place.Target]":
        """Место на карте и дорога к нему."""
        pose = self._pose_source()
        if not pose.ok:
            raise _NotGoing(_pose_failure(pose, "Не поехал: не знаю, где стою на карте"))
        ray = self._on_map(shown, pose)
        target = self._target(ray)
        self.log_info(
            f"👉 рука: от ({ray.at[0]:.2f}, {ray.at[1]:.2f}) на {math.degrees(ray.side):.0f}°, до пола {ray.floor_m:.1f} м → {target.goal.word}"
        )
        facts = {"on_place": True, "x": round(target.at[0], 2), "y": round(target.at[1], 2)}
        return _Trip(self._way(target, pose), pose.frame_id, target.goal, facts), target

    def _on_map(self, shown: pointing.Shown, pose: MapPose) -> pointed_place.Ray:
        """Луч из осей робота - на карту."""
        turn = pose.theta or 0.0
        x, y = shown.eyes[:2]
        at = (pose.x + x * math.cos(turn) - y * math.sin(turn), pose.y + x * math.sin(turn) + y * math.cos(turn))
        eyes_m = shown.eyes[2] - pointing.FLOOR_Z
        return pointed_place.Ray(at, math.remainder(shown.side + turn, 2.0 * math.pi), math.asin(shown.line[2]), eyes_m)

    def _target(self, ray: pointed_place.Ray) -> pointed_place.Target:
        """На что показали. Слой карты молчит или о другой карте - знаем только точки, а то и один пол."""
        layer, points = self._layer_source(), self._waypoints.list_waypoints()
        if layer is None:
            return pointed_place.aimed_at(ray, (), points)
        place = map_items.place_of(layer["map"], self._waypoints.get_active_map(), points)
        if place.trouble:
            return pointed_place.aimed_at(ray, (), points)
        return pointed_place.aimed_at(ray, [*layer["items"], *map_signs.as_items(layer)], place.points, layer.get("walls", ()))

    def _way(self, target: pointed_place.Target, pose: MapPose) -> map_item_approach.Route:
        """Где встать: у предмета, на самой точке, на показанном месте - или рядом, если оно занято."""
        if target.item is not None:
            return self._route(target.item, pose, target.goal)
        if target.point is not None:
            stand = map_item_approach.Stand(*target.at, float(target.point.get("theta") or 0.0), 0.0)
            return map_item_approach.Route(stand, None, 0)
        body = self._costmap.body()
        if body is None:
            raise _NotGoing(_nav_failure(NAV_SERVER_UNAVAILABLE))
        places = [target.at, *_around(target.at)]
        free = [place for place, cost in zip(places, self._costs(places, pose.frame_id)) if body.fits(cost)]
        if not free:
            raise _refused(NO_ROOM, "Туда не заехать: там нет свободного места")
        with self._path_check.session() as ask:
            for number, (x, y) in enumerate(free[:ASKED], 1):
                heading = math.atan2(y - pose.y, x - pose.x)
                verdict = ask((x, y), heading, pose.frame_id)
                if verdict.reachable is not False:
                    path_m = verdict.length_m if verdict.reachable else None
                    return map_item_approach.Route(map_item_approach.Stand(x, y, heading, 0.0), path_m, number)
        raise _refused(NO_PATH, "Туда не проехать: не нашёл дороги", goal_checks=len(free[:ASKED]))


def _unseen(watch: pointing.PointWatch) -> str:
    """Почему не увидел, куда показывают."""
    if not watch.people:
        return NOBODY
    if not watch.deep:
        return NO_DEPTH
    return CLOSE if watch.close else NO_HAND


def _around(at: pointed_place.Vec2) -> List[pointed_place.Vec2]:
    """Места вокруг, ближние первыми."""
    turns = [2.0 * math.pi * number / SIDES for number in range(SIDES)]
    return [(at[0] + ring * math.cos(turn), at[1] + ring * math.sin(turn)) for ring in RINGS_M for turn in turns]


__all__ = ["GoWherePointedTool", "WHY"]
