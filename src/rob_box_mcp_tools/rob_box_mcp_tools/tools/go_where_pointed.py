#!/usr/bin/env python3
"""go_where_pointed.py - тул ``go_where_pointed``: «поезжай туда» - и рука (#7602).

Куда показали, понимает ``shown_hand``: предмет, точка с именем или место на полу. Говорит, куда едет, - и едет тем же путём, что к
предмету карты (``go_to_map_item``): костмап, планировщик, замок руля, «стой».
"""

from __future__ import annotations

import math
import time
from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional, Tuple

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import map_item_approach, pointed_place, pointing
from ..core.action_outcome import NAV_SERVER_UNAVAILABLE, trip_ceiling_s
from ..costmap_probe import CostmapProbe
from ..map_pose import MapPose
from .approach import RosPathCheck
from .map_item_trip import NO_PATH, NO_ROOM, GoToMapItemTool, _NotGoing, _refused, _Trip
from .navigation import _lock_refusal, _nav_failure, _pose_failure
from .shown_hand import NO_DEPTH, POSE_OFF, WHY, ShownHand, Unseen, on_map

if TYPE_CHECKING:
    from ..waypoint_adapter import WaypointAdapter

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
        self._hand = ShownHand(node, waypoint_store, layer_source, say)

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
            trip, target = self._trip(self._shown())
        except _NotGoing as refused:
            self.log_warning(f"👉 {refused}")
            return refused.result
        self._say(target.going)
        return self._drive(trip, trip_ceiling_s() - (time.monotonic() - started))

    def _shown(self) -> pointing.Shown:
        """Куда показывает рука. Не понял - пусть назовут место."""
        try:
            return self._hand.wait()
        except Unseen as unseen:
            instead = ". Назови место" if unseen.reason in (POSE_OFF, NO_DEPTH) else " - или назови место"
            raise _refused(unseen.reason, WHY[unseen.reason] + instead) from unseen

    def _trip(self, shown: pointing.Shown) -> "Tuple[_Trip, pointed_place.Target]":
        """Место на карте и дорога к нему."""
        pose = self._pose_source()
        if not pose.ok:
            raise _NotGoing(_pose_failure(pose, "Не поехал: не знаю, где стою на карте"))
        ray = on_map(shown, pose)
        target = self._hand.target(ray)
        self.log_info(
            f"👉 рука: от ({ray.at[0]:.2f}, {ray.at[1]:.2f}) на {math.degrees(ray.side):.0f}°, до пола {ray.floor_m:.1f} м → {target.goal.word}"
        )
        facts = {"on_place": True, "x": round(target.at[0], 2), "y": round(target.at[1], 2)}
        return _Trip(self._way(target, pose), pose.frame_id, target.goal, facts), target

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


def _around(at: pointed_place.Vec2) -> List[pointed_place.Vec2]:
    """Места вокруг, ближние первыми."""
    turns = [2.0 * math.pi * number / SIDES for number in range(SIDES)]
    return [(at[0] + ring * math.cos(turn), at[1] + ring * math.sin(turn)) for ring in RINGS_M for turn in turns]


__all__ = ["GoWherePointedTool"]
