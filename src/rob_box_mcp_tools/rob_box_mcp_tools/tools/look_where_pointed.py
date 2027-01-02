#!/usr/bin/env python3
"""look_where_pointed.py - тул ``look_where_pointed``: «посмотри туда», «что это вон там?» - и рука (#7602).

Куда показали, понимает ``shown_hand`` - как и у поездки. Но робот не едет: поворачивается на месте, чтобы передняя камера смотрела туда
же, и говорит, какой предмет там знает. Снять его, прочитать табличку, рассказать, что видно, - следующий шаг ядра: на что показали, он
берёт из поля ``target``.

Без карты обойдётся: не знает робот, где стоит, - повернётся по одной руке, только предмета не назовёт.
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional

from action_msgs.srv import CancelGoal

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import map_items, pointed_place
from ..map_pose import MapPose
from ..motion_calls import CALLS
from . import nav_behaviors as nb
from .map_item_trip import _refused
from .navigation import MOVE_KIND_FIELD, MOVE_KIND_TURN, ControllerHalt, _lock_refusal, clear_navigation, twist_mux_locks
from .shown_hand import WHY, ShownHand, Unseen, on_map

if TYPE_CHECKING:
    from ..waypoint_adapter import WaypointAdapter

#: Уже смотрит туда: камера видит на 35° в каждую сторону, и крутиться ради стольких градусов незачем.
STILL_RAD = math.radians(8.0)
#: Где робот, если на карте он себя не нашёл: посреди своей.
NOWHERE = MapPose("ok", x=0.0, y=0.0, theta=0.0)


class LookWherePointedTool(MCPTool):
    """Повернуться и посмотреть туда, куда человек показывает рукой."""

    #: Как у ``move_direction``: поворот - тоже ``spin``, и учёт владельца движения узнаёт такие тулы по этому источнику.
    event_source = "action:/navigate_to_pose"

    def __init__(
        self,
        node: Any,
        waypoint_store: "WaypointAdapter",
        pose_source: Callable[[], MapPose],
        layer_source: Callable[[], Optional[Dict[str, Any]]],
        say: Callable[[str], Any],
    ) -> None:
        super().__init__(node)
        self.twist_locks = twist_mux_locks(node)
        self.controller_halt = ControllerHalt(node)
        self.behaviors = nb.BehaviorRunner(node)
        self.nav_cancel_client = node.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")
        self._pose_source = pose_source
        self._hand = ShownHand(node, waypoint_store, layer_source, say)

    @property
    def name(self) -> str:
        return "look_where_pointed"

    @property
    def description(self) -> str:
        return (
            "Посмотреть туда, куда человек показывает рукой: повернуться на месте и сказать, что там. Звать на «посмотри туда», "
            "«что это вон там?», «повернись туда», «сфотографируй вон то», «прочитай, что вон там написано». Сам посмотрит на руку, "
            "повернётся и назовёт предмет, если знает его. Снять, прочитать или рассказать, что там видно, - поручением then: робот "
            "уже смотрит туда. Ехать туда - go_where_pointed."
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
        refusal = _lock_refusal(self, "Туда не повернулся")
        if refusal is not None:
            return refusal
        try:
            shown = self._hand.wait()
        except Unseen as unseen:
            self.log_warning(f"👉 смотреть некуда: {unseen.reason}")
            return _refused(unseen.reason, WHY[unseen.reason]).result
        pose = self._pose_source()
        here = pose if pose.ok else NOWHERE
        ray = on_map(shown, here)
        target = self._hand.target(ray) if pose.ok else pointed_place.aimed_at(ray, (), ())
        side = math.atan2(target.at[1] - here.y, target.at[0] - here.x) - (here.theta or 0.0)
        return self._turned(math.remainder(side, 2.0 * math.pi), target)

    def _turned(self, side: float, target: pointed_place.Target) -> MCPToolResult:
        """Повернуться на ``side`` и сказать, что там."""
        known = target.goal.word if target.item is not None or target.point is not None else ""
        facts = {MOVE_KIND_FIELD: MOVE_KIND_TURN, "target": known, "turned_deg": round(math.degrees(side))}
        self.log_info(f"👉 рука: {known or 'место без имени'}, поворот {facts['turned_deg']}°")
        there = map_items.sentence(f"Там {known}" if known else "Смотрю туда, куда ты показал")
        if abs(side) < STILL_RAD:
            return MCPToolResult(success=True, message=there, data={**facts, "turned_deg": 0, "summary": there})
        refused = nb.ended_refusal(CALLS.claim(), self.node.get_logger(), behavior=nb.SPIN_ACTION)
        if refused is not None:
            return refused
        clear_navigation(self, self.name, "#7602 взгляд за рукой")
        result = self.behaviors.spin(side)
        result.data = {**(result.data or {}), **facts}
        if result.success:
            result.message = result.data["summary"] = there
        elif result.data.get("blocked"):
            tight = "Не повернулся туда: тесно, в развороте препятствие"
            result.message = result.data["summary"] = map_items.sentence(f"{tight}. А там {known}" if known else tight)
        return result


__all__ = ["LookWherePointedTool"]
