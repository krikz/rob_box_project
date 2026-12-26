#!/usr/bin/env python3
"""map_items.py - тул ``map_items``: что стоит и что написано на карте и где (#4369, #7302, ADR-0169 §4).

Предметы - последнее слово слоя карты (``map_layer_source``); фразу по ним строит ``core.map_items``.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import map_items
from ..map_pose import MapPose

if TYPE_CHECKING:
    from ..waypoint_adapter import WaypointAdapter


class MapItemsTool(MCPTool):
    """Мебель и техника, которые робот видел и отметил на карте."""

    def __init__(
        self,
        node: Any,
        waypoint_store: "WaypointAdapter",
        pose_source: Callable[[], MapPose],
        layer_source: Callable[[], Optional[Dict[str, Any]]],
    ) -> None:
        super().__init__(node)
        self._waypoints = waypoint_store
        self._pose_source = pose_source
        self._layer_source = layer_source

    @property
    def name(self) -> str:
        return "map_items"

    @property
    def description(self) -> str:
        return (
            "Что стоит на карте и где: мебель и техника, которые робот раньше видел и отметил (диван, стол, "
            "холодильник, телевизор, раковина), их приметы и клички, и таблички, которые он прочёл. Для вопросов «где "
            "диван?», «что у тебя на карте?», «что рядом с кухней?», «где было написано про огнетушитель?», «как там "
            "Барсик?» - если так зовут предмет. Места - от ближайшей точки карты и от робота. Это память, а не камера: "
            "что видно сейчас, говорит get_perception_context, что написано - read_text, точки для поездок - "
            "list_waypoints."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="target",
                type="string",
                description=(
                    "Что нужно: слово человека или кличка, «диван», «Барсик»; о надписи - слова с неё, «огнетушитель», "
                    "или «табличка». Пусто - всё."
                ),
                required=False,
                default="",
            ),
            MCPToolParameter(
                name="near",
                type="string",
                description=(
                    "Рядом с чем искать: имя точки, предмет или стена («кухня», «диван», «стена»). Рядом с роботом - "
                    "пусто: расстояние до него есть у каждого предмета."
                ),
                required=False,
                default="",
            ),
        ]

    @property
    def execution_type(self) -> ToolExecutionType:
        # Поза - сеанс TF на запрос (до 1,5 с, map_pose.DEFAULT_TIMEOUT_SEC), как у list_waypoints.
        return ToolExecutionType.FAST

    @property
    def read_only(self) -> bool:
        return True

    def execute(self, target: str = "", near: str = "") -> MCPToolResult:
        layer = self._layer_source()
        if layer is None:
            return MCPToolResult(
                success=False,
                error="слой карты молчит",
                message="Что стоит на карте, не знаю: слой карты молчит",
            )
        place = map_items.place_of(layer["map"], self._waypoints.get_active_map(), self._waypoints.list_waypoints())
        now = self.node.get_clock().now().nanoseconds / 1e9
        message, data = map_items.answer(layer, place, self._pose_source, now, target, near)
        return MCPToolResult(success=True, message=message, data=data)
