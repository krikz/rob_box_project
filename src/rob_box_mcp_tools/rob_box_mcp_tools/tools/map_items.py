#!/usr/bin/env python3
"""map_items.py - тул ``map_items``: что стоит и что написано на карте и где (#4369, #7302, ADR-0169 §4).

Предметы - последнее слово слоя карты (``map_layer_source``); фразу по ним строит ``core.map_items``. Вещи, которые носят, на
карту не ложатся: нет предмета там - ответит журнал обхода, где вещь видел последний раз (``thing_memory``, #7610). Спросили из чата -
туда же уйдёт и снимок.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import map_items
from ..map_pose import MapPose
from ..thing_memory import ThingMemory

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
        things: ThingMemory,
    ) -> None:
        super().__init__(node)
        self._waypoints = waypoint_store
        self._pose_source = pose_source
        self._layer_source = layer_source
        self._things = things

    @property
    def name(self) -> str:
        return "map_items"

    @property
    def description(self) -> str:
        return (
            "Что стоит на карте и где: мебель и техника, которые робот раньше видел и отметил (диван, стол, "
            "холодильник, телевизор, раковина), их приметы и клички, таблички, которые он прочёл, и вещи, которые заметил "
            "на обходе (рюкзак, коробка, инструмент). Для вопросов «где диван?», «где мой рюкзак?», «что у тебя на карте?», "
            "«что рядом с кухней?», «где было написано про огнетушитель?», «как там Барсик?» - если так зовут предмет. "
            "Места - от ближайшей точки карты и от робота. Это память, а не камера: "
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

    def execute(self, target: str = "", near: str = "", chat: str = "") -> MCPToolResult:
        """``chat`` - скрытый аргумент хода: чат, откуда спрашивают; спросили вслух - пусто."""
        layer = self._layer_source()
        now = self.node.get_clock().now().nanoseconds / 1e9
        if layer is None:
            return self._remembered(target, now, chat) or MCPToolResult(
                success=False,
                error="слой карты молчит",
                message="Что стоит на карте, не знаю: слой карты молчит",
            )
        place = map_items.place_of(layer["map"], self._waypoints.get_active_map(), self._waypoints.list_waypoints())
        message, data = map_items.answer(layer, place, self._pose_source, now, target, near)
        remembered = None if data["items"] else self._remembered(target, now, chat)
        return remembered or MCPToolResult(success=True, message=message, data=data)

    def _remembered(self, target: str, now: float, chat: str) -> Optional[MCPToolResult]:
        """Где вещь ``target`` попалась на обходе; не попадалась - ``None``."""
        found = self._things.recall(target, now)
        if not found.rows:
            return None
        if chat:
            self._things.show(chat, found.photos)
        return MCPToolResult(success=True, message=found.said, data={"things": found.rows})
