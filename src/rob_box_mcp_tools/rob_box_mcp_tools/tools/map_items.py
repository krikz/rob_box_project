#!/usr/bin/env python3
"""map_items.py - тул ``map_items``: что стоит на карте и где (#4369, ADR-0169 §4).

Предметы копит нода ``map_layer`` на Main и рассказывает о них защёлкнутой темой; фразу по ней строит
``core.map_items``.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional

from rob_box_nav_common import map_layer_status

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import map_items
from ..map_pose import MapPose

if TYPE_CHECKING:
    from ..waypoint_adapter import WaypointAdapter


class MapItemsTool(MCPTool):
    """Мебель и техника, которые робот видел и отметил на карте."""

    def __init__(self, node: Any, waypoint_store: "WaypointAdapter", pose_source: Callable[[], MapPose]) -> None:
        super().__init__(node)
        self._waypoints = waypoint_store
        self._pose_source = pose_source
        self._layer: Optional[Dict[str, Any]] = None
        self._listen(node)

    def _listen(self, node: Any) -> None:
        """Подписка постоянная: слой меняется редко, а последнее сообщение темы приходит и опоздавшему."""
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415 - только в рантайме ноды
        from std_msgs.msg import String  # noqa: PLC0415

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, map_layer_status.TOPIC, self.on_layer, qos)

    def on_layer(self, message: Any) -> None:
        """Сообщение слоя карты."""
        layer = map_layer_status.parse(message.data)
        if layer is None:
            self.log_warning(f"{map_layer_status.TOPIC}: сообщение чужого формата")
            return
        self._layer = layer

    @property
    def name(self) -> str:
        return "map_items"

    @property
    def description(self) -> str:
        return (
            "Что стоит на карте и где: мебель и техника, которые робот раньше видел и отметил (диван, стол, "
            "холодильник, телевизор, раковина). Для вопросов «где диван?», «что у тебя на карте?», «что рядом с "
            "кухней?». Места - от ближайшей точки карты и от робота. Это память, а не камера: что видно сейчас, "
            "говорит get_perception_context, точки для поездок - list_waypoints."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="target",
                type="string",
                description="Какой предмет нужен, словом человека: «диван», «холодильник». Пусто - все.",
                required=False,
                default="",
            ),
            MCPToolParameter(
                name="near",
                type="string",
                description=(
                    "Рядом с чем искать: имя точки или предмет, «кухня», «диван». Рядом с роботом - пусто: расстояние "
                    "до него есть у каждого предмета."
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

    @property
    def llm_visible(self) -> bool:
        # Личности откроем вместе с пином ядра диалога, которое знает этот тул.
        return False

    def execute(self, target: str = "", near: str = "") -> MCPToolResult:
        layer = self._layer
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
