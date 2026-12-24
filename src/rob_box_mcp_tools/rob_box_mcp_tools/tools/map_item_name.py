#!/usr/bin/env python3
"""map_item_name.py - тул ``rename_map_item``: кличка предмету карты со слов человека (#4369, ADR-0169 §3).

О каком предмете речь, решает ``core.map_items``: по словам - предмет карты, «этот» - тот, что перед роботом, и какой
он, скажет слой по камере. Записывает кличку тоже слой (``map_layer_status.RENAME_SERVICE``): предметы правит он один.
"""

from __future__ import annotations

import time
from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional, Tuple

from rob_box_dialog import knowledge as kn

from rob_box_nav_common import map_layer_status

from .. import waypoint_names
from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import map_items
from ..core.action_outcome import SVC_UNAVAILABLE
from ..map_pose import MapPose
from ..perception_projection import ru_class
from .mapping import _call_with_response

if TYPE_CHECKING:
    from ..waypoint_adapter import WaypointAdapter

#: Почему не переименовал - ``reason`` данных, сверх ``map_items`` и исходов вызова сервиса (``SVC_*``).
NAME_OF_A_POINT = "name_of_a_point"
REFUSED = "refused"

SERVICE_WAIT_S = 0.5
#: Столько от срока ядра остаётся на дорогу ответа: позже него ядро сказало бы, что тул молчит.
REPLY_MARGIN_S = 0.5


class RenameMapItemTool(MCPTool):
    """Назвать мебель или технику на карте так, как сказал человек."""

    #: Событие владельца - ответ слоя: кличка уже записана.
    event_source = "srv:/map_layer/rename"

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
        self._client: Any = None

    @property
    def name(self) -> str:
        return "rename_map_item"

    @property
    def description(self) -> str:
        return (
            "Дать предмету на карте кличку, которую назвал человек: «это мой диван, зови его Барсик», «назови "
            "холодильник Айсбергом», «Рыжик теперь Барсик». Только мебель и техника; человека по имени записывает "
            "register_speaker, точку карты - save_waypoint. Кличку выбирает человек: сам не предлагай и без просьбы "
            "не меняй. Записал или нет, скажет код по ответу карты."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="new_name",
                type="string",
                description="Кличка в именительном падеже: «зови его Барсиком» - «Барсик».",
                required=True,
            ),
            MCPToolParameter(
                name="target",
                type="string",
                description=(
                    "Какой предмет, словами человека: «диван», «Рыжик» - с карты; «этот диван» или пусто - тот, что "
                    "сейчас перед роботом."
                ),
                required=False,
                default="",
            ),
            MCPToolParameter(
                name="near",
                type="string",
                description="Рядом с чем он стоит, если это сказали: имя точки или предмет, «кухня», «диван».",
                required=False,
                default="",
            ),
        ]

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    @property
    def llm_visible(self) -> bool:
        # Личности откроем вместе с пином ядра диалога, которое знает этот тул.
        return False

    def execute(self, new_name: str, target: str = "", near: str = "") -> MCPToolResult:
        answer_by = time.monotonic() + float(kn.ACTION_CLASSES["action.local"].timeout_s) - REPLY_MARGIN_S
        layer = self._layer_source()
        if layer is None:
            return self._refused(map_items.LAYER_SILENT, "Не переименовал: слой карты молчит")
        place = map_items.place_of(layer["map"], self._waypoints.get_active_map(), self._waypoints.list_waypoints())
        point = waypoint_names.resolve(new_name, [point["name"] for point in place.points]).name
        if point:
            return self._refused(NAME_OF_A_POINT, f"Не переименовал: «{point}» — так называется точка на карте")
        now = self.node.get_clock().now().nanoseconds / 1e9
        item = map_items.pointed(layer, place, self._pose_source, now, target, near)
        if item.options:
            question = f"{item.trouble}. Какой назвать? Тот, что передо мной, — скажи «этот»"
            return self._refused(map_items.SEVERAL, question, options=item.options)
        if item.trouble:
            return self._refused(kn.NAV_UNKNOWN_TARGET, item.trouble)
        return self._record(item, new_name, answer_by)

    def _record(self, item: map_items.Pointed, new_name: str, answer_by: float) -> MCPToolResult:
        """Кличку записывает слой; его же словами и ответ."""
        outcome, response = self._ask_layer(item, new_name, answer_by)
        if outcome.kind == SVC_UNAVAILABLE:
            return self._refused(outcome.kind, "Не переименовал: слой карты не отвечает")
        if response is None:
            return self._refused(outcome.kind, "Слой карты не ответил вовремя: записана ли кличка, не знаю")
        if not response.ok:
            return self._refused(REFUSED, response.message)
        self.log_info(f"🏷️ {response.message} ({response.item_id})")
        data = {
            "name": ru_class(response.class_name),
            "nickname": response.nickname,
            "summary": map_items.sentence(response.message),
        }
        return MCPToolResult(success=True, message=response.message, data=data)

    def _ask_layer(self, item: map_items.Pointed, new_name: str, answer_by: float) -> Tuple[Any, Any]:
        """Исход вызова сервиса и его ответ. Клиент один: заводится при первом вызове и больше не снимается."""
        from rob_box_perception_msgs.srv import RenameMapItem  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        if self._client is None:
            self._client = self.node.create_client(RenameMapItem, map_layer_status.RENAME_SERVICE)
        request = RenameMapItem.Request()
        request.item_id, request.class_name, request.nickname = item.item_id, item.class_name, new_name
        self._client.wait_for_service(timeout_sec=SERVICE_WAIT_S)
        left_s = max(0.0, answer_by - time.monotonic())
        return _call_with_response(self._client, request, left_s, map_layer_status.RENAME_SERVICE)

    def _refused(self, reason: str, message: str, **facts: Any) -> MCPToolResult:
        self.log_warning(f"🏷️ {message}")
        data = {"reason": reason, "summary": map_items.sentence(message), **facts}
        return MCPToolResult(success=False, error=reason, message=message, data=data)
