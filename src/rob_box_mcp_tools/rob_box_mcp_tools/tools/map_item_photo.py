#!/usr/bin/env python3
"""map_item_photo.py - тул ``map_item_photo``: снимок предмета карты в чат (#4369, ADR-0169 §3).

О каком предмете речь, решает ``core.map_items``. Снимок хранит слой карты: тул спрашивает у него
(``map_layer_status.PHOTO_SERVICE``), есть ли он, и отдаёт боту номер предмета, а сам файл бот забирает у слоя
(``rob_box_telegram.item_photo``). Вещь, которую носят, на карте не отмечена: «покажи мой рюкзак» - снимок с обхода, где она
попалась (``thing_memory``, #7610).
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional, Tuple

from rob_box_dialog import knowledge as kn

from rob_box_nav_common import map_layer_status

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import map_items
from ..core.action_outcome import SVC_UNAVAILABLE
from ..map_pose import MapPose
from ..thing_memory import ThingMemory
from .mapping import _call_with_response

if TYPE_CHECKING:
    from ..waypoint_adapter import WaypointAdapter

#: Слой снимка не дал - ``reason`` данных, сверх ``map_items`` и исходов вызова сервиса (``SVC_*``).
REFUSED = "refused"
#: Вещь видел, а снимка уже нет.
NO_PHOTO = "no_photo"

SERVICE_WAIT_S = 0.5
#: Ждём ответа слоя. Вместе с позой робота и поиском сервиса - меньше срока, который ядро даёт классу ``query``.
REPLY_S = 6.0


class MapItemPhotoTool(MCPTool):
    """Снимок мебели или техники, отмеченной на карте, - в чат."""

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
        self._client: Any = None

    @property
    def llm_visible(self) -> bool:
        return False  # голосу и ТАРС не даётся: снимок уходит в чат, а вслух его не покажешь

    @property
    def telegram_visible(self) -> bool:
        return True

    @property
    def slice(self) -> str:
        return "telegram"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.MEDIUM

    @property
    def name(self) -> str:
        return "map_item_photo"

    @property
    def read_only(self) -> bool:
        return True

    @property
    def description(self) -> str:
        return (
            "Прислать в чат снимок предмета с карты: каким робот увидел его, когда запоминал. Звать на «покажи "
            "Барсика», «пришли фото дивана», «как выглядит стол на кухне». Снимок в чат отправляет код после вызова, "
            "ты его не описываешь и не обещаешь без вызова. Предметов с таким словом несколько - тул ответит "
            "вопросом, какой показать: передай его человеку. Снимка ещё нет - скажет и это. Это память карты, а не "
            "камера: что видно сейчас, говорит get_perception_context."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="target",
                type="string",
                description="Какой предмет показать: слово человека или кличка, «диван», «Барсик».",
                required=True,
            ),
            MCPToolParameter(
                name="near",
                type="string",
                description=(
                    "Рядом с чем он стоит, если это сказали: имя точки, предмет или стена («кухня», «диван», "
                    "«стена»)."
                ),
                required=False,
                default="",
            ),
        ]

    def execute(self, target: str, near: str = "", chat: str = "") -> MCPToolResult:
        """``chat`` - скрытый аргумент хода: чат, откуда просят."""
        layer = self._layer_source()
        now = self.node.get_clock().now().nanoseconds / 1e9
        if layer is None:
            return self._thing(target, now, chat) or self._refused(map_items.LAYER_SILENT, "Не покажу: слой карты молчит")
        place = map_items.place_of(layer["map"], self._waypoints.get_active_map(), self._waypoints.list_waypoints())
        choice = map_items.choose(layer, place, self._pose_source(), now, target, near)
        if choice.options:
            return self._refused(map_items.SEVERAL, f"{choice.trouble}. Какой показать?", options=choice.options)
        if choice.item is None:
            return self._thing(target, now, chat) or self._refused(kn.NAV_UNKNOWN_TARGET, choice.trouble)
        return self._hand_over(choice.item)

    def _thing(self, target: str, now: float, chat: str) -> Optional[MCPToolResult]:
        """Вещь с обхода; не попадалась - ``None``. Снимок не у слоя, а в архиве наблюдений, поэтому просит его у бота сам тул."""
        found = self._things.recall(target, now)
        if not found.rows:
            return None
        if not (chat and found.photos):
            return self._refused(NO_PHOTO, f"Снимка уже нет. {found.said}")
        self._things.show(chat, found.photos)
        return MCPToolResult(success=True, message="", data={"status": "done", "summary": map_items.sentence(found.said)})

    def _hand_over(self, item: Dict[str, Any]) -> MCPToolResult:
        """Снимок у слоя есть - номер предмета и подпись уходят боту."""
        item_id = item["item_id"]
        outcome, response = self._ask_layer(item_id)
        if outcome.kind == SVC_UNAVAILABLE:
            return self._refused(outcome.kind, "Не покажу: слой карты не отвечает")
        if response is None:
            return self._refused(outcome.kind, "Не покажу: слой карты не ответил вовремя")
        if not response.ok:
            return self._refused(REFUSED, response.message)
        # «Отправил» здесь не говорим: файл ещё у слоя (как у ``person_photo``, ADR-0148).
        data = {
            "status": "done",
            "id": item_id,
            "photo_id": item_id,
            "photo_kind": kn.ITEM_PHOTO_KIND,
            "caption": map_items.described(item),
        }
        return MCPToolResult(success=True, message="", data=data)

    def _ask_layer(self, item_id: str) -> Tuple[Any, Any]:
        """Исход вызова сервиса и его ответ. Клиент один: заводится при первом вызове и больше не снимается."""
        from rob_box_perception_msgs.srv import MapItemPhoto  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        if self._client is None:
            self._client = self.node.create_client(MapItemPhoto, map_layer_status.PHOTO_SERVICE)
        request = MapItemPhoto.Request()
        request.item_id = item_id
        self._client.wait_for_service(timeout_sec=SERVICE_WAIT_S)
        return _call_with_response(self._client, request, REPLY_S, map_layer_status.PHOTO_SERVICE)

    def _refused(self, reason: str, message: str, **facts: Any) -> MCPToolResult:
        self.log_warning(f"🖼️ {message}")
        data = {"reason": reason, "summary": map_items.sentence(message), **facts}
        return MCPToolResult(success=False, error=reason, message=message, data=data)
