"""camera_photo.py - живой снимок с камеры в чат: «пришли фото», «сфотографируй нас».

Какую камеру снять, называет тул ``camera_photo``: ``DialogOutput(kind=photo)`` с JSON ``{"id": "front", "caption",
"kind": "camera"}``. Кадр бот берёт сам - так же, как для команд /photo и /photo_up, - а отправляет, как снимок предмета карты
(``item_photo.deliver``).

Просили вслух - снимок идёт хозяину (:data:`OWNER`), и робот говорит, дошёл ли он (``aloud``): кроме бота, этого никто не
знает. Пока робот считает «три, два, один», бот уже держит камеру включённой (``warm``): первый кадр идёт секунду.
"""

from __future__ import annotations

import os
from typing import Any, Dict, Optional, Tuple

from rob_box_dialog.chats import chat_of

from . import item_photo
from .map_image import occupancy_png

#: Камера тула ``camera_photo`` - параметр ноды с её темой.
TOPICS: Dict[str, str] = {"front": "camera_topic", "ceiling": "camera_up_topic"}
#: «Покажи карту»: последняя решётка RTAB-Map, что бот держит для /photo_map (``telegram_node.latest_map_grid``).
MAP = "map"
#: Всё, что тул может назвать камерой (``rob_box_mcp_tools.tools.camera_photo``).
CAMERAS: Tuple[str, ...] = (*TOPICS, MAP)
#: Чат хозяина в ``DialogOutput.channel_ref`` - зеркало ``rob_box_mcp_tools.tools.camera_photo.OWNER``: номера чата тул не знает.
OWNER = "telegram:owner"
#: Почему снимка нет - без точки в конце: её ставит ``item_photo.deliver``.
NO_FRAME = "Снимка нет: камера не отдаёт кадр"
NO_MAP = "Карты нет: я её ещё не построил"
MAP_BROKEN = "Карту не получилось нарисовать"
SENT_ALOUD = "Готово! Снимок у хозяина в Телеграме."
SENT_ALOUD_MAP = "Готово! Карта у хозяина в Телеграме."


def owner_chat() -> int:
    """Чат хозяина: ему же робот пишет о батарее и здоровье. Не задан - 0."""
    return int(os.environ.get("HEALTH_ALERT_CHAT_ID") or 0)


def chat_for(channel_ref: str) -> Optional[int]:
    """Чат ``DialogOutput``: свой номер или хозяин; чужой канал - ``None``."""
    return owner_chat() if channel_ref == OWNER else chat_of(channel_ref)


def ros_fetch(node: Any, wait_s: Optional[float] = None) -> item_photo.Fetch:
    """Свежий кадр камеры; блокирует поток до ``camera_wait_s``: подписка на камеру живёт, только пока просят кадр."""

    def fetch(camera: str) -> Tuple[bytes, str]:
        if camera == MAP:
            return map_picture(node)
        topic = getattr(node, TOPICS.get(camera, ""), "")
        jpeg = node.camera_subscriptions.request(topic, node.camera_wait_s if wait_s is None else wait_s) if topic else None
        return (jpeg, "") if jpeg else (b"", NO_FRAME)

    return fetch


def map_picture(node: Any) -> Tuple[bytes, str]:
    """Карта картинкой; её ещё нет или она битая - почему."""
    grid = getattr(node, "latest_map_grid", None)
    if grid is None:
        return b"", NO_MAP
    try:
        return occupancy_png(grid), ""
    except (ValueError, TypeError, AttributeError):  # решётка не той формы: размеры не сходятся с данными
        return b"", MAP_BROKEN


async def deliver(sender: Any, chat_id: int, payload: str, node: Any) -> None:
    """Живой кадр в чат; просили вслух - ещё и слова роботу."""
    body = item_photo.body_of(payload)
    if body.get("warm"):
        ros_fetch(node, 0.0)(str(body.get("id") or ""))
        return
    trouble = await item_photo.deliver(sender, chat_id, payload, ros_fetch(node))
    if body.get("aloud"):
        node.publish_tts(trouble or (SENT_ALOUD_MAP if body.get("id") == MAP else SENT_ALOUD))
