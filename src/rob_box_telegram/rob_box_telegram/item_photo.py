"""item_photo.py - снимок предмета карты в чат: «покажи Барсика» (#4369, ADR-0169 §3).

Снимки хранит слой карты (``map_layer_node`` на Main Pi). Бот берёт снимок по номеру предмета сервисом
``/map_layer/photo`` (``rob_box_perception_msgs/srv/MapItemPhoto``). Номер и подпись приходят в
``DialogOutput(kind=photo)`` текстом JSON ``{"id", "caption", "kind": "map_item"}``: байты по zenoh через диалог не
гоняем, а от снимка лица (``person_photo``) его отличает ``kind``.
"""

from __future__ import annotations

import asyncio
import json
import threading
from typing import Any, Callable, Dict, Tuple

from rob_box_dialog import knowledge as kn

from . import person_photo

#: Сервис слоя карты. Зеркало ``rob_box_nav_common.map_layer_status.PHOTO_SERVICE``: в образе бота этого пакета нет.
PHOTO_SERVICE = "/map_layer/photo"
#: Сколько ищем сервис в сети: клиент заводится при первом снимке.
SERVICE_WAIT_S = 1.0
#: Сколько ждём снимок: до 50 КБ по проводу между Pi, с запасом на занятый слой.
CALL_TIMEOUT_S = 8.0
#: Подпись в Telegram - до 1024 знаков; наша короче, это страховка.
CAPTION_MAX = 1000

#: Отказы - без точки в конце, как у слоя: точку ставит ``deliver``.
NO_ANSWER = "Слой карты не ответил, снимок не получил"
NO_PHOTO = "Снимок получить не удалось"

#: ``fetch(id)`` -> ``(jpeg, почему его нет)``; блокирует поток, звать из executor. В тестах подменяется.
Fetch = Callable[[str], Tuple[bytes, str]]


def body_of(payload: str) -> Dict[str, Any]:
    """JSON из ``DialogOutput``; не объект - пусто."""
    try:
        body = json.loads(payload)
    except (TypeError, ValueError):
        return {}
    return body if isinstance(body, dict) else {}


def kind_of(payload: str) -> str:
    """Чей снимок просят (``knowledge.PHOTO_KINDS``); у снимка лица вида нет - пусто."""
    return str(body_of(payload).get("kind") or "")


async def deliver(sender: Any, chat_id: int, payload: str, fetch: Fetch) -> str:
    """Снимок предмета или живой кадр (``camera_photo``) в чат через отправщик чата (``ChatSender``). Возвращает, что не так:
    снимка нет - слова ``fetch``, почему; ушёл - пусто.

    Снимок с подписью и есть ответ, фразы следом нет. Отдельной функцией, а не методом ``ChatSender``: класс у предела
    размера (ADR-0145).
    """
    body = body_of(payload)
    jpeg, trouble = await asyncio.to_thread(fetch, str(body.get("id") or ""))
    await sender._end(chat_id)  # пока снимка нет, «печатает» горит: первый кадр камеры ждём до пяти секунд
    if not jpeg:
        sender._log.warning("снимок %s не отправлен chat=%s: %s", kind_of(payload), chat_id, trouble or "пустой ответ")
        said = f"{trouble or NO_PHOTO}."
        await sender._say_plain(chat_id, said)
        return said
    caption = str(body.get("caption") or "")[:CAPTION_MAX] or None

    def send() -> Any:
        return sender.bot.send_photo(chat_id=chat_id, photo=jpeg, caption=caption)

    try:
        await sender._retry(f"send_photo({kind_of(payload)})", send)
    except Exception as exc:  # noqa: BLE001 - отказ Bot API не «отправил»
        sender._log.warning("снимок %s chat=%s не ушёл: %r", kind_of(payload), chat_id, exc)
        await sender._say_plain(chat_id, person_photo.failed_phrase())
        return person_photo.failed_phrase()
    return ""


def ros_fetch(node: Any) -> Fetch:
    """Запрос снимка у слоя карты по ROS: клиент один на ноду; нет сервиса или ответа - ``NO_ANSWER``."""

    def fetch(item_id: str) -> Tuple[bytes, str]:
        from rob_box_perception_msgs.srv import MapItemPhoto  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        clients = node.__dict__.setdefault("_item_photo_clients", {})
        if "client" not in clients:
            clients["client"] = node.create_client(MapItemPhoto, PHOTO_SERVICE)
        client = clients["client"]
        if not client.wait_for_service(timeout_sec=SERVICE_WAIT_S):
            return b"", NO_ANSWER
        request = MapItemPhoto.Request()
        request.item_id = item_id
        future, done = client.call_async(request), threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(CALL_TIMEOUT_S) or future.exception() is not None:
            return b"", NO_ANSWER
        response = future.result()
        return bytes(response.jpeg), response.message

    return fetch
