"""observe_video.py - ролик наблюдения «понаблюдай» в чат (#6158).

Ролик и мозаику держит узел наблюдения на Vision Pi (``observe_node``, архив ``/data/observations``). Бот берёт их по
id наблюдения сервисом ``/perception/observe/clip`` (тип ``rob_box_perception_msgs/srv/People``, как у снимка лица
#4469: ``person_id`` - id, ``op`` 0 - ролик, нет ролика - мозаика; ``data_json.kind`` - что пришло, байты - в ``jpeg``).
Id приходит в ``DialogOutput(kind=video)`` текстом JSON ``{"id", "caption"}``: байты по zenoh через диалог не гоняем.
"""

from __future__ import annotations

import asyncio
import json
import re
import threading
from typing import Any, Callable, Optional, Tuple

#: ``DialogOutput.kind`` ролика наблюдения. Ядро шлёт его, когда ``observe`` исполнен в ходе чата.
VIDEO_KIND = "video"
CLIP_SERVICE = "/perception/observe/clip"
OP_CLIP = 0
OP_MOSAIC = 1
#: Что отдал узел (``data_json.kind``): ролик mp4 или мозаика JPEG.
KIND_VIDEO = "video"
KIND_MOSAIC = "mosaic"
#: Ролик 1-2 МБ по проводной сети между Pi; с запасом на занятый узел.
CALL_TIMEOUT_S = 20.0
#: Id наблюдения - имя папки архива: ``20261217T211100Z_Курит_ли`` (UTC, потом слово вопроса до 24 знаков).
_ID_RE = re.compile(r"\d{8}T\d{6}Z_\w{1,24}")
#: Подпись в Telegram - до 1024 знаков; наша короче.
CAPTION_MAX = 1000

#: ``fetch(id, op)`` -> ``(ok, reason, kind, data)``; блокирует поток, звать из executor. В тестах подменяется.
Fetch = Callable[..., Tuple[bool, str, str, bytes]]

#: Причина отказа узла -> строка в чат (по-русски, без выдумок).
REFUSALS = {
    "bad_id": "Такого наблюдения нет в архиве робота.",
    "no_clip": "У этого наблюдения нет ни ролика, ни мозаики.",
    "privacy_mode": "В режиме выставки ролики наблюдений не отдаю.",
    "owner_unavailable": "Зрение робота (Vision Pi) не ответило - ролик не получил.",
}
REFUSAL_DEFAULT = "Ролик наблюдения получить не удалось."
SEND_FAILED = "Ролик в Telegram не ушёл."


def parse_payload(text: str) -> Optional[Tuple[str, str]]:
    """``(id, подпись)`` из текста ``DialogOutput(kind=video)`` или ``None``: не наш JSON или id не имя папки архива."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return None
    if not isinstance(data, dict):
        return None
    observation_id = data.get("id")
    if not isinstance(observation_id, str) or not _ID_RE.fullmatch(observation_id):
        return None
    return observation_id, str(data.get("caption") or "")[:CAPTION_MAX]


def refusal(reason: str) -> str:
    return REFUSALS.get(reason, REFUSAL_DEFAULT)


async def deliver(sender: Any, chat_id: int, payload: str, fetch: Fetch) -> None:
    """Ролик наблюдения в чат через отправщик чата (``ChatSender``): индикатор хода снят, байты берёт ``fetch`` у узла
    наблюдения на Vision. Ролика нет - мозаика снимком; отказ узла - честная строка с его причиной.

    Отдельной функцией, а не методом ``ChatSender``: класс у предела размера (ADR-0145).
    """
    await sender._end(chat_id)
    parsed = parse_payload(payload)
    if parsed is None:
        ok, reason, kind, data = False, "bad_id", "", b""
    else:
        ok, reason, kind, data = await asyncio.to_thread(fetch, parsed[0], OP_CLIP)
    if not (ok and data):
        sender._log.warning("ролик наблюдения не отправлен chat=%s: %s", chat_id, reason or "пустой ответ")
        await sender._say_plain(chat_id, refusal(reason))
        return
    caption = parsed[1] or None
    if kind == KIND_VIDEO:
        name = "send_video"

        def send() -> Any:
            return sender.bot.send_video(chat_id=chat_id, video=data, caption=caption, supports_streaming=True)

    else:
        name = "send_photo(мозаика)"

        def send() -> Any:
            return sender.bot.send_photo(chat_id=chat_id, photo=data, caption=caption)

    try:
        await sender._retry(name, send)
    except Exception as exc:  # noqa: BLE001 - отказ Bot API не «отправил»
        sender._log.warning("%s chat=%s не ушёл: %r", name, chat_id, exc)
        await sender._say_plain(chat_id, SEND_FAILED)


def ros_fetch(node: Any) -> Fetch:
    """Запрос ролика у узла наблюдения по ROS: клиент один на ноду; нет сервиса или ответа - ``owner_unavailable``."""

    def fetch(observation_id: str, op: int = OP_CLIP) -> Tuple[bool, str, str, bytes]:
        from rob_box_perception_msgs.srv import People  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        clients = node.__dict__.setdefault("_observe_clip_clients", {})
        if "client" not in clients:
            clients["client"] = node.create_client(People, CLIP_SERVICE)
        client = clients["client"]
        if not client.service_is_ready():
            return False, "owner_unavailable", "", b""
        request = People.Request()
        request.op, request.person_id = op, observation_id
        future, done = client.call_async(request), threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(CALL_TIMEOUT_S):
            return False, "owner_unavailable", "", b""
        try:
            response = future.result()
            info = json.loads(response.data_json or "{}") if response.ok else {}
            kind = str(info.get("kind") or "") if isinstance(info, dict) else ""
            return bool(response.ok), str(response.reason), kind, bytes(response.jpeg)
        except Exception:  # noqa: BLE001 - битый ответ = нет ответа, а не ролик
            return False, "owner_unavailable", "", b""

    return fetch
