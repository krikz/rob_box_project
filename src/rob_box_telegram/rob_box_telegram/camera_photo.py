"""camera_photo.py - живой снимок с камеры в чат: «пришли фото», «сфотографируй нас».

Какую камеру снять, называет тул ``camera_photo``: ``DialogOutput(kind=photo)`` с JSON ``{"id": "front", "caption",
"kind": "camera"}``. Кадр бот берёт сам - так же, как для команд /photo и /photo_up, - а отправляет, как снимок предмета карты
(``item_photo.deliver``).

Просили вслух - снимок идёт хозяину (:data:`OWNER`), и робот говорит, дошёл ли он (``aloud``): кроме бота, этого никто не
знает. Пока робот считает «три, два, один», бот уже держит камеру включённой (``warm``): первый кадр идёт секунду.
"""

from __future__ import annotations

import io
import json
import os
from typing import Any, Dict, List, NamedTuple, Optional, Sequence, Tuple

from rob_box_core.object_classes import STATIC_CLASS_WORDS
from rob_box_dialog.chats import chat_of

from . import item_photo
from .map_image import Picture, Point, Pose, marked_png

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
#: К подписи карты, когда робот на ней отмечен.
MARKED = ". Красная точка — я, стрелка — куда смотрю"
#: К подписи карты, на которой слой ещё ничего не отметил: иначе непонятно, где же мебель.
NOTHING_SEEN = ". Мебели и надписей на ней пока нет: отмечаю их, когда еду мимо"
#: Слой карты на шине. Зеркала ``rob_box_nav_common.map_layer_status``: в образе бота этого пакета нет.
LAYER_TOPIC, LAYER_VERSION, GONE = "/map_layer/items", 1, "gone"
#: Имя длиннее в подпись не берём: их под картинкой до тридцати, а подпись в Telegram - до 1024 знаков.
NAME_CHARS = 24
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
        if is_map(camera):
            picture, trouble = map_picture(node, pose_of(camera))
            return (picture.png if picture else b""), trouble
        topic = getattr(node, TOPICS.get(camera, ""), "")
        jpeg = node.camera_subscriptions.request(topic, node.camera_wait_s if wait_s is None else wait_s) if topic else None
        return (jpeg, "") if jpeg else (b"", NO_FRAME)

    return fetch


def is_map(photo_id: str) -> bool:
    """Просят карту: ``map`` или ``map:x:y:курс``."""
    return photo_id.partition(":")[0] == MAP


def pose_of(photo_id: str) -> Optional[Pose]:
    """Где робот, по ``id`` снимка карты: ``map:x:y:курс`` (тул ``camera_photo``).

    Просто ``map`` или не разобрать - ``None``."""
    name, _, rest = photo_id.partition(":")
    parts = rest.split(":")
    if name != MAP or len(parts) != 3:
        return None
    try:
        return Pose(*(float(part) for part in parts))
    except ValueError:
        return None


def points_of(text: Any) -> Tuple[Point, ...]:
    """Точки маршрута из темы ``/navigation/waypoints`` (JSON ``{map, waypoints: [{name, x, y, yaw}]}``);
    карты нет или не разобрать - ни одной."""
    try:
        data = json.loads(text)
        rows = data["waypoints"] if isinstance(data, dict) and data.get("map") else []
        named = [row for row in rows if str(row.get("name") or "")]
        return tuple(Point(str(row["name"]), float(row["x"]), float(row["y"])) for row in named)
    except (TypeError, ValueError, KeyError, AttributeError):
        return ()


class Layer(NamedTuple):
    """Что робот отметил на карте сам: мебель и прочитанные надписи."""

    things: Tuple[Point, ...]
    signs: Tuple[Point, ...]


def _short(name: str) -> str:
    """Имя одной строкой и не длиннее :data:`NAME_CHARS`."""
    words = " ".join(name.split())
    return words if len(words) <= NAME_CHARS else words[: NAME_CHARS - 1].rstrip() + "…"


def _thing_name(row: Dict[str, Any]) -> str:
    """Как предмет зовут: «диван Барсик», клички нет - «диван»; те же слова, что у тулов карты."""
    word = STATIC_CLASS_WORDS.get(str(row.get("class_name")), (str(row.get("class_name") or ""),))[0]
    portrait = row.get("portrait")
    nickname = str(portrait.get("nickname") or "") if isinstance(portrait, dict) else ""
    return _short(f"{word} {nickname}")


def _marks(rows: Any, name_of: Any) -> Tuple[Point, ...]:
    """Записи слоя отметками; без имени или места - пропускаются, остальных не прячут."""
    marks: List[Point] = []
    for row in rows if isinstance(rows, list) else []:
        try:
            mark = Point(name_of(row), float(row["x"]), float(row["y"]))
        except (TypeError, ValueError, KeyError, AttributeError):
            continue
        if mark.name:
            marks.append(mark)
    return tuple(marks)


def layer_of(text: Any) -> Optional[Layer]:
    """Мебель и надписи из темы ``/map_layer/items``; темы не слышно, формат чужой или активная карта неизвестна - ``None``.

    Пропавшее (``gone``) на карту не идёт."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return None
    if not isinstance(data, dict) or data.get("v") != LAYER_VERSION or not data.get("map"):
        return None
    items = data.get("items")
    present = [row for row in items if not (isinstance(row, dict) and row.get("state") == GONE)] if isinstance(items, list) else []
    return Layer(_marks(present, _thing_name), _marks(data.get("signs"), lambda row: f"«{_short(row['text'])}»"))


def map_picture(node: Any, pose: Optional[Pose] = None) -> Tuple[Optional[Picture], str]:
    """Карта картинкой: робот, точки маршрута, мебель и надписи на ней; её ещё нет или она битая - почему."""
    grid = getattr(node, "latest_map_grid", None)
    if grid is None:
        return None, NO_MAP
    layer = layer_of(getattr(node, "latest_map_layer", None)) or Layer((), ())
    try:
        return marked_png(grid, pose, points_of(getattr(node, "latest_waypoints", None)), layer.things, layer.signs), ""
    except (ValueError, TypeError, AttributeError):  # решётка не той формы: размеры не сходятся с данными
        return None, MAP_BROKEN


def legend(picture: Picture, layer: Optional[Layer] = None) -> str:
    """К подписи: где робот - если отмечен, и что за номера: «Точки: 1 — кухня. Мебель: 2 — диван Барсик»."""
    told = [MARKED if picture.marked else ""]
    first = 1
    for title, names in (("Точки", picture.points), ("Мебель", picture.things), ("Надписи", picture.signs)):
        if names:
            told.append(f". {title}: {_numbered(names, first)}")
        first += len(names)
    if layer is not None and not (layer.things or layer.signs):
        told.append(NOTHING_SEEN)
    return "".join(told)


def _numbered(names: Sequence[str], first: int) -> str:
    return ", ".join(f"{number} — {name}" for number, name in enumerate(names, first))


async def send_map(message: Any, node: Any) -> None:
    """Карта на /photo_map и кнопку «Карта» - та же картинка, что на «покажи карту»; карты нет - почему, словами."""
    picture, trouble = map_picture(node)
    if picture is None:
        await message.reply_text(f"⚠️ {trouble}.")
        return
    info = node.latest_map_grid.info
    size = f"{info.width * info.resolution:.1f}×{info.height * info.resolution:.1f} м".replace(".", ",")
    caption = f"🗺 Карта, {size}{legend(picture, layer_of(getattr(node, 'latest_map_layer', None)))}"
    await message.reply_photo(photo=io.BytesIO(picture.png), caption=caption[: item_photo.CAPTION_MAX])


async def deliver(sender: Any, chat_id: int, payload: str, node: Any) -> None:
    """Живой кадр в чат; просили вслух - ещё и слова роботу."""
    body = item_photo.body_of(payload)
    if body.get("warm"):
        ros_fetch(node, 0.0)(str(body.get("id") or ""))
        return
    shot = str(body.get("id") or "")
    if is_map(shot):
        trouble = await deliver_map(sender, chat_id, body, node)
    else:
        trouble = await item_photo.deliver(sender, chat_id, payload, ros_fetch(node))
    if body.get("aloud"):
        node.publish_tts(trouble or (SENT_ALOUD_MAP if is_map(shot) else SENT_ALOUD))


async def deliver_map(sender: Any, chat_id: int, body: Dict[str, Any], node: Any) -> str:
    """Карта в чат: подпись говорит, что робот и точки на ней отмечены, - только если они и правда отмечены."""
    picture, trouble = map_picture(node, pose_of(str(body.get("id") or "")))
    layer = layer_of(getattr(node, "latest_map_layer", None))
    caption = f"{body.get('caption') or ''}{legend(picture, layer) if picture else ''}"
    payload = json.dumps({**body, "caption": caption}, ensure_ascii=False)
    png = picture.png if picture else b""
    return await item_photo.deliver(sender, chat_id, payload, lambda _shot: (png, trouble))
