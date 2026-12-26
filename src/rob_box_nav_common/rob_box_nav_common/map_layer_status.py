"""Слой карты на шине (#4369, ADR-0169 §2.1): тема, формат, разбор и сервисы.

Издатель — нода ``map_layer`` на Main (``rob_box_perception.map_layer.runner``). Читают тулы на Sound Pi: ``map_items``
говорит, что где стоит, ``go_to_map_item`` подъезжает, ``rename_map_item`` узнаёт, о каком предмете речь, — и нода
детектора на Vision Pi: она рассматривает предметы из ``wanted`` и описывает их (``rob_box_perception.item_portrait``).

Тема защёлкнута (transient_local, глубина 1): поздний подписчик сразу получает последнее сообщение. Сообщение —
``std_msgs/String`` с JSON::

    {"v": 1, "t": 1797957123.5, "map": "place-a", "collecting": false, "why": "идёт съёмка карты", "items": […],
     "wanted": [], "walls": [], "signs": []}

``map`` — файл базы rtabmap от ``/maps/`` без ``.db``; пусто — какая карта активна, неизвестно. ``collecting`` —
отмечает ли слой предметы сейчас, ``why`` — что ему мешает. ``items`` — Предметы карты, у каждого поля ``MapItem``
(``rob_box_perception.map_layer.model``); кандидатов здесь нет, пропавшие (``gone``) есть. ``wanted`` — номера
Предметов, которым нужны описание и кличка. ``walls`` — стены карты, у каждой концы отрезка ``x1``, ``y1``, ``x2``,
``y2`` в кадре ``map``, м; пока новую карту снимают, их нет. ``signs`` — надписи, которые робот прочёл (#7302), у каждой
поля ``Sign`` (``rob_box_perception.map_layer.signs``): текст, на чём, место и куда табличка смотрит. Писавшие тему до
``wanted``, ``walls`` и ``signs`` этих полей не слали.

Кличку от человека записывает сервис ``RENAME_SERVICE`` (``rob_box_perception_msgs/RenameMapItem``) той же ноды: править
предметы больше некому. Снимок Предмета отдаёт ``PHOTO_SERVICE`` (``rob_box_perception_msgs/MapItemPhoto``).

Время — часы ноды слоя: в HIL это время сима.
"""

from __future__ import annotations

import json
from typing import Any, Dict, Iterable, Optional

TOPIC = "/map_layer/items"
RENAME_SERVICE = "/map_layer/rename"
PHOTO_SERVICE = "/map_layer/photo"
VERSION = 1
#: Состояния Предмета, о которых рассказывает тема (ADR-0169 §2.3).
CONFIRMED = "confirmed"
STALE = "stale"
GONE = "gone"


def payload(
    sent_at: float,
    map_name: str,
    collecting: bool,
    why: str,
    items: Iterable[Dict[str, Any]],
    wanted: Iterable[str] = (),
    walls: Iterable[Dict[str, float]] = (),
    signs: Iterable[Dict[str, Any]] = (),
) -> str:
    """Текст сообщения темы."""
    body = {
        "v": VERSION,
        "t": sent_at,
        "map": map_name,
        "collecting": collecting,
        "why": why,
        "items": list(items),
        "wanted": list(wanted),
        "walls": list(walls),
        "signs": list(signs),
    }
    return json.dumps(body, ensure_ascii=False)


def parse(text: Any) -> Optional[Dict[str, Any]]:
    """Слой из сообщения темы. Не JSON, чужая версия или нет списка Предметов — ``None``."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return None
    if not isinstance(data, dict) or data.get("v") != VERSION or not isinstance(data.get("items"), list):
        return None
    return data
