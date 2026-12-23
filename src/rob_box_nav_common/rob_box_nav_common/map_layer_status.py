"""Слой карты на шине (#4369, ADR-0169 §2.1): тема, формат, разбор.

Издатель — нода ``map_layer`` на Main (``rob_box_perception.map_layer.runner``). Читают тулы на Sound Pi: ``map_items``
говорит, что где стоит, ``go_to_map_item`` подъезжает.

Тема защёлкнута (transient_local, глубина 1): поздний подписчик сразу получает последнее сообщение. Сообщение —
``std_msgs/String`` с JSON::

    {"v": 1, "t": 1797957123.5, "map": "place-a", "collecting": false, "why": "идёт съёмка карты", "items": […]}

``map`` — файл базы rtabmap от ``/maps/`` без ``.db``; пусто — какая карта активна, неизвестно. ``collecting`` — отмечает
ли слой предметы сейчас, ``why`` — что ему мешает. ``items`` — Предметы карты, у каждого поля ``MapItem``
(``rob_box_perception.map_layer.model``); кандидатов здесь нет, пропавшие (``gone``) есть.

Время — часы ноды слоя: в HIL это время сима.
"""

from __future__ import annotations

import json
from typing import Any, Dict, Iterable, Optional

TOPIC = "/map_layer/items"
VERSION = 1
#: Состояния Предмета, о которых рассказывает тема (ADR-0169 §2.3).
CONFIRMED = "confirmed"
STALE = "stale"
GONE = "gone"


def payload(sent_at: float, map_name: str, collecting: bool, why: str, items: Iterable[Dict[str, Any]]) -> str:
    """Текст сообщения темы."""
    body = {
        "v": VERSION,
        "t": sent_at,
        "map": map_name,
        "collecting": collecting,
        "why": why,
        "items": list(items),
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
