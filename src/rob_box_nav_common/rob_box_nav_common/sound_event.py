"""Звук, который ждать не может: тема, формат, разбор (#7608, #7610).

Издаёт ``ear_node`` на Sound Pi (``rob_box_voice``) в ту же секунду, как узнал: стекло, плач, писк датчика дыма. Остальные
звуки ждут ``/audio/heard`` (:mod:`rob_box_nav_common.heard_status`), там же - откуда. Сообщение - ``std_msgs/String`` с
JSON::

    {"v": 1, "t": 1797957123.5, "name": "glass", "sure": 0.78}

``t`` - когда кончился отрезок, в котором звук узнан, часы Sound Pi; ``name`` - имя из ``rob_box_voice.core.sound_tags``;
``sure`` - насколько уверена модель, 0..1. Звук тянется - сообщение повторится, но не чаще раза в полминуты.
"""

from __future__ import annotations

import json
import math
from typing import Any, NamedTuple, Optional

TOPIC = "/audio/sound_event"
VERSION = 1


class SoundEvent(NamedTuple):
    """Что прозвучало."""

    ended: float
    name: str
    sure: float


def payload(event: SoundEvent) -> str:
    """Текст сообщения темы."""
    return json.dumps({"v": VERSION, "t": round(event.ended, 3), "name": event.name, "sure": round(float(event.sure), 2)})


def parse(text: Any) -> Optional[SoundEvent]:
    """Звук из сообщения темы. Не JSON, чужая версия или не числа - ``None``."""
    try:
        data = json.loads(text)
        if data["v"] != VERSION:
            return None
        event = SoundEvent(float(data["t"]), str(data["name"]), float(data["sure"]))
    except (KeyError, TypeError, ValueError):
        return None
    return event if math.isfinite(event.ended) and math.isfinite(event.sure) else None
