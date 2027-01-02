"""Услышанное на шине (#7608): тема, формат, разбор.

Издаёт ``ear_node`` на Sound Pi (``rob_box_voice``) раз в несколько секунд, пока тему слушают. Читает журнал звуков
(``rob_box_mcp_tools.sounds_runner``) на той же плате. Сообщение - ``std_msgs/String`` с JSON::

    {"v": 1, "t": 1797957123.5, "s": 5.0, "dba": -61.2, "own": true, "own_dba": -55.4, "angles": [0.0055, …], "sounds": ["water"]}

``t`` - когда кончился отрезок, часы Sound Pi; ``s`` - сколько он длился; ``dba`` - громкость вокруг относительно полной
шкалы микрофона, меньше нуля; ``own`` - вычтен ли шум самого робота: пока он не узнан, он входит в громкость, а ровный звук
не ищется; ``own_dba`` - сколько шумит он сам, той же меркой, не узнан - ``null``: во сколько раз громче робота, видно без
шумомера; ``angles`` - вероятность каждого угла в осях платы микрофонов, против часовой от её оси X, сумма около единицы (как
плата повёрнута на роботе, узнаёт ``rob_box_mcp_tools.core.board_turn``);
``sounds`` - что звучало с прошлого сообщения, имена из ``rob_box_voice.core.sound_tags`` и ``chirp`` - редкий писк; не узнал
ничего - пусто.

Звука в сообщении нет и быть не может: по этим числам слов не восстановить.

Тем же форматом ухо говорит, с какой стороны только что говорили (:data:`VOICE_TOPIC`): отрезок - сама фраза, от начала речи до конца,
``sounds`` пуст. «Робот, подойди ко мне» - из-за спины.
"""

from __future__ import annotations

import json
import math
from typing import Any, NamedTuple, Optional, Tuple

TOPIC = "/audio/heard"
VOICE_TOPIC = "/audio/voice"
VERSION = 1


class HeardStatus(NamedTuple):
    """Что услышано за один отрезок."""

    ended: float
    seconds: float
    level_dba: float
    own_known: bool
    angles: Tuple[float, ...]
    sounds: Tuple[str, ...] = ()
    own_dba: Optional[float] = None


def payload(status: HeardStatus) -> str:
    """Текст сообщения темы."""
    body = {
        "v": VERSION,
        "t": round(status.ended, 3),
        "s": round(status.seconds, 2),
        "dba": round(status.level_dba, 1),
        "own": bool(status.own_known),
        "own_dba": None if status.own_dba is None else round(status.own_dba, 1),
        "angles": [round(float(share), 5) for share in status.angles],
        "sounds": list(status.sounds),
    }
    return json.dumps(body)


def parse(text: Any) -> Optional[HeardStatus]:
    """Услышанное из сообщения темы. Не JSON, чужая версия или не числа - ``None``."""
    try:
        data = json.loads(text)
        if data["v"] != VERSION:
            return None
        angles = tuple(float(share) for share in data["angles"])
        sounds = tuple(str(name) for name in data["sounds"])
        own = data.get("own_dba")
        status = HeardStatus(
            float(data["t"]),
            float(data["s"]),
            float(data["dba"]),
            bool(data["own"]),
            angles,
            sounds,
            None if own is None else float(own),
        )
    except (KeyError, TypeError, ValueError):
        return None
    if not angles or not all(math.isfinite(value) for value in (*status[:3], status.own_dba or 0.0, *angles)):
        return None
    return status
