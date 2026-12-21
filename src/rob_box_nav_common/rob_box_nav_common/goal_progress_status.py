"""Сторож продвижения к цели (#6753) на шине: тема, формат, разбор.

Издатель — сторож в ноде ``followpath_watchdog`` (``rob_box_teleop.goal_progress_runner``): цель ``navigate_to_pose``
снята, потому что путь до неё не сокращался (цель за стеной — робот бродил бы до срока). Читатель — тул навигации: по
защёлке он отличает «цель снял сторож продвижения» от «движение отменили» и говорит честно.

Тема защёлкнута (transient_local, глубина 1): поздний подписчик сразу получает последнее срабатывание. Сообщение —
``std_msgs/String`` с JSON::

    {"v": 1, "t": <секунды UNIX, когда отправлено>, "state": "stalled", "goal_id": "<hex цели>",
     "remaining_m": <остаток пути, м>, "best_m": <лучший остаток, м>, "stalled_s": <без продвижения, с>,
     "note": "<строка журнала>"}

Тема живёт только срабатываниями: каждое — новое сообщение. Время — настенные часы платы.
"""

from __future__ import annotations

import json
from typing import Any, Dict, Optional

TOPIC = "/navigation/goal_progress"
VERSION = 1
STATE_STALLED = "stalled"


def payload(goal_id: str, remaining_m: float, best_m: float, stalled_s: float, note: str, sent_at: float) -> str:
    """Текст сообщения темы о снятой цели."""
    body = {
        "v": VERSION,
        "t": round(float(sent_at), 3),
        "state": STATE_STALLED,
        "goal_id": str(goal_id),
        "remaining_m": round(float(remaining_m), 2),
        "best_m": round(float(best_m), 2),
        "stalled_s": round(float(stalled_s), 1),
        "note": str(note),
    }
    return json.dumps(body, ensure_ascii=False)


def parse(text: Any) -> Optional[Dict[str, Any]]:
    """Срабатывание из сообщения темы. Не JSON, чужая версия или неизвестное состояние — ``None``."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return None
    if not isinstance(data, dict) or data.get("v") != VERSION or data.get("state") != STATE_STALLED:
        return None
    return data
