"""Состояние сторожа локализации (#5379) на шине: тема, формат, разбор.

Издатель — сторож в ноде ``followpath_watchdog`` (``rob_box_teleop.localization_guard_runner``). Читатели — тул навигации
(поездку снял сторож — фраза «потерял, где нахожусь на карте, — стою», а не «движение отменили») и консоль площадки
(«НЕТ КАРТЫ» поверх пульта, пока сторож закрыт).

Тема защёлкнута (transient_local, глубина 1): поздний подписчик сразу получает последнее состояние. Сообщение —
``std_msgs/String`` с JSON::

    {"v": 1, "t": <секунды UNIX, когда отправлено>, "state": "lost" | "alive",
     "reason": "start" | "odom" | "localization_pose" | "", "since": <секунды UNIX перехода в это состояние>}

``reason`` — почему сторож закрыт, пусто, когда открыт: ``start`` — нода поднялась и живой локализации ещё не видела;
``odom`` — молчит ``/odom`` (``icp_odometry`` в контейнере ``rtabmap``); ``localization_pose`` — молчит поза узла карты.
Время — настенные часы платы, а не часы ROS: в HIL у ноды время сима, а консоль показывает время суток.
"""

from __future__ import annotations

import json
from typing import Any, Dict, Optional

TOPIC = "/navigation/localization_guard"
VERSION = 1
STATE_LOST = "lost"
STATE_ALIVE = "alive"
REASON_START = "start"
REASON_ODOM = "odom"
REASON_LOCALIZATION_POSE = "localization_pose"


def payload(lost: bool, reason: str, sent_at: float, since: float) -> str:
    """Текст сообщения темы. У открытого сторожа причины нет."""
    body = {
        "v": VERSION,
        "t": round(float(sent_at), 3),
        "state": STATE_LOST if lost else STATE_ALIVE,
        "reason": str(reason or "") if lost else "",
        "since": round(float(since), 3),
    }
    return json.dumps(body, ensure_ascii=False)


def parse(text: Any) -> Optional[Dict[str, Any]]:
    """Состояние из сообщения темы. Не JSON, чужая версия или неизвестное состояние — ``None``."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return None
    if not isinstance(data, dict) or data.get("v") != VERSION:
        return None
    if data.get("state") not in (STATE_LOST, STATE_ALIVE):
        return None
    return data
