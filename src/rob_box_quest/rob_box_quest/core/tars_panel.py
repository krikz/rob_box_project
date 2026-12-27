"""Панель метрик TARS 2: ответ супервизора (``/avatar/tars/panel_data``) → событие шлему (ADR-0085).

Состав ответа - шапка ``rob_box_supervisor.tars_panel``. Без ROS: чистая функция.
"""

from __future__ import annotations

import json
import time
from typing import Any, Optional

EVENT_TYPE = "tars_panel_data"
_TEXTS = ("request_id", "status", "datasource", "query", "title", "note", "summary", "url", "error")
#: Сколько элементов списка уходит в шлем: канал общий с телеметрией (ADR-0060). Супервизор держит предел сам, здесь -
#: страховка от чужого издателя.
_LISTS = {"series": 8, "lines": 40, "available": 12}


def panel_event(raw: Any, now: Optional[float] = None) -> Optional[dict]:
    """JSON супервизора → событие ``tars_panel_data``; не JSON-объект - ``None``."""
    try:
        payload = json.loads(raw or "")
    except (json.JSONDecodeError, TypeError):
        return None
    if not isinstance(payload, dict):
        return None
    event: dict = {"type": EVENT_TYPE}
    event.update({key: str(payload.get(key) or "") for key in _TEXTS})
    for key, limit in _LISTS.items():
        items = payload.get(key)
        event[key] = items[:limit] if isinstance(items, list) else []
    event["ts_ms"] = int((time.time() if now is None else now) * 1000)
    return event
