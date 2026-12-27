"""``/faces``: список лиц у владельца галереи → текст в чат (issue #3655).

Список отдаёт ``/perception/people`` (``OP_LIST``) на Vision Pi; копию галереи на Sound Pi бот не читает (ADR-0159 В8).
Владелец не ответил - так и говорим, а не «лиц нет» (ADR-0148).
"""

from __future__ import annotations

import re
import time
from typing import Any, Callable, Mapping, Optional, Tuple

from .person_photo import ask_people

OP_LIST = 0
#: Сколько лиц в одном сообщении; свежие встречи владелец отдаёт первыми.
SHOWN_MAX = 10
UNAVAILABLE_TEXT = (
    "⚠️ Владелец лиц (Vision Pi) не ответил — список лиц получить не удалось. Галерея на этом узле не читается."
)
EMPTY_TEXT = "Лицевая база пуста."

#: ``list()`` -> ``(ok, причина, данные владельца)``; блокирует поток. В тестах подменяется.
PeopleList = Callable[[], Tuple[bool, str, Mapping[str, Any]]]


def ros_people_list(node: Any) -> PeopleList:
    """Список всех лиц у владельца по ROS; нет сервиса или ответа - ``owner_unavailable``."""

    def call() -> Tuple[bool, str, Mapping[str, Any]]:
        ok, reason, data, _jpeg = ask_people(node, OP_LIST, filter="all")
        return ok, reason, data

    return call


def ago(ts: Any, now: float) -> str:
    """Когда была встреча, словами: «2 мин назад»; времени нет - «время неизвестно»."""
    if not isinstance(ts, (int, float)) or ts <= 0:
        return "время неизвестно"
    passed = max(0, int(now - ts))
    if passed < 90:
        return "только что"
    if passed < 3600:
        return f"{passed // 60} мин назад"
    if passed < 86400:
        return f"{passed // 3600} ч назад"
    return f"{passed // 86400} дн назад"


def _line(person: Mapping[str, Any], now: float) -> str:
    # имя вводят люди: «_» или «*» в нём Telegram принял бы за разметку и отказал бы всему сообщению
    name = re.sub(r"([_*`\[])", r"\\\1", str(person.get("name") or "«незнакомец»"))
    count = person.get("encounters")
    return (f"• {name} `{str(person.get('id') or '?')[:8]}` — встреч {count if isinstance(count, int) else 0}, "
            f"последняя {ago(person.get('last_encounter_ts'), now)}")


def faces_text(ok: bool, data: Mapping[str, Any], now: Optional[float] = None) -> str:
    """Ответ владельца → сообщение: честный отказ, пустая база или первые :data:`SHOWN_MAX` лиц."""
    if not ok:
        return UNAVAILABLE_TEXT
    listed = data.get("people")
    people = [person for person in listed if isinstance(person, Mapping)] if isinstance(listed, list) else []
    if not people:
        return EMPTY_TEXT
    total = data.get("total")
    moment = time.time() if now is None else now
    head = f"*Лица* ({total if isinstance(total, int) else len(people)}):"
    return "\n".join([head, "", *(_line(person, moment) for person in people[:SHOWN_MAX])])


__all__ = ["EMPTY_TEXT", "OP_LIST", "SHOWN_MAX", "UNAVAILABLE_TEXT", "ago", "faces_text", "ros_people_list"]
