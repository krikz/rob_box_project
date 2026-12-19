"""Имена знакомых лиц для хода диалога (rob_box_project#6159; тема - vector, rob_box_project#6188).

Последнее сообщение темы ``/perception/people/names`` (``std_msgs/String`` с JSON
``{"version": 1, "stamp": …, "people": [{"name": "Пётр Сергеевич", "aliases": ["Седой усач"]}]}``, при изменении
галереи и не реже раза в 5 с, ``TRANSIENT_LOCAL``; издатель - владелец ``/perception/people`` на Vision) - имена и
клички,
по которым ищут ``find_person`` и ``approach_person``. Ход берёт их портом ``V2Ports.people``, и валидатор не пускает
поиск человека по имени, которого у лиц нет (``command._check_people``: стенд HIL 18.12.2026 01:40Z,
``find_person(начальник)`` - «Не знаю человека по имени начальник», доклад пропал вторым шагом вереницы). Не знает
(``None``): сообщений не было, тема молчит дольше ``latched_registry.STALE_S``, список пуст (галерея ещё не прочитана)
или не разобран - тогда ход имена не сверяет, ответит тул. Чистый модуль: подписка и часы - у хоста (``dialog_node``).
"""

from __future__ import annotations

import json
import time
from typing import Any, Callable, Dict, Optional, Tuple

from .latched_registry import LatchedRegistry

#: Тема имён знакомых лиц (публикует ``vision_face_node``, rob_box_project#6188).
TOPIC = "/perception/people/names"


def parse(text: Any) -> Optional[Tuple[str, ...]]:
    """Имена и клички из сообщения темы, без повторов, в порядке темы, или ``None``: не JSON-объект, список пуст."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return None
    people = data.get("people") if isinstance(data, dict) else None
    known: Dict[str, None] = {}
    for row in people if isinstance(people, list) else ():
        for name in _spoken(row):
            known.setdefault(name, None)
    return tuple(known) or None


def _spoken(row: Any) -> Tuple[str, ...]:
    """Имя записи и её клички (пустые - мимо)."""
    if not isinstance(row, dict):
        return ()
    aliases = row.get("aliases")
    words = (row.get("name"), *(aliases if isinstance(aliases, list) else ()))
    return tuple(str(word).strip() for word in words if str(word or "").strip())


class PeopleRegistry(LatchedRegistry):
    """Имена и клички знакомых из последнего сообщения темы и когда оно пришло (часы хоста ``clock``)."""

    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        super().__init__(parse, clock)


__all__ = ["PeopleRegistry", "TOPIC", "parse"]
