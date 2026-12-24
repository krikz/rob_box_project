"""Клички Предметов одной карты: кому пора её дать и кто какой зовётся (ADR-0169 §3, #4369).

Кличка — у одного Предмета, поэтому решается по всем сразу. Какой она может быть, знает ``naming``.
"""

from __future__ import annotations

from dataclasses import replace
from typing import Dict, Iterable, Optional, Tuple

from rob_box_perception.map_layer import naming
from rob_box_perception.map_layer.model import CONFIRMED, GONE, STALE, LayerEvent, MapItem
from rob_box_perception.map_layer.params import PortraitParams
from rob_box_perception.map_layer.portraits import Answer


class Nicknames:
    """Клички одной карты. ``items`` — общий со слоем словарь: новый вид Предмета пишется в него."""

    def __init__(self, items: Dict[str, MapItem], params: PortraitParams) -> None:
        self._items = items
        self._params = params

    def wanted(self, now: float) -> Tuple[str, ...]:
        """Id Предметов, о которых пора спросить облачную модель."""
        return tuple(item_id for item_id, item in self._items.items() if naming.needs_portrait(item, now, self._params))

    def answered(self, answer: Answer, people: Iterable[str], now: float) -> Optional[LayerEvent]:
        """Модель рассмотрела Предмет; ``people`` — как зовут людей. Предмета уже нет или он описан — ``None``."""
        item = self._items.get(answer.item_id)
        if item is None or item.state not in (CONFIRMED, STALE) or naming.is_described(item.portrait):
            return None
        # Прежние клички и клички пропавших — тоже чьи-то: по ним о них ещё спросят.
        nicknames = [
            (nickname, other)
            for other in self._items.values()
            for nickname in (other.portrait.nickname, *other.portrait.former)
            if other is not item
        ]
        event = naming.after_answer(item, answer, naming.busy_names(nicknames, people), now, self._params)
        self._items[item.item_id] = event.item
        return event

    def rename(self, item_id: str, told: str, people: Iterable[str]) -> Tuple[Optional[LayerEvent], str]:
        """Человек назвал Предмет ``told``. Вернуть перемену и пусто — либо ``None`` и чем кличка не годится."""
        item = self._items.get(item_id)
        if item is None or item.state == GONE:
            return None, "этого предмета на карте уже нет"
        others = [other for other in self._items.values() if other is not item]
        nicknames = [(other.portrait.nickname, other) for other in others if other.state != GONE]
        nickname, problem = naming.human_nickname(told, naming.busy_names(nicknames, people))
        if problem:
            return None, problem
        for other in others:
            if other.state == GONE and naming.same_name(other.portrait.nickname, nickname):
                self._items[other.item_id] = replace(other, portrait=naming.without_nickname(other.portrait))
        event = naming.renamed(item, nickname)
        self._items[item_id] = event.item
        return event, ""
