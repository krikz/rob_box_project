"""Слой Предметов карты (ADR-0169 §2, #4369): сопоставление, рождение, место, подтверждение.

Копит наблюдения названных классов профиля. Без ROS и без хранилища. Верить ли позе кадра, решают ворота (``gate``):
сюда доходят только кадры, за которые они поручились (решение Шифу В1 — по готовой карте при уверенной локализации).
Приметы и клички Предметам даёт ``naming`` по ответам облачной модели.
"""

from __future__ import annotations

import math
import uuid
from dataclasses import replace
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

from rob_box_perception.map_layer import matching, naming
from rob_box_perception.map_layer.aging import Aging
from rob_box_perception.map_layer.model import (
    CANDIDATE,
    CONFIRMED,
    GONE,
    HUMAN,
    MERGED,
    RETURNED,
    ROBOT,
    STALE,
    SUSPICION,
    LayerEvent,
    MapFrame,
    MapItem,
    MapObservation,
)
from rob_box_perception.map_layer.params import AgingParams, MapLayerParams, PortraitParams, ViewParams
from rob_box_perception.map_layer.portraits import Answer
from rob_box_perception.map_layer.visibility import GridView
from rob_box_perception.tracking.assignment import assign

#: Кто из двух слившихся остаётся: известнее, потом старше.
_RANK = {CONFIRMED: 0, STALE: 1, CANDIDATE: 2}
#: И чья кличка: сначала данная человеком, потом придуманная роботом.
_NICKNAME_RANK = {HUMAN: 0, ROBOT: 1, "": 2}


class MapLayer:
    """Предметы одной карты; ``items`` — известные из хранилища."""

    def __init__(
        self,
        params: Optional[MapLayerParams] = None,
        view: Optional[ViewParams] = None,
        aging: Optional[AgingParams] = None,
        items: Iterable[MapItem] = (),
    ) -> None:
        self.params = params or MapLayerParams()
        self._portraits = PortraitParams()
        self._items: Dict[str, MapItem] = {item.item_id: item for item in items}
        self._aging = Aging(self._items, self.params, view or ViewParams(), aging or AgingParams())

    def items(self) -> Tuple[MapItem, ...]:
        """Все Предметы, и кандидаты, и пропавшие."""
        return tuple(sorted(self._items.values(), key=lambda item: item.item_id))

    @property
    def suspected(self) -> bool:
        """Мебели нет на своих местах: похоже, неверна поза робота, а с ней и всё, что он видит."""
        return self._aging.suspected

    def wanted(self, now: float) -> Tuple[str, ...]:
        """Id Предметов, о которых пора спросить облачную модель."""
        if self.suspected:
            return ()
        return tuple(item.item_id for item in self.items() if naming.needs_portrait(item, now, self._portraits))

    def answered(self, answer: Answer, people: Iterable[str], now: float) -> Optional[LayerEvent]:
        """Модель рассмотрела Предмет; ``people`` — как зовут людей. Предмета уже нет или кличка есть — ``None``."""
        item = self._items.get(answer.item_id)
        if item is None or item.state not in (CONFIRMED, STALE) or item.portrait.nickname:
            return None
        busy = {other.portrait.nickname: f"это {other.class_name}" for other in self._items.values()}
        busy.update((name, "так зовут человека") for name in people)
        event = naming.after_answer(item, answer, busy, now, self._portraits)
        self._items[item.item_id] = event.item
        if event.kind == GONE:
            self._aging.forget_item(item.item_id)
        return event

    def localization_restored(self) -> None:
        """Ворота открылись заново: робот нашёл себя на карте."""
        self._aging.forget_position()

    def ingest(self, frame: MapFrame, grid: Optional[GridView] = None) -> List[LayerEvent]:
        """Один обработанный детектором кадр, и пустой тоже. Без сетки карты промахи не считаются."""
        whole, partial = matching.whole_and_partial(frame.observations, self.params)
        events: List[LayerEvent] = []
        present, unmatched = self._hit_known(whole, frame, events)
        live = self._live()
        present |= {item.item_id for obs in partial for item in live if matching.may_be_part(item, obs, self.params)}
        if not self._aging.suspected:
            present |= self._birth(unmatched, frame)
        events.extend(self._merge(present))
        events.extend(self._confirm())
        self._forget_candidates(frame.stamp)
        if grid is not None:
            events.extend(self._aging.look(frame, present, grid))
        if any(event.kind == SUSPICION for event in events):
            self._drop([item.item_id for item in self._live() if item.state == CANDIDATE])
        return events

    def _live(self) -> List[MapItem]:
        return [item for item in self.items() if item.state != GONE]

    def _hit_known(
        self, observations: Sequence[MapObservation], frame: MapFrame, events: List[LayerEvent]
    ) -> Tuple[Set[str], List[MapObservation]]:
        """Раздать наблюдения Предметам; вернуть, кого видели, и оставшиеся без пары."""
        live = self._live()
        costs = [[matching.distance(item, obs, self.params) for obs in observations] for item in live]
        unmatched = dict(enumerate(observations))
        present: Set[str] = set()
        for item_index, obs_index in assign(costs):
            item = live[item_index]
            present.add(item.item_id)
            seen = matching.seen_again(item, unmatched.pop(obs_index), frame, self.params)
            self._items[item.item_id] = seen
            if item.state == CANDIDATE:
                continue
            events.extend(self._aging.saw(seen))
            if item.state == STALE:
                events.append(LayerEvent(RETURNED, seen))
        return present, list(unmatched.values())

    def _birth(self, observations: Sequence[MapObservation], frame: MapFrame) -> Set[str]:
        """Наблюдение без пары — новый кандидат, если такой же предмет тут ещё не стоит."""
        present: Set[str] = set()
        for obs in observations:
            twins = [item.item_id for item in self._live() if matching.is_twin(item, obs, self.params)]
            if not twins:
                born = MapItem(
                    item_id=str(uuid.uuid4()),
                    class_name=obs.class_name,
                    state=CANDIDATE,
                    x=obs.x,
                    y=obs.y,
                    extent_m=obs.extent_m,
                    hits=1,
                    first_seen=frame.stamp,
                    last_seen=frame.stamp,
                    seen_from=(frame.camera,),
                )
                self._items[born.item_id] = born
                twins = [born.item_id]
            present.update(twins)
        return present

    def _merge(self, moved: Iterable[str]) -> List[LayerEvent]:
        """Предметы, чьё место уточнилось, могли сойтись с соседом: остаётся один, со своей историей."""
        events: List[LayerEvent] = []
        for item_id in sorted(moved):
            item = self._items.get(item_id)
            if item is None:
                continue
            others = [other for other in self._live() if other.item_id != item_id]
            twins = [other for other in others if matching.is_twin(item, other, self.params)]
            keep, *extra = sorted([item, *twins], key=lambda one: (_RANK[one.state], one.first_seen))
            named = min((keep, *extra), key=lambda one: _NICKNAME_RANK[one.portrait.nickname_source])
            if named is not keep:
                keep = replace(keep, portrait=named.portrait)
                self._items[keep.item_id] = keep
            self._drop([other.item_id for other in extra])
            events.extend(LayerEvent(MERGED, keep, other.item_id) for other in extra if other.state != CANDIDATE)
        return events

    def _confirm(self) -> List[LayerEvent]:
        """Кандидат, набравший попадания и ракурсы. На месте пропавшего такого же — это он вернулся, с прежним id.

        На месте забракованного моделью кандидат не в счёт: детектор ошибается здесь снова.
        """
        events: List[LayerEvent] = []
        for item in self._live():
            enough = item.hits >= self.params.confirm_hits and len(item.seen_from) >= self.params.confirm_views
            if item.state != CANDIDATE or not enough:
                continue
            gone = [
                old
                for old in self._items.values()
                if old.state == GONE and matching.distance(old, item, self.params) is not None
            ]
            back = [old for old in gone if old.portrait.rejections < self._portraits.rejections_to_drop]
            if gone:
                self._drop([item.item_id])
            if gone and not back:
                continue
            kind, confirmed = CONFIRMED, replace(item, state=CONFIRMED)
            if back:
                old = min(back, key=lambda one: math.hypot(one.x - item.x, one.y - item.y))
                kind = RETURNED
                confirmed = replace(
                    confirmed,
                    item_id=old.item_id,
                    first_seen=old.first_seen,
                    hits=old.hits + item.hits,
                    portrait=old.portrait,
                )
            self._items[confirmed.item_id] = confirmed
            events.append(LayerEvent(kind, confirmed))
        return events

    def _forget_candidates(self, stamp: float) -> None:
        """Кандидат, не набравший своего за окно, — случайное срабатывание."""
        window = self.params.confirm_window_sec
        old = [item for item in self._live() if item.state == CANDIDATE and stamp - item.first_seen > window]
        self._drop([item.item_id for item in old])

    def _drop(self, item_ids: Iterable[str]) -> None:
        for item_id in item_ids:
            del self._items[item_id]
            self._aging.forget_item(item_id)
