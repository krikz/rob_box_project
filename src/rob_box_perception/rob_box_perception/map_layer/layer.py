"""Слой Предметов карты (ADR-0169 §2, #4369): сопоставление, рождение, место, подтверждение.

Копит наблюдения названных классов профиля. Без ROS, без хранилища и кличек. Верить ли позе кадра, решают ворота
(``gate``): сюда доходят только кадры, за которые они поручились (решение Шифу В1 — по готовой карте при уверенной
локализации).
"""

from __future__ import annotations

import math
import uuid
from dataclasses import replace
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

from rob_box_core.object_classes import is_static_inanimate

from rob_box_perception.map_layer.aging import Aging
from rob_box_perception.map_layer.model import (
    CANDIDATE,
    CONFIRMED,
    GONE,
    MAP_STATUS_OK,
    MERGED,
    RETURNED,
    STALE,
    SUSPICION,
    LayerEvent,
    MapFrame,
    MapItem,
    MapObservation,
)
from rob_box_perception.map_layer.params import AgingParams, MapLayerParams, ViewParams
from rob_box_perception.map_layer.visibility import GridView
from rob_box_perception.tracking.assignment import assign

#: Кто из двух слившихся остаётся: известнее, потом старше.
_RANK = {CONFIRMED: 0, STALE: 1, CANDIDATE: 2}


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
        self._items: Dict[str, MapItem] = {item.item_id: item for item in items}
        self._aging = Aging(self._items, self.params, view or ViewParams(), aging or AgingParams())

    def items(self) -> Tuple[MapItem, ...]:
        """Все Предметы, и кандидаты, и пропавшие."""
        return tuple(sorted(self._items.values(), key=lambda item: item.item_id))

    def localization_restored(self) -> None:
        """Ворота открылись заново: робот нашёл себя на карте."""
        self._aging.forget_position()

    def ingest(self, frame: MapFrame, grid: Optional[GridView] = None) -> List[LayerEvent]:
        """Один обработанный детектором кадр, и пустой тоже. Без сетки карты промахи не считаются."""
        whole, partial = self._sort(frame.observations)
        events: List[LayerEvent] = []
        present, unmatched = self._hit_known(whole, frame, events)
        present |= {item.item_id for obs in partial for item in self._near(obs)}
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

    def _sort(self, observations: Sequence[MapObservation]) -> Tuple[List[MapObservation], List[MapObservation]]:
        """Наблюдения классов профиля: целые — вклад; обрезанные краем и вне дальности — только «предмет тут»."""
        whole: List[MapObservation] = []
        partial: List[MapObservation] = []
        for obs in observations:
            placed = obs.position_valid and obs.map_status == MAP_STATUS_OK and math.isfinite(obs.x + obs.y)
            if not placed or not is_static_inanimate(obs.class_name):
                continue
            in_range = self.params.min_distance_m <= obs.distance_m <= self.params.max_distance_m
            (whole if in_range and not obs.cut_off else partial).append(obs)
        return whole, partial

    def _live(self) -> List[MapItem]:
        return [item for item in self.items() if item.state != GONE]

    def _gate(self, item: MapItem) -> float:
        return max(self.params.match_min_m, item.extent_m / 2.0 + self.params.match_extent_extra_m)

    def _near(self, obs: MapObservation) -> List[MapItem]:
        """Живые Предметы того же класса, чьей частью может быть обрезанная рамка."""
        reach = [(item, self._gate(item) + item.extent_m / 2.0) for item in self._live()]
        return [
            item
            for item, limit in reach
            if item.class_name == obs.class_name and math.hypot(item.x - obs.x, item.y - obs.y) <= limit
        ]

    def _hit_known(
        self, observations: Sequence[MapObservation], frame: MapFrame, events: List[LayerEvent]
    ) -> Tuple[Set[str], List[MapObservation]]:
        """Раздать наблюдения Предметам; вернуть, кого видели, и оставшиеся без пары."""
        live = self._live()
        costs = [[self._cost(item, obs) for obs in observations] for item in live]
        unmatched = dict(enumerate(observations))
        present: Set[str] = set()
        for item_index, obs_index in assign(costs):
            item = live[item_index]
            present.add(item.item_id)
            seen = self._hit(item, unmatched.pop(obs_index), frame)
            self._items[item.item_id] = seen
            if item.state == CANDIDATE:
                continue
            events.extend(self._aging.saw(seen))
            if item.state == STALE:
                events.append(LayerEvent(RETURNED, seen))
        return present, list(unmatched.values())

    def _cost(self, item: MapItem, obs: MapObservation) -> Optional[float]:
        if item.class_name != obs.class_name:
            return None
        distance = math.hypot(item.x - obs.x, item.y - obs.y)
        return distance if distance <= self._gate(item) else None

    def _hit(self, item: MapItem, obs: MapObservation, frame: MapFrame) -> MapItem:
        weight = min(item.hits, self.params.place_memory_hits)
        seen_from = item.seen_from
        if all(self.params.is_new_view(pose, frame.camera) for pose in seen_from):
            seen_from = (*seen_from, frame.camera)[-self.params.max_seen_from :]
        return replace(
            item,
            state=CANDIDATE if item.state == CANDIDATE else CONFIRMED,
            x=(item.x * weight + obs.x) / (weight + 1),
            y=(item.y * weight + obs.y) / (weight + 1),
            extent_m=(item.extent_m * weight + obs.extent_m) / (weight + 1),
            hits=item.hits + 1,
            last_seen=frame.stamp,
            seen_from=seen_from,
            misses=0,
        )

    def _is_same(self, class_name: str, x: float, y: float, extent_m: float, item: MapItem) -> bool:
        """Два предмета одного класса так близко стоять не могут: это один."""
        limit = max(self.params.same_item_m, extent_m / 2.0, item.extent_m / 2.0)
        return item.class_name == class_name and math.hypot(item.x - x, item.y - y) <= limit

    def _birth(self, observations: Sequence[MapObservation], frame: MapFrame) -> Set[str]:
        """Наблюдение без пары — новый кандидат, если такой же предмет тут ещё не стоит."""
        present: Set[str] = set()
        for obs in observations:
            place = (obs.class_name, obs.x, obs.y, obs.extent_m)
            twins = [item.item_id for item in self._live() if self._is_same(*place, item)]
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
            place = (item.class_name, item.x, item.y, item.extent_m)
            twins = [other for other in self._live() if other.item_id != item_id and self._is_same(*place, other)]
            keep, *extra = sorted([item, *twins], key=lambda one: (_RANK[one.state], one.first_seen))
            self._drop([other.item_id for other in extra])
            events.extend(LayerEvent(MERGED, keep, other.item_id) for other in extra if other.state != CANDIDATE)
        return events

    def _confirm(self) -> List[LayerEvent]:
        """Кандидат, набравший попадания и ракурсы. На месте пропавшего такого же — это он вернулся, с прежним id."""
        events: List[LayerEvent] = []
        for item in self._live():
            enough = item.hits >= self.params.confirm_hits and len(item.seen_from) >= self.params.confirm_views
            if item.state != CANDIDATE or not enough:
                continue
            back = [old for old in self._items.values() if old.state == GONE and self._cost(old, item) is not None]
            kind, confirmed = CONFIRMED, replace(item, state=CONFIRMED)
            if back:
                old = min(back, key=lambda one: math.hypot(one.x - item.x, one.y - item.y))
                kind = RETURNED
                confirmed = replace(
                    confirmed, item_id=old.item_id, first_seen=old.first_seen, hits=old.hits + item.hits
                )
                self._drop([item.item_id])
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
