"""Старение Предметов карты: промахи при Ожидаемой видимости и подозрение на локализацию (ADR-0169 §2.3, §2.4).

Промах — предмет обязан был найтись, и его нет много кадров подряд. Время само по себе не старит: в комнату не
заезжали — промахов нет. Если не нашлись сразу два разных предмета, а ничего знакомого рядом не видно, вероятнее
неверная поза робота, чем две переставленные вещи: промахи откатываются, слой ждёт. Увидел знакомое на своём месте —
поза была верна, и промахи возвращаются.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import AbstractSet, Dict, List, Optional, Set

from rob_box_core.object_classes import FAST_STALE_CLASSES, stale_misses_for

from rob_box_perception.map_layer.model import (
    CONFIRMED,
    GONE,
    RETURNED,
    STALE,
    SUSPICION,
    TRUSTED,
    LayerEvent,
    MapFrame,
    MapItem,
    Pose,
)
from rob_box_perception.map_layer.params import AgingParams, MapLayerParams, ViewParams
from rob_box_perception.map_layer.visibility import GridView, expected_visible

#: Кадры реже этого — о повороте между ними судить нельзя, с. Детектор отдаёт 2 кадра/с, и один может пропасть.
_MAX_FRAME_GAP_SEC = 1.25


@dataclass
class _Search:
    """Поиск одного Предмета: сколько кадров подряд и с какого времени его нет, откуда был прошлый промах."""

    frames: int = 0
    since: float = 0.0
    missed_from: Optional[Pose] = None

    def look(self, hidden: bool, stamp: float) -> None:
        """Ещё один кадр: Предмета на нём нет, а должен быть — или (``hidden``) искать его было негде."""
        if self.frames == 0:
            self.since = stamp
        self.frames = 0 if hidden else self.frames + 1

    def is_miss(self, stamp: float, params: AgingParams) -> bool:
        return self.frames >= params.miss_frames and stamp - self.since >= params.miss_sec


@dataclass(frozen=True)
class _Miss:
    stamp: float
    camera: Pose
    before: MapItem
    after: MapItem


class Aging:
    """Промахи Предметов одной карты. ``items`` — общий со слоем словарь: новый вид Предмета пишется в него."""

    def __init__(
        self,
        items: Dict[str, MapItem],
        layer: MapLayerParams,
        view: ViewParams,
        params: AgingParams,
    ) -> None:
        self._items = items
        self._layer = layer
        self._view = view
        self._params = params
        self._last_frame: Optional[MapFrame] = None
        self._searches: Dict[str, _Search] = {}
        #: Когда последний раз видели знакомое, и промахи после этого.
        self._familiar_at = -math.inf
        self._window: List[_Miss] = []
        #: Промахи, откаченные подозрением: вернутся, если поза окажется верной.
        self._withheld: List[_Miss] = []
        self._suspected_at: Optional[float] = None
        #: Подозреваемые и те, о ком подозрение уже разобрано: промахи вторых считаются как есть.
        self._suspects: Set[str] = set()
        self._settled: Set[str] = set()

    @property
    def suspected(self) -> bool:
        """Слой ждёт подтверждения локализации: не растёт и не стареет."""
        return self._suspected_at is not None

    def forget_position(self) -> None:
        """Робот нашёл себя на карте заново: прежние промахи и подозрения — о другой позе."""
        self._searches.clear()
        self._window.clear()
        self._withheld.clear()
        self._settled.clear()
        self._suspected_at = None

    def forget_item(self, item_id: str) -> None:
        """Предмета больше нет (забыт или поглощён другим)."""
        self._searches.pop(item_id, None)
        self._window = [miss for miss in self._window if miss.before.item_id != item_id]

    def saw(self, item: MapItem) -> List[LayerEvent]:
        """Известный Предмет стоит там, где он на карте: поза робота верна."""
        self._searches.pop(item.item_id, None)
        self._familiar_at = item.last_seen
        events = self._trust(f"{item.class_name} на своём месте") if self.suspected else []
        self._settled.discard(item.item_id)
        return events

    def look(self, frame: MapFrame, present: AbstractSet[str], grid: GridView) -> List[LayerEvent]:
        """Искать на кадре известные Предметы; ``present`` — id тех, кто на нём есть, хотя бы краем."""
        turning = self._is_turning(frame)
        self._last_frame = frame
        events: List[LayerEvent] = []
        if self._suspected_at is not None:
            if frame.stamp - self._suspected_at < self._params.suspicion_timeout_sec:
                return events
            self._withheld.clear()
            events.extend(self._trust("ничего знакомого так и не видно, верю глазам"))
        events.extend(self._give_back(present))
        for item in [item for item in self._items.values() if item.state in (CONFIRMED, STALE)]:
            search = self._searches.setdefault(item.item_id, _Search())
            if search.missed_from is not None and self._has_left(search.missed_from, frame.camera):
                search.missed_from = None
            hidden = turning or item.item_id in present or not expected_visible(item, frame, grid, self._view)
            search.look(hidden, frame.stamp)
            if not search.is_miss(frame.stamp, self._params) or not self._is_new_pass(item, search, frame):
                continue
            search.frames, search.missed_from = 0, frame.camera
            events.extend(self._miss(item, frame))
            if self.suspected:
                break
        return events

    def _is_turning(self, frame: MapFrame) -> bool:
        """Кадр смазан поворотом; соседнего кадра нет — судить не по чему, считаем, что смазан."""
        last = self._last_frame
        gap = frame.stamp - last.stamp if last is not None else 0.0
        if last is None or not 0.0 < gap <= _MAX_FRAME_GAP_SEC:
            return True
        return last.camera.turn_to(frame.camera) / gap > self._view.max_turn_rate

    def _has_left(self, missed_from: Pose, camera: Pose) -> bool:
        return missed_from.distance_to(camera.x, camera.y) >= self._params.left_m

    def _is_new_pass(self, item: MapItem, search: _Search, frame: MapFrame) -> bool:
        """Не та же стоянка перед пустым местом, а новый проезд: вернулся издалека или смотрит с другого места."""
        if item.last_missed is not None and frame.stamp - item.last_missed < self._params.miss_gap_sec:
            return False
        return search.missed_from is None or self._layer.is_new_view(search.missed_from, frame.camera)

    def _miss(self, item: MapItem, frame: MapFrame) -> List[LayerEvent]:
        stamp = frame.stamp
        missed = replace(item, misses=item.misses + 1, last_missed=stamp)
        if missed.misses >= stale_misses_for(item.class_name):
            missed = replace(missed, state=STALE if item.state == CONFIRMED else GONE, misses=0)
        self._items[item.item_id] = missed
        since = max(self._familiar_at, stamp - self._params.suspicion_window_sec)
        window = (*self._window, _Miss(stamp, frame.camera, item, missed))
        self._window = [miss for miss in window if miss.stamp > since]
        # Стулья не в счёт: их и правда переставляют.
        heavy = {miss.before.item_id for miss in self._window if miss.before.class_name not in FAST_STALE_CLASSES}
        if len(heavy - self._settled) >= 2:
            return self._suspect(heavy, stamp)
        return [LayerEvent(missed.state, missed)] if missed.state != item.state else []

    def _suspect(self, heavy: Set[str], stamp: float) -> List[LayerEvent]:
        """Откатить промахи окна и ждать: увидим знакомое, локализация подтвердится заново или выйдет срок."""
        names = ", ".join(sorted(self._items[item_id].class_name for item_id in heavy))
        events = [LayerEvent(SUSPICION, detail=f"не вижу на месте: {names}")]
        for miss in reversed(self._window):
            if self._items[miss.before.item_id].state != miss.before.state:
                events.append(LayerEvent(RETURNED, miss.before))
            self._items[miss.before.item_id] = miss.before
        self._withheld, self._window = self._window, []
        self._searches.clear()
        self._suspects = heavy
        self._suspected_at = stamp
        return events

    def _give_back(self, present: AbstractSet[str]) -> List[LayerEvent]:
        """Подозрение снял знакомый предмет: откаченные промахи — настоящие. Кто нашёлся на этом кадре, не в счёт."""
        events: List[LayerEvent] = []
        for miss in self._withheld:
            item = self._items.get(miss.after.item_id)
            if item is None or item.item_id in present:
                continue
            self._items[item.item_id] = miss.after
            self._searches[item.item_id] = _Search(missed_from=miss.camera)
            if miss.after.state != item.state:
                events.append(LayerEvent(miss.after.state, miss.after))
        self._withheld = []
        return events

    def _trust(self, why: str) -> List[LayerEvent]:
        self._settled |= self._suspects
        self._suspected_at = None
        return [LayerEvent(TRUSTED, detail=why)]
