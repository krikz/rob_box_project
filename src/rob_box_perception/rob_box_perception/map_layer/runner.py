"""Слой карты за работой: сигналы ноды → ворота → слой → файл и тема ``/map_layer/items`` (ADR-0169 §2, #4369).

Без ROS: время, кадры, сетку и активную карту приносит нода. Поэтому вся дорога от кадра до файла проверяется записью
мастерской (``test_runner_4369.py``).

Сообщение темы — ``std_msgs/String`` с JSON, защёлкнуто: какая карта, копим ли сейчас и почему нет, и Предметы карты
(поля ``MapItem``) без кандидатов::

    {"v": 1, "t": 1797957123.5, "map": "place-a", "collecting": false, "why": "режим rtabmap — mapping", "items": […]}
"""

from __future__ import annotations

import json
import math
import sqlite3
from dataclasses import asdict
from pathlib import Path
from typing import Callable, List, NamedTuple, Optional, Tuple

from rob_box_nav_common import localization_guard_status
from rob_box_nav_common.rtabmap_stats import MapUpdate, Planar
from rob_box_perception import camera_frame
from rob_box_perception.active_map import MapId, map_name_for
from rob_box_perception.map_layer import store
from rob_box_perception.map_layer.gate import LayerFeed, LocalizationGate
from rob_box_perception.map_layer.layer import MapLayer
from rob_box_perception.map_layer.model import (
    CANDIDATE,
    CONFIRMED,
    GONE,
    MERGED,
    RETURNED,
    STALE,
    SUSPICION,
    TRUSTED,
    LayerEvent,
    MapItem,
    Pose,
)
from rob_box_perception.map_layer.params import ViewParams
from rob_box_perception.map_layer.visibility import GridView, map_frame

TOPIC = "/map_layer/items"
VERSION = 1

#: Столько без кадра с известным местом камеры — слой не копит, с.
_NO_CAMERA_SEC = 5.0
#: Штамп кадра отстоит от часов ноды не больше, с. Иначе он не отсюда: на стенде HIL боевая нода слышит и кадры
#: симулятора, а снятое в симуляторе не должно попасть в карту мастерской.
_MAX_FRAME_LAG_SEC = 2.0
#: Место и счётчики Предметов уточняет каждый кадр: если больше ничего не случилось, публикуем и пишем не чаще, с.
_REFINED_SEC = 60.0

_EVENT_WORDS = {
    CONFIRMED: "новый предмет",
    STALE: "предмет не нашёлся на месте",
    GONE: "предмет пропал",
    RETURNED: "предмет снова на месте",
    MERGED: "два предмета оказались одним",
    SUSPICION: "похоже, неверна поза робота",
    TRUSTED: "позе робота снова верим",
}


class _Status(NamedTuple):
    """Чем занят слой: какая карта, копит ли он и что ему мешает."""

    map: str
    collecting: bool
    why: str = ""


class MapLayerRunner:
    """Слой активной карты. ``now`` — секунды одних и тех же часов; ``tick`` — раз в секунду."""

    def __init__(
        self,
        root: Path,
        active_map: Callable[[], MapId],
        publish: Callable[[str], None],
        log: Callable[[str, str], None],
    ) -> None:
        self._root = root
        self._active_map = active_map
        self._publish = publish
        self._log = log
        self._view = ViewParams()
        self._gate = LocalizationGate()
        self._feed = LayerFeed(self._gate)
        self._layer = MapLayer()
        self._grid: Optional[GridView] = None
        self._map: Optional[MapId] = None
        self._map_trouble = ""
        self._frame_at = -math.inf
        self._frame_trouble = ""
        self._camera_at = -math.inf
        self._shown: Tuple[Optional[_Status], Tuple[MapItem, ...]] = (None, ())
        self._shown_at = -math.inf
        self._saved: Tuple[MapItem, ...] = ()

    def on_mode(self, mode: str, now: float) -> None:
        """Режим узла rtabmap — слово из ``rtabmap_mode``."""
        self._gate.on_mode(mode, now)

    def on_guard(self, text: str, now: float) -> None:
        """Сообщение сторожа локализации."""
        status = localization_guard_status.parse(text)
        self._gate.on_guard(status is not None and status["state"] == localization_guard_status.STATE_ALIVE, now)

    def on_update(self, update: MapUpdate, now: float) -> None:
        """Обновление узла карты (``/rtabmap/info``)."""
        if update.base is None or update.path_m is None:
            return
        correction = None if update.correction is None else _pose(update.correction)
        self._gate.on_update(_pose(update.base), correction, update.path_m, now)

    def on_pose_set(self, now: float) -> None:
        """Позу роботу задали со стороны."""
        self._gate.on_pose_set(now)

    def on_grid(self, grid: GridView) -> None:
        """Новая сетка карты. Приходит один раз, и чья она — не сказано: смена карты её не сбрасывает."""
        self._grid = grid

    def on_frame(self, text: str, now: float) -> None:
        """Сообщение ``/perception/frames``."""
        frame = camera_frame.parse(text)
        self._frame_at = now
        self._frame_trouble = _trouble_with(frame, now)
        if not self._frame_trouble:
            self._camera_at = now
            self._feed.put(map_frame(frame, self._view), now)

    def tick(self, now: float) -> None:
        """Проверить карту, отдать слою дождавшиеся кадры и показать, что вышло."""
        self._follow_map(now)
        events = self._feed.feed(self._layer, self._grid, now)
        for event in events:
            self._log("info", _event_line(event))
        self._show(events, now)

    def stop(self) -> None:
        """Нода останавливается: дописать слой."""
        self._save()

    def _follow_map(self, now: float) -> None:
        """Сменилась активная карта — сменить и слой. Базу не прочесть — пока верим, что карта прежняя."""
        try:
            active = self._active_map()
        except sqlite3.Error as error:
            if str(error) != self._map_trouble:
                self._map_trouble = str(error)
                self._log("warning", f"какая карта активна, не узнать: {error}")
            return
        self._map_trouble = ""
        if active == self._map:
            return
        self._save()
        self._map = active
        path = self._file()
        self._saved = store.load(path, self._log) if path is not None else ()
        self._layer = MapLayer(items=self._saved)
        self._gate.on_map(str(path or ""), now)

    def _file(self) -> Optional[Path]:
        """Файл слоя; карта неизвестна или в ней ещё нет ни одного узла — ``None``."""
        if self._map is None or self._map.first_node is None:
            return None
        return store.layer_path(self._root, self._map)

    def _items(self) -> Tuple[MapItem, ...]:
        """Предметы, о которых стоит рассказать: кандидат — ещё не Предмет."""
        return tuple(item for item in self._layer.items() if item.state != CANDIDATE)

    def _status(self, now: float) -> _Status:
        name = map_name_for(self._map.db) if self._map is not None else ""
        trouble = self._gate.closed_because(now) or self._no_camera(now)
        if trouble:
            return _Status(name, False, trouble)
        return _Status(name, True, "" if self._grid is not None else "но не старим: нет сетки карты")

    def _no_camera(self, now: float) -> str:
        if now < self._camera_at + _NO_CAMERA_SEC:
            return ""
        return self._frame_trouble if now < self._frame_at + _NO_CAMERA_SEC else "кадры камеры не приходят"

    def _show(self, events: List[LayerEvent], now: float) -> None:
        """Опубликовать и записать слой: перемены — сразу, уточнённые места — раз в минуту."""
        status = self._status(now)
        news = status != self._shown[0]
        if news:
            self._log("info", _status_line(status))
        if not events and not news and now < self._shown_at + _REFINED_SEC:
            return
        self._shown_at = now
        items = self._items()
        if (status, items) != self._shown:
            self._shown = (status, items)
            body = {"v": VERSION, "t": now, **status._asdict(), "items": [asdict(item) for item in items]}
            self._publish(json.dumps(body, ensure_ascii=False))
        self._save()

    def _save(self) -> None:
        """Записать слой, если он не тот, что в файле. Не вышло — следующая попытка через минуту."""
        path, items = self._file(), self._items()
        if path is None or items == self._saved:
            return
        try:
            store.save(path, items)
        except OSError as error:
            self._log("error", f"слой карты не записан: {error}")
        else:
            self._saved = items


def _trouble_with(frame: Optional[camera_frame.CameraFrame], now: float) -> str:
    """Почему кадр не положить на карту. Пусто — можно."""
    if frame is None:
        return "кадры камеры чужого формата"
    if abs(now - frame.stamp) > _MAX_FRAME_LAG_SEC:
        return "кадры камеры опаздывают или сняты по другим часам"
    return f"где камера, неизвестно: {frame.camera_status}" if frame.camera is None else ""


def _pose(planar: Planar) -> Pose:
    x, y, yaw_deg = planar
    return Pose(x, y, math.radians(yaw_deg))


def _status_line(status: _Status) -> str:
    line = f"карта {status.map or 'неизвестна'}: {'коплю предметы' if status.collecting else 'предметы не коплю'}"
    return f"{line}, {status.why}" if status.why else line


def _event_line(event: LayerEvent) -> str:
    words = _EVENT_WORDS[event.kind]
    if event.item is None:
        return f"{words}: {event.detail}"
    item = event.item
    line = f"{words}: {item.class_name} {item.item_id[:8]} в ({item.x:.2f}, {item.y:.2f}), ширина {item.extent_m:.2f} м"
    return f"{line}; второй был {event.other_id[:8]}" if event.other_id else line
