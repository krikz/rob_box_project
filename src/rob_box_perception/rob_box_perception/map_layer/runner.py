"""Слой карты за работой: сигналы ноды → ворота → слой → файл и тема ``/map_layer/items`` (ADR-0169 §2, #4369).

Без ROS: время, кадры, сетку и активную карту приносит нода. Поэтому вся дорога от кадра до файла проверяется записью
мастерской (``test_runner_4369.py``). Формат темы — ``rob_box_nav_common.map_layer_status``.

Приметы и кличка (ADR-0169 §3): тема говорит, о каких Предметах пора спросить, Vision Pi спрашивает облачную модель,
ответ приходит в ``on_portrait`` и ждёт в воротах, пока подтвердится поза того кадра. Снимок из ответа ложится рядом
со слоем (``photos``): по нему Предмет показывают человеку — ``photo``. Называет Предмет человек сам — ``rename``.

Надписи (#7302): прочитанное с кадра приходит в ``on_reading`` и ждёт у тех же ворот (``signs``).
"""

from __future__ import annotations

import math
import sqlite3
from collections import deque
from dataclasses import asdict
from pathlib import Path
from typing import Callable, Deque, List, NamedTuple, Optional, Sequence, Tuple, Union

from rob_box_nav_common import localization_guard_status, map_layer_status
from rob_box_nav_common.map_item_words import item_word
from rob_box_nav_common.rtabmap_stats import MapUpdate, Planar
from rob_box_perception import camera_frame, people_names_topic
from rob_box_perception.active_map import MapId, map_name_for
from rob_box_perception.map_layer import photos, pointing, portraits, signs, store
from rob_box_perception.map_layer.gate import LayerFeed, LocalizationGate
from rob_box_perception.map_layer.layer import MapLayer
from rob_box_perception.map_layer.model import (
    CANDIDATE,
    CONFIRMED,
    GONE,
    MERGED,
    NAMED,
    RETURNED,
    STALE,
    SUSPICION,
    TRUSTED,
    UNNAMED,
    LayerEvent,
    MapFrame,
    MapItem,
    Pose,
)
from rob_box_perception.map_layer.params import ViewParams
from rob_box_perception.map_layer.visibility import GridView, map_frame
from rob_box_perception.map_layer.walls import Wall, find_walls
from rob_box_perception.rtabmap_mode import LOCALIZATION, UNKNOWN

#: Столько без кадра с известным местом камеры — слой не копит, с.
_NO_CAMERA_SEC = 5.0
#: Штамп кадра отстоит от часов ноды не больше, с. Иначе он не отсюда: на стенде HIL боевая нода слышит и кадры
#: симулятора, а снятое в симуляторе не должно попасть в карту мастерской.
_MAX_FRAME_LAG_SEC = 2.0
#: Место и счётчики Предметов уточняет каждый кадр: если больше ничего не случилось, публикуем и пишем не чаще, с.
_REFINED_SEC = 60.0
#: «Этот диван» — тот, что в кадрах за столько, с. Одного кадра мало: детектор пропускает предмет до 1,2 с подряд.
_JUST_SEEN_SEC = 3.0
#: И помним их столько: детектор на роботе отдаёт 2 кадра/с, запись мастерской — 5.
_SEEN_FRAMES = 15

_EVENT_WORDS = {
    CONFIRMED: "новый предмет",
    STALE: "предмет не нашёлся на месте",
    GONE: "предмет пропал",
    RETURNED: "предмет снова на месте",
    MERGED: "два предмета оказались одним",
    SUSPICION: "похоже, неверна поза робота",
    TRUSTED: "позе робота снова верим",
    NAMED: "кличка",
    UNNAMED: "пока не описан",
}


class _Status(NamedTuple):
    """Чем занят слой: какая карта, копит ли он и что ему мешает."""

    map: str
    collecting: bool
    why: str = ""


class _Shown(NamedTuple):
    """Последнее сообщение темы."""

    status: Optional[_Status] = None
    items: Tuple[MapItem, ...] = ()
    #: О ком просим спросить облачную модель.
    wanted: Tuple[str, ...] = ()
    walls: Tuple[Wall, ...] = ()
    signs: Tuple[signs.Sign, ...] = ()


class Renamed(NamedTuple):
    """Чем кончилось переименование — поля ответа ``RenameMapItem.srv``."""

    ok: bool
    #: Готовая фраза человеку.
    message: str
    item_id: str = ""
    class_name: str = ""
    nickname: str = ""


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
        self._signs = signs.SignDesk(self._feed, log)
        #: Снимки Предметов этой карты.
        self._album = photos.Album(None, log)
        self._grid: Optional[GridView] = None
        #: Стены карты и сетка, на которой их искали.
        self._walls: Tuple[Wall, ...] = ()
        self._walls_grid: Optional[GridView] = None
        self._mode = UNKNOWN
        self._map: Optional[MapId] = None
        self._map_trouble = ""
        self._frame_at = -math.inf
        self._frame_trouble = ""
        self._camera_at = -math.inf
        #: Последние кадры, свежие первыми: по ним узнаём, что перед камерой.
        self._seen: Deque[MapFrame] = deque(maxlen=_SEEN_FRAMES)
        #: Имена и клички знакомых: Предмету такую не даём.
        self._people: Tuple[str, ...] = ()
        self._shown = _Shown()
        self._shown_at = -math.inf
        self._saved = store.Stored()

    def on_mode(self, mode: str, now: float) -> None:
        """Режим узла rtabmap — слово из ``rtabmap_mode``."""
        self._mode = mode
        self._gate.on_mode(mode, now)

    def on_guard(self, text: str, now: float) -> None:
        """Сообщение сторожа локализации."""
        status = localization_guard_status.parse(text)
        self._gate.on_guard(status is not None and status["state"] == localization_guard_status.STATE_ALIVE, now)

    def on_update(self, update: MapUpdate, now: float) -> None:
        """Обновление узла карты (``/rtabmap/info``) по скану, снятому в ``now``."""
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
            seen = map_frame(frame, self._view)
            self._seen.appendleft(seen)
            self._signs.on_frame(seen)
            self._feed.put(seen, now)

    def on_portrait(self, text: str) -> None:
        """Сообщение ``/map_layer/portraits``: что модель сказала о Предмете."""
        answer = portraits.parse(text)
        if answer is None:
            self._log("warning", "ответ модели о предмете чужого формата")
        else:
            self._feed.put_answer(answer)

    def on_reading(self, text: str) -> None:
        """Сообщение ``/perception/read/result``: что робот прочёл перед собой."""
        self._signs.on_reading(text)

    def on_people(self, text: str) -> None:
        """Сообщение ``/perception/people/names``."""
        self._people = people_names_topic.parse(text)

    def rename(self, item_id: str, class_name: str, nickname: str, now: float) -> Renamed:
        """Человек назвал Предмет. ``item_id`` пуст — тот, что перед камерой; ``class_name`` — какой, если сказал."""
        if not item_id:
            item_id, trouble = self._in_front(class_name, now)
            if trouble:
                return Renamed(False, trouble)
        event, problem = self._layer.rename(item_id, nickname, self._people)
        if event is None:
            return Renamed(False, f"Не переименовал: {problem}")
        self._log("info", _event_line(event))
        self._show([event], now)
        return _named(event.item)

    def photo(self, item_id: str) -> photos.Photo:
        """Каким робот увидел Предмет вблизи, когда описывал его."""
        return self._album.show(next((item for item in self._items() if item.item_id == item_id), None))

    def tick(self, now: float) -> None:
        """Проверить карту, отдать слою дождавшиеся кадры и ответы модели и показать, что вышло."""
        self._follow_map(now)
        self._follow_grid()
        events = self._feed.feed(self._layer, self._grid, now)
        events.extend(self._take_answers(now))
        for event in events:
            self._log("info", _event_line(event))
            if event.kind == MERGED:
                self._album.merge(event.item.item_id, event.other_id)
        # Пока позе робота не верим, прочитанное ждёт: место у него было бы чужое.
        self._show(events if self._layer.suspected else [*events, *self._signs.take()], now)

    def stop(self) -> None:
        """Нода останавливается: дописать слой."""
        self._save()

    def _take_answers(self, now: float) -> List[LayerEvent]:
        """Ответы модели — слою. Пока позе робота не верим, ждут: на снимке мог быть не тот предмет."""
        events: List[LayerEvent] = []
        for answer in () if self._layer.suspected else self._feed.answers():
            event = self._layer.answered(answer, self._people, now)
            if event is None:
                self._log("info", f"ответ модели о {answer.item_id[:8]} не пригодился: предмет пропал или уже описан")
            else:
                events.append(event)
                if answer.photo and not answer.trouble:
                    self._album.save(answer.item_id, answer.photo)
        return events

    def _in_front(self, class_name: str, now: float) -> Tuple[str, str]:
        """Id Предмета перед камерой и пусто — либо пусто и почему его не назвать."""
        status = self._status(now)
        doubt = "" if status.collecting else status.why
        if not doubt and self._layer.suspected:
            doubt = "мебель не на своих местах — похоже, ошибаюсь, где стою"
        if doubt:
            return "", f"Какой предмет передо мной, не скажу: {doubt}"
        frames = [frame for frame in self._seen if now - frame.stamp <= _JUST_SEEN_SEC]
        item, trouble = pointing.item_in_front(frames, self._layer.items(), class_name, self._layer.params)
        return "" if item is None else item.item_id, trouble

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
        self._walls = ()
        path = self._file()
        self._saved = store.load(path, self._log) if path is not None else store.Stored()
        self._layer = MapLayer(items=self._saved.items)
        self._signs.use(self._saved.signs)
        self._album = photos.Album(path, self._log)
        self._gate.on_map(str(path or ""), now)

    def _follow_grid(self) -> None:
        """Новая сетка — новые стены. Пока карту снимают, сетка меняется всё время: ждём готовой."""
        ready = self._mode == LOCALIZATION and not self._map_trouble and self._grid is not None
        if not ready or self._grid is self._walls_grid:
            return
        self._walls_grid = self._grid
        self._walls = find_walls(self._grid)
        length_m = sum(wall.length_m for wall in self._walls)
        self._log("info", f"стен на карте: {len(self._walls)}, всего {length_m:.0f} м")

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

    def _show(self, events: Sequence[Union[LayerEvent, signs.SignEvent]], now: float) -> None:
        """Опубликовать и записать слой: перемены — сразу, уточнённые места — раз в минуту."""
        status = self._status(now)
        if status != self._shown.status:
            self._log("info", _status_line(status))
        written = self._signs.shown(self._layer.suspected)
        news = events or (status, self._walls, written) != (self._shown.status, self._shown.walls, self._shown.signs)
        if not news and now < self._shown_at + _REFINED_SEC:
            return
        self._shown_at = now
        wanted = self._layer.wanted(now) if status.collecting else ()
        shown = _Shown(status, self._items(), wanted, self._walls, written)
        if shown != self._shown:
            self._shown = shown
            items, walls = map(asdict, shown.items), (wall._asdict() for wall in shown.walls)
            self._publish(map_layer_status.payload(now, *status, items, shown.wanted, walls, map(asdict, shown.signs)))
        self._save()

    def _save(self) -> None:
        """Записать слой, если он не тот, что в файле. Не вышло — следующая попытка через минуту."""
        path, layer = self._file(), store.Stored(self._items(), self._signs.signs())
        if path is None or layer == self._saved:
            return
        try:
            store.save(path, *layer)
        except OSError as error:
            self._log("error", f"слой карты не записан: {error}")
        else:
            self._saved = layer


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


def _named(item: MapItem) -> Renamed:
    """«Теперь диван — Барсик, раньше — Рыжик»."""
    portrait = item.portrait
    message = f"Теперь {item_word(item.class_name)} — {portrait.nickname}"
    if portrait.former:
        message = f"{message}, раньше — {portrait.former[-1]}"
    return Renamed(True, message, item.item_id, item.class_name, portrait.nickname)


def _status_line(status: _Status) -> str:
    line = f"карта {status.map or 'неизвестна'}: {'коплю предметы' if status.collecting else 'предметы не коплю'}"
    return f"{line}, {status.why}" if status.why else line


def _event_line(event: LayerEvent) -> str:
    words = _EVENT_WORDS[event.kind]
    if event.item is None:
        return f"{words}: {event.detail}"
    item = event.item
    line = f"{words}: {item.class_name} {item.item_id[:8]} в ({item.x:.2f}, {item.y:.2f}), ширина {item.extent_m:.2f} м"
    if event.other_id:
        line = f"{line}; второй был {event.other_id[:8]}"
    return f"{line}; {event.detail}" if event.detail else line
