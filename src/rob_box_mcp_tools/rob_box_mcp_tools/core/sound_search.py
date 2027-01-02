"""Найти источник звука, отъезжая и прислушиваясь (#7608): что ищем, где слушать дальше и что сказать. Без ROS.

Точку по остановкам считает :mod:`.sound_place` на плане :mod:`.sound_floor`; водит робота тул ``find_sound``.
"""

from __future__ import annotations

import math
from typing import Any, Dict, Iterable, Iterator, List, Set, Tuple

import numpy as np

from rob_box_nav_common import map_layer_status
from rob_box_nav_common.heard_status import HeardStatus
from rob_box_nav_common.sound_words import WORDS

from . import board_turn, map_items, sound_place
from .find_person import nearest_waypoint
from .map_item_approach import Vec2
from .sound_floor import Floor

#: Остановки ближе этого друг к другу слышат одно и то же, м.
APART_M = 1.0
STOPS = 8
#: Кружок шире первого - не нашёл; шире второго - и комнату назвать нельзя, м.
ROUGHLY_M, ROOM_M = 1.5, 4.0
#: До источника не дальше - робот у него: подъезд к предмету карты кончается здесь, м.
NEAR_M = 1.6
#: Мебель ближе этого к источнику - «рядом», точка карты - «у точки», м.
BESIDE_M, AT_M = 1.0, 3.0
#: Самый вероятный угол не выше среднего во столько раз - круг ровный: не слышно ничего.
PEAK = 3.0
#: Где на роботе микрофоны (``mic_array_xyz`` в URDF), м.
MICROPHONES = (-0.1707, 0.05)
#: Звуки, которые ухо путает между собой: стиралка пищит то датчиком дыма, то телефоном. Редкий писк - тоже писк.
ALIKE = (
    {"alarm", "chirp", "siren", "doorbell", "phone"},
    {"knock", "clap", "firework", "glass"},
    {"cry", "scream", "meow", "bark"},
    {"snore", "cough"},
)


class Wanted:
    """Что ищем. Имя звука назвал человек или узнало ухо; имени нет - ищем то, что слышно с одной стороны."""

    def __init__(self, asked: str) -> None:
        #: Каким словом об этом сказать.
        self.word = asked or "звук"
        self._said = bool(asked)
        self._names = _alike(name for name, word in WORDS.items() if word == asked)
        #: Узнавало ли его ухо по имени.
        self._known = False

    def is_in(self, heard: HeardStatus) -> bool:
        """Это он: слышно с одной стороны, и имя то."""
        return board_turn.side(heard.angles) is not None and (not self._names or bool(self._names & set(heard.sounds)))

    def may_be_in(self, heard: HeardStatus) -> bool:
        """Может, и он: с какой-то стороны слышно, а по имени не узнано ничего."""
        return max(heard.angles) * len(heard.angles) >= PEAK and (not self._names or not heard.sounds)

    def learn(self, heard: HeardStatus) -> None:
        """С этой остановки слышно его. Не сказали, что искать, - ищем то, что услышали первым. Ни разу не узнало по имени за всё
        время остановки - не узнает и дальше: имени больше не ждём."""
        if not self._said and not self._names and heard.sounds:
            self._names = _alike(heard.sounds)
            self.word = ", ".join(WORDS.get(name, name) for name in heard.sounds)
        self._known = self._known or bool(self._names & set(heard.sounds))
        if not self._known:
            self._names = set()


def _alike(names: Iterable[str]) -> Set[str]:
    """Эти звуки и те, с которыми ухо их путает."""
    return set().union(*(next((kin for kin in ALIKE if name in kin), {name}) for name in names))


class Search:
    """Ход поиска: что услышал с каждой остановки и куда отъехать ещё."""

    def __init__(self, floor: Floor, here: Vec2) -> None:
        self._spots = floor.spots
        self._finder = sound_place.SoundPlace(floor)
        #: Где уже был и куда уже посылали.
        self._tried = [here]

    @property
    def stops(self) -> int:
        return len(self._finder.stops)

    def hear(self, x: float, y: float, theta: float, heard: HeardStatus, turn: board_turn.Turn) -> sound_place.Place:
        """Ещё одна остановка: робот стоял в ``(x, y)`` курсом ``theta`` и услышал ``heard``. Где источник теперь."""
        forward, left = MICROPHONES
        angles = np.asarray(heard.angles)
        if turn.mirrored:
            angles = np.roll(angles[::-1], 1)
        mic_x = x + math.cos(theta) * forward - math.sin(theta) * left
        mic_y = y + math.sin(theta) * forward + math.cos(theta) * left
        self._finder.add(sound_place.Stop(mic_x, mic_y, theta + turn.yaw, angles))
        return self._finder.place()

    def place(self) -> sound_place.Place:
        """Где источник."""
        return self._finder.place()

    def ahead(self, here: Vec2) -> Iterator[Vec2]:
        """Куда отъехать, лучшее первым. Рядом с местом, где был или куда не проехать, других не предлагает."""
        for number in self._finder.next_stops(here, self._spots):
            spot = self._spots[number]
            if all(math.dist(spot, tried) >= APART_M for tried in self._tried):
                self._tried.append(spot)
                yield spot

    def as_item(self, place: sound_place.Place) -> Dict[str, Any]:
        """Источник записью предмета карты: к ней умеет подъезжать ``map_item_approach``. Видели его - откуда слышали."""
        seen_from = [{"x": stop.x, "y": stop.y} for stop in self._finder.stops]
        return {"x": place.x, "y": place.y, "extent_m": 0.2, "seen_from": seen_from}


def where_words(at: Vec2, items: Iterable[Dict[str, Any]], points: Iterable[Dict[str, Any]]) -> str:
    """«рядом холодильник, у точки «кухня»»; ничего знакомого поблизости - пусто."""
    beside: List[Tuple[float, str]] = sorted(
        (math.dist(at, (item["x"], item["y"])), map_items.name_of(item))
        for item in items
        if item["state"] != map_layer_status.GONE
    )
    mark, _ = nearest_waypoint(at, points, AT_M)
    near = f"рядом {beside[0][1]}" if beside and beside[0][0] <= BESIDE_M else ""
    return ", ".join(filter(None, (near, f"у точки «{mark}»" if mark else "")))


def beside(place: sound_place.Place, here: Vec2) -> bool:
    """У самого ли источника робот."""
    return math.dist(here, (place.x, place.y)) <= NEAR_M


def converged(place: sound_place.Place) -> bool:
    """Сошлось ли на одном месте: можно ехать к нему."""
    return place.stops > 1 and place.radius_m <= ROUGHLY_M


def told(what: str, where: str, place: sound_place.Place, came: bool) -> str:
    """«Нашёл: писк - рядом холодильник, у точки «кухня»». Не сошлось - хотя бы где примерно: там и за закрытую дверь не заехать."""
    if not converged(place):
        rough = where if place.stops > 1 and place.radius_m <= ROOM_M else ""
        return f"Слышу {what} где-то {rough}, точнее не разобрал" if rough else f"Слышу {what}, а откуда - не разобрал"
    said = f"{'Нашёл' if place.found else 'Похоже, где-то здесь'}: {what}" + (f" - {where}" if where else "")
    return said if came else f"{said}. Ближе не подъехать"
