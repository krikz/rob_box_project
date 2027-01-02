"""Обход: в каком порядке ехать, куда смотреть и что доложить. Без ROS.

Тул ``patrol`` (:mod:`..tools.patrol`) объезжает точки карты и на каждой оглядывается кругом. Про каждый снимок узел зрения отвечает на
три вопроса (``rob_box_perception.room_look``): открыто ли окно, есть ли на полу вода, горит ли свет, - и перечисляет, что где лежит.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Mapping, Sequence, Tuple

YES, NO = "yes", "no"
WINDOW, WATER, LIGHT = "window", "water", "light"

#: Взглядов в круге: камера видит по ширине 70°, шаг 60° - соседние кадры внахлёст, окно на стыке не разрежет.
LOOKS = 6
#: Что сказать о комнате: вопрос → слова «да», «нет» и «ни на одном снимке не видно». Пусто - промолчать.
WORDS: Dict[str, Tuple[str, str, str]] = {
    WINDOW: ("открыто окно", "окна закрыты", "окон не видно"),
    WATER: ("на полу вода", "", ""),
    LIGHT: ("горит свет", "свет выключен", ""),
}
UNSEEN = "не разглядел"
PARTLY = "осмотрел не всё"
NOT_REACHED = "не доехал"
NO_TIME = "не успел"
FLOOR_UNSEEN = "Пол не разглядел: про воду сказать не могу."
#: Точек на карте нет - робот осматривается там, где стоит.
HERE = "здесь"
#: ``DialogOutput.kind``: снимок по id наблюдения - берёт и отправляет бот (``rob_box_telegram.observe_video``).
PHOTO_KIND = "video"


@dataclass
class Room:
    """Одно место обхода."""

    name: str
    #: Что ответило зрение, по взглядам: ``(ответы, id снимка в архиве наблюдений)``.
    looks: List[Tuple[Mapping[str, str], str]] = field(default_factory=list)
    #: Почему робот там не был (:data:`NOT_REACHED`, :data:`NO_TIME`); был - пусто.
    missed: str = ""
    #: Что здесь лежит: ``name``, ``look``, ``place`` и ``photo`` - ``id`` снимка.
    things: List[Mapping[str, str]] = field(default_factory=list)

    def answer(self, question: str) -> str:
        """``yes`` - так хоть на одном снимке; ``no`` - видно, что нет; пусто - не видно нигде."""
        said = {answers.get(question) for answers, _photo in self.looks}
        return next((answer for answer in (YES, NO) if answer in said), "")

    @property
    def alarming(self) -> bool:
        return any(self.answer(question) == YES for question in WORDS)

    def words(self) -> str:
        """«открыто окно, горит свет»; не был или не увидел ничего - так и сказать."""
        if self.missed:
            return self.missed
        if not self.looks:
            return UNSEEN
        said = [words[(YES, NO, "").index(self.answer(question))] for question, words in WORDS.items()]
        return ", ".join(filter(None, [*said, PARTLY if len(self.looks) < LOOKS else ""]))

    def photos(self) -> List[Tuple[str, str]]:
        """Снимки находок: ``(id, подпись)``. Каждая - на первом снимке, где видна; две на одном снимке - одним снимком."""
        found: Dict[str, List[str]] = {}
        for question, words in WORDS.items():
            shown = next((photo for answers, photo in self.looks if photo and answers.get(question) == YES), "")
            if shown:
                found.setdefault(shown, []).append(words[0])
        return [(photo, _phrase(self.name, ", ".join(what))) for photo, what in found.items()]


def _phrase(names: str, words: str) -> str:
    """«Кухня: открыто окно.» - в реестре имена точек со строчной."""
    return f"{names[:1].upper()}{names[1:]}: {words}."


def headings(first: float) -> List[float]:
    """Курсы взглядов по кругу, начиная с того, каким робот приехал."""
    turns = (first + 2.0 * math.pi * look / LOOKS for look in range(LOOKS))
    return [math.atan2(math.sin(turn), math.cos(turn)) for turn in turns]


def route(points: Sequence[Dict[str, Any]], start: Tuple[float, float]) -> List[Dict[str, Any]]:
    """Точки в порядке объезда: каждый раз - ближайшая из оставшихся."""
    left, here, order = list(points), start, []
    while left:
        nearest = min(left, key=lambda point: math.hypot(point["x"] - here[0], point["y"] - here[1]))
        left.remove(nearest)
        order.append(nearest)
        here = (nearest["x"], nearest["y"])
    return order


def report(rooms: Sequence[Room]) -> str:
    """Доклад: сначала места с находками, одинаковые - вместе. «Кухня: открыто окно, горит свет. Спальня, зал: окна закрыты, свет
    выключен.»"""
    alike: Dict[str, List[str]] = {}
    for room in sorted(rooms, key=lambda room: not room.alarming):
        alike.setdefault(room.words(), []).append(room.name)
    return " ".join(_phrase(", ".join(names), words) for words, names in alike.items())


def floor_seen(rooms: Sequence[Room]) -> bool:
    """Видел ли пол хоть где-то: нет - про воду молчать нельзя, это не «воды нет». Нигде не был - говорить не о чем."""
    return any(room.answer(WATER) for room in rooms) or not any(room.looks for room in rooms)
