"""Вид людей на шине (#7610): тема, формат, разбор.

Издаёт узел детектора на Vision Pi (``rob_box_perception.person_look_stage``) на каждый свой кадр, пока тему слушают;
людей нет - список пуст. Читает «иди за мной» на Sound Pi (``rob_box_mcp_tools.tools.follow``): по виду робот отличает
того, за кем едет, от чужих. Сообщение - ``std_msgs/String`` с JSON::

    {"v": 1, "stamp": 1797957123.520113, "people": [{"box": [640.0, 352.5, 210.0, 640.0], "look": "fwMA…"}]}

``stamp`` и ``box`` - те же, что у наблюдения этого человека в ``/perception/observations``: когда снят кадр, с, и рамка
в пикселях, середина и размер. ``look`` - вид: числа сети, вместе уменьшенные до целых от -127 до 127, в base64;
важно только направление этого вектора. Кого видно плохо, того в списке нет.

Это одежда, а не лицо, и робот нигде её не записывает: помнит, пока едет за человеком.
"""

from __future__ import annotations

import json
import math
from array import array
from base64 import b64decode, b64encode
from typing import Any, Iterable, NamedTuple, Optional, Sequence, Tuple

TOPIC = "/perception/people_looks"
VERSION = 1
_LARGEST = 127

Box = Tuple[float, float, float, float]


class PersonLook(NamedTuple):
    """Человек в кадре: рамка и вид."""

    box: Box
    look: Sequence[float]


class PeopleLooks(NamedTuple):
    """Все, кого видно в одном кадре."""

    stamp: float
    people: Tuple[PersonLook, ...] = ()


def payload(stamp: float, people: Iterable[PersonLook]) -> str:
    """Текст сообщения темы. Не число - ``ValueError``."""
    body = {
        "v": VERSION,
        "stamp": round(stamp, 6),
        "people": [{"box": [round(float(side), 2) for side in box], "look": _packed(look)} for box, look in people],
    }
    return json.dumps(body, allow_nan=False)


def parse(text: Any) -> Optional[PeopleLooks]:
    """Вид людей из сообщения темы. Не JSON, чужая версия или не те поля - ``None``."""
    try:
        body = json.loads(text)
        if body["v"] != VERSION:
            return None
        return PeopleLooks(float(body["stamp"]), tuple(_person(**one) for one in body["people"]))
    except (KeyError, TypeError, ValueError):
        return None


def _packed(look: Sequence[float]) -> str:
    numbers = [float(value) for value in look]
    largest = max(map(abs, numbers), default=0.0)
    if not math.isfinite(sum(numbers)) or largest == 0.0:
        raise ValueError("вид - не числа или одни нули")
    return b64encode(array("b", [round(value * _LARGEST / largest) for value in numbers]).tobytes()).decode("ascii")


def _person(box: Sequence[float], look: str) -> PersonLook:
    cx, cy, width, height = map(float, box)
    return PersonLook((cx, cy, width, height), tuple(array("b", b64decode(look, validate=True))))
