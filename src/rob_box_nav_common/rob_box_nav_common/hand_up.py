"""Рука выше головы: поза по кадрам → кто зовёт робота (#7602).

Мера - от плеч до глаз: у глаз кисть на единице, у макушки - на полутора. Лицо должно быть видно: спиной к роботу человек тянется к полке,
а не зовёт. Лежит - тоже не зовёт. Одному кадру не верим: руку держат почти секунду.

Машут чаще у лица и коротко; пять кадров в секунду этого не разберут, и такого знака здесь нет. У взрослого рука над головой видна
камере метров с двух: ближе она выше кадра.

Кто поднял, говорит тема :data:`TOPIC` - ``std_msgs/String``, JSON ``{"place": 0.31}``. Издатель - ``mcp_server``, пока такого знака ждёт дело
на потом; слушает диалог (ADR-0182).

Проверено на снимках COCO и роликах HMDB51 - ``docs/research/2027-01-01-hand-up.md``. Ни ROS, ни процессов.
"""

from __future__ import annotations

import json
import math
from typing import Any, Iterable, List, NamedTuple, Optional, Sequence, Tuple

from .people_pose import Person, PoseFrame

TOPIC = "/perception/hand_up"

#: Сустав видно, если модель уверена в нём хотя бы настолько; у лица - строже: угаданное лицо у спины бывает и на 0.4.
SEEN, FACE_SEEN = 0.35, 0.5
#: Кисть выше макушки, в мерах «плечи - глаза».
ABOVE = 1.5
#: Спина наклонена от вертикали не больше, градусы: лежащему рука над головой ничего не стоит.
LEAN = 45.0
#: Столько держат руку, с, и сколько кадра может не быть.
HOLD_S, GAP_S = 0.8, 0.5
#: Тот же человек: за кадр он сдвигается не дальше такой доли своего роста.
STEP = 0.6

_FACE = ("nose", "left_eye", "right_eye", "left_ear", "right_ear")


class _Held(NamedTuple):
    """Чья рука поднята, с какой секунды и когда её видели последний раз."""

    person: Person
    since: float
    seen: float


class HandWatch:
    """Кадр за кадром: кто держит руку выше головы."""

    def __init__(self) -> None:
        self._held: List[_Held] = []

    def see(self, frame: PoseFrame) -> Optional[Person]:
        """Тот, кто держит руку уже :data:`HOLD_S`; таких несколько - ближний. Никто - ``None``."""
        now = frame.stamp
        kept = [one for one in self._held if 0 <= now - one.seen <= GAP_S]
        raised = [self._again(person, now, kept) for person in frame.people if is_up(frame, person)]
        unseen = [one for one in kept if all(one.since != other.since or not _same(one.person, other.person) for other in raised)]
        self._held = [*raised, *unseen]
        long_enough = [one.person for one in raised if now - one.since >= HOLD_S]
        return max(long_enough, key=_tall, default=None)

    @staticmethod
    def _again(person: Person, now: float, kept: List[_Held]) -> _Held:
        """Та же рука, что и кадр назад, - или новая."""
        before = min((one for one in kept if _same(one.person, person)), key=lambda one: one.since, default=None)
        return _Held(person, now if before is None else before.since, now)


def is_up(frame: PoseFrame, person: Person) -> bool:
    """Держит ли человек в этом кадре руку выше головы."""
    face, shoulders = _height(frame, person, _FACE, FACE_SEEN), _height(frame, person, _sides("shoulder"))
    hands = [height for height in (_height(frame, person, (wrist,)) for wrist in _sides("wrist")) if height is not None]
    if face is None or shoulders is None or face <= shoulders or not hands:
        return False
    return max(hands) - shoulders >= ABOVE * (face - shoulders) and _stands(person)


def place(frame: PoseFrame, person: Person) -> float:
    """Где человек в кадре: -1 - левый край, 1 - правый."""
    left, _, right, _ = person.box
    return max(-1.0, min(1.0, (left + right) / frame.width - 1.0))


def payload(where: float) -> str:
    """Сообщение темы: где в кадре тот, кто поднял руку."""
    return json.dumps({"place": round(where, 2)})


def parse(text: Any) -> Optional[float]:
    """Где он, из сообщения темы; не разобралось - ``None``."""
    try:
        return float(json.loads(text)["place"])
    except (KeyError, TypeError, ValueError):
        return None


def _height(frame: PoseFrame, person: Person, joints: Sequence[str], least: float = SEEN) -> Optional[float]:
    """Насколько эти суставы выше камеры, в среднем; ни одного не видно - ``None``."""
    return None if frame.camera is None else _mean(frame.camera.rise(x, y) for x, y, sure in map(person.joint, joints) if sure >= least)


def _stands(person: Person) -> bool:
    """Спина стоймя - или таза не видно: сидит за столом."""
    shoulder, hip = ([point for point in map(person.joint, _sides(joint)) if point[2] >= SEEN] for joint in ("shoulder", "hip"))
    if not hip:
        return True
    aside, up = (_mean(point[axis] for point in hip) - _mean(point[axis] for point in shoulder) for axis in (0, 1))
    return up > 0 and abs(aside) <= up * math.tan(math.radians(LEAN))


def _mean(values: Iterable[float]) -> Optional[float]:
    known = list(values)
    return sum(known) / len(known) if known else None


def _sides(joint: str) -> Tuple[str, str]:
    return f"left_{joint}", f"right_{joint}"


def _tall(person: Person) -> float:
    return person.box[3] - person.box[1]


def _same(one: Person, other: Person) -> bool:
    """Рядом с прежним местом."""
    middles = [((box[0] + box[2]) / 2, (box[1] + box[3]) / 2) for box in (one.box, other.box)]
    return math.dist(*middles) <= STEP * _tall(one)


__all__ = ["HandWatch", "TOPIC", "is_up", "parse", "payload", "place"]
