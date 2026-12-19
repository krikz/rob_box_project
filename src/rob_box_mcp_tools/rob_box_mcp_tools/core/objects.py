"""За каким предметом ехать (#6074): слово человека → класс детектора, и как далеко предмет без глубины.

Модуль без ROS. Слово владельца 16.12.2026 17:14Z: «не только за мячом, за объектом в общем». Классы - предметы, за
которыми робот умеет ехать (``rob_box_perception.observation_geometry.FOLLOWABLE_CLASSES``): vision-hailo считает им
точку по глубине OAK-D так же, как людям, и тул ``follow_object`` держит её, как ``follow_person`` держит человека.

Слово - в любом падеже («за мячом», «за мишкой»): сопоставление форм то же, что у точек маршрута
(:func:`rob_box_mcp_tools.waypoint_names.resolve`).

Без глубины (стенд HIL, глубина не досчиталась) дальность - по видимому размеру: предмет известного размера
занимает в кадре угол ``размер / дальность``. Размер - типичный, по наибольшей стороне бокса: теннисный мяч 6,7 см (с
него карточка началась), футбольный в 3 раза больше - и робот встанет дальше, чем просили, а не ближе.
"""

from __future__ import annotations

import math
from typing import Dict, NamedTuple, Optional, Tuple

from .. import waypoint_names
from . import approach as ap


class FollowObject(NamedTuple):
    """Предмет: класс детектора, как его зовут (первое имя - для фраз), наибольший размер, м, и первое имя в
    творительном («еду за мячом») и винительном («потерял мяч») падежах - для фраз ядра."""

    class_name: str
    names: Tuple[str, ...]
    size_m: float
    instrumental: str
    accusative: str


#: Предметы слежения: класс COCO → имена по-русски и типичный размер (наибольшая сторона), м. Те же классы и в том же
#: порядке, что ``FOLLOWABLE_CLASSES`` детектора (сверяет tests/unit/perception/test_followable_classes_6074.py).
OBJECTS: Dict[str, FollowObject] = {
    item.class_name: item
    for item in (
        FollowObject("sports ball", ("мяч", "мячик"), 0.067, "мячом", "мяч"),
        FollowObject("teddy bear", ("мишка", "игрушка", "плюшевый мишка"), 0.35, "мишкой", "мишку"),
        FollowObject("bottle", ("бутылка",), 0.25, "бутылкой", "бутылку"),
        FollowObject("cup", ("кружка", "чашка", "стакан"), 0.10, "кружкой", "кружку"),
        FollowObject("backpack", ("рюкзак",), 0.45, "рюкзаком", "рюкзак"),
        FollowObject("handbag", ("сумка", "сумочка"), 0.30, "сумкой", "сумку"),
        FollowObject("suitcase", ("чемодан",), 0.60, "чемоданом", "чемодан"),
        FollowObject("umbrella", ("зонт", "зонтик"), 0.90, "зонтом", "зонт"),
        FollowObject("cell phone", ("телефон", "смартфон"), 0.15, "телефоном", "телефон"),
        FollowObject("book", ("книга", "книжка"), 0.24, "книгой", "книгу"),
        FollowObject("frisbee", ("фрисби", "тарелка"), 0.25, "фрисби", "фрисби"),
        FollowObject("kite", ("воздушный змей", "змей"), 1.0, "воздушным змеем", "воздушного змея"),
        FollowObject("tennis racket", ("ракетка",), 0.68, "ракеткой", "ракетку"),
        FollowObject("skateboard", ("скейт", "скейтборд"), 0.80, "скейтом", "скейт"),
        FollowObject("dog", ("собака", "пёс", "щенок"), 0.60, "собакой", "собаку"),
        FollowObject("cat", ("кошка", "кот", "котик"), 0.45, "кошкой", "кошку"),
    )
}


def known_words() -> Tuple[str, ...]:
    """Первые имена всех предметов - для подсказки «за чем могу ехать»."""
    return tuple(item.names[0] for item in OBJECTS.values())


#: Слова перед предметом, которые предметом не являются: «за мячом», «следом за собакой».
LEAD_WORDS = frozenset({"за", "следом", "к", "ко", "до", "этим", "этой", "этот", "эту", "тем", "той"})


def object_for(said: str) -> Optional[FollowObject]:
    """Предмет по слову человека в любом падеже («за мячом» - мяч); не узнан или подходят два - ``None``."""
    words = list(waypoint_names.tokens(said or ""))
    while words and words[0] in LEAD_WORDS:
        words.pop(0)
    by_name = {name: item for item in OBJECTS.values() for name in item.names}
    match = waypoint_names.resolve(" ".join(words), by_name)
    return by_name.get(match.name) if match.name is not None else None


def distance_by_size(sighting: ap.Sighting, camera: ap.Intrinsics, size_m: float) -> Optional[float]:
    """Дальность до предмета по видимому размеру: наибольшая угловая сторона бокса против ``size_m``, м.

    Бокс меньше пикселя или камеры нет - ``None``.
    """
    cam = camera.scaled(*sighting.image)
    _cx, _cy, width, height = sighting.bbox
    angle = max(width / cam.fx, height / cam.fy)
    if angle <= 1.0 / max(cam.fx, cam.fy):
        return None
    return size_m / (2.0 * math.tan(angle / 2.0))
