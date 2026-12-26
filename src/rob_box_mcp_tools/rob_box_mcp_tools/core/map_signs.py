"""Надписи карты в разговоре (#7302): о какой говорит человек.

Надпись робот прочёл когда-то перед собой (``read_text``), слой карты поставил её на место. Человек зовёт её словами с
неё самой — «где было написано про огнетушитель?», «подъедь к табличке «Склад»» — или просто «табличка».

Для тулов карты надпись — такой же предмет, как диван: место называем теми же словами, подъезжаем той же дорогой.
Поэтому здесь она становится записью предмета (:func:`as_items`), а кто она на самом деле, говорит её класс.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Sequence, Set, Tuple

from rob_box_nav_common import map_layer_status

from .. import waypoint_names

#: Класс надписи среди предметов — он же слово, которым робот её называет.
SIGN = "надпись"
#: С такого расстояния табличку читают: по этой точке подъезд знает, с какой стороны к ней подойти, м.
READ_FROM_M = 1.0

#: Как ещё зовут саму надпись: «табличка», «объявление на двери».
_WORDS = (
    "надпись",
    "табличка",
    "вывеска",
    "объявление",
    "плакат",
    "наклейка",
    "этикетка",
    "ценник",
    "листок",
    "записка",
)
#: Слова вопроса, а не надписи: «где написано про …», «с надписью …».
_ASIDE = frozenset(
    "где что про о об с со на во в у к ко до из от и или было была были есть там тут здесь это эта этот эту слово "
    "словом словами текст текстом написано написан написана писали".split()
)


def as_items(layer: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Надписи слоя записями предметов. Слой, писавший тему до надписей, их не слал."""
    return [_item(sign) for sign in layer.get("signs", ())]


def _item(sign: Dict[str, Any]) -> Dict[str, Any]:
    facing = float(sign["facing"])
    reader = {"x": sign["x"] + READ_FROM_M * math.cos(facing), "y": sign["y"] + READ_FROM_M * math.sin(facing)}
    return {
        "item_id": sign["sign_id"],
        "class_name": SIGN,
        "state": map_layer_status.CONFIRMED,
        "x": sign["x"],
        "y": sign["y"],
        "extent_m": sign["width_m"],
        "last_seen": sign["last_read"],
        "seen_from": [{**reader, "yaw": facing + math.pi}],
        "text": sign["text"],
        "portrait": {"nickname": f"«{sign['text']}»", "features": [sign["place"]] if sign["place"] else []},
    }


def named(said: str) -> bool:
    """Назвал ли человек саму надпись: «табличка», «к вывеске», «на объявлении»."""
    return any(_is_sign_word(word) for word in waypoint_names.tokens(said))


def meant(said: str, signs: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Надписи, о которых говорит человек: где больше всего его слов — на ней самой или в том, на чём она.

    Сказал только «таблички» — все. Ни одно слово не подошло — ни одной.
    """
    asked = [word for word in waypoint_names.tokens(said) if not _is_sign_word(word) and word not in _ASIDE]
    if not asked:
        return list(signs) if named(said) else []
    scores = [_score(asked, sign) for sign in signs]
    best = max(scores, default=(0, 0))
    return [sign for sign, score in zip(signs, scores) if score == best] if best > (0, 0) else []


def _score(asked: Sequence[str], sign: Dict[str, Any]) -> Tuple[int, int]:
    """Сколько слов человека на надписи — и сколько в том, на чём она: слово самой надписи важнее."""
    return _heard(asked, sign["text"]), _heard(asked, " ".join(sign["portrait"]["features"]))


def _heard(asked: Sequence[str], text: str) -> int:
    written: Set[str] = set(waypoint_names.tokens(text))
    return sum(any(waypoint_names.same_word(word, other) for other in written) for word in asked)


def _is_sign_word(word: str) -> bool:
    return any(waypoint_names.same_word(word, name) for name in _WORDS)
