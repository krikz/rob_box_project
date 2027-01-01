"""Что слышно вокруг - словами: «вода, сзади слева, негромко» (#7608). Без ROS.

Имена, угол и громкость приносит ухо (``rob_box_nav_common.heard_status``), сторону робота - поворот платы (:mod:`.board_turn`): пока он
не узнан, сторону робот не называет.

Мерка громкости - сам робот: лидар и вентиляторы у его микрофонов шумят, как негромкий разговор рядом. Громче него самого ничего нет - тихо. До
02.01.2027 считали по паспорту микрофона, и в ночной мастерской выходило «шумно со всех сторон, громко».
"""

from __future__ import annotations

from typing import Any, Dict, Optional, Tuple

from rob_box_nav_common.heard_status import HeardStatus
from rob_box_nav_common.sound_words import WORDS

from .board_turn import Turn, side
from .map_items import side_word

#: Насколько громче самого робота, дБ, - словами.
LOUDNESS: Tuple[Tuple[float, str], ...] = ((0.0, "тихо"), (10.0, "негромко"), (25.0, "громко"))
VERY_LOUD = "очень громко"
SILENCE = "Тихо, ничего не слышу"
#: Ухо ещё не узнало шума самого робота: он и слышен.
NOT_USED_TO_ITSELF = "Ничего не разобрал: к собственному шуму я ещё не привык"


def told(status: HeardStatus, turn: Optional[Turn]) -> Tuple[str, Dict[str, Any]]:
    """Фраза и данные тула."""
    above = None if status.own_dba is None else status.level_dba - status.own_dba
    loud = "" if above is None else next((word for limit, word in LOUDNESS if above < limit), VERY_LOUD)
    names = [WORDS.get(name, name) for name in status.sounds]
    at = None if above is None else side(status.angles)  # себя не узнал - показал бы на собственный лидар
    where = side_word(turn.on_robot(at)) if turn is not None and at is not None else ""
    data = {"sounds": names, "side": where, "loudness": loud, "one_side": at is not None}
    if not names and at is None:
        if above is None:
            return NOT_USED_TO_ITSELF, data
        return (SILENCE if above < 0.0 else f"Шумно со всех сторон, {loud}; что это, не узнал"), data
    what = ", ".join(names) or "что-то, а что - не узнал"
    return f"Слышу: {', '.join(filter(None, (what, where, loud)))}", data
