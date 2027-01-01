"""Что слышно вокруг - словами: «вода, сзади слева, негромко» (#7608). Без ROS.

Имена, угол и громкость приносит ухо (``rob_box_nav_common.heard_status``), сторону робота - поворот платы (:mod:`.board_turn`): пока он
не узнан, сторону робот не называет.
"""

from __future__ import annotations

from typing import Any, Dict, Optional, Tuple

from rob_box_nav_common.heard_status import HeardStatus
from rob_box_nav_common.sound_words import WORDS

from .board_turn import Turn, side
from .map_items import side_word

#: Громкость - словами. Громкость уха - от полной шкалы микрофона; по его паспорту до настоящих дБА не хватает 123.
ZERO_DBA = 123.0
LOUDNESS: Tuple[Tuple[float, str], ...] = ((35.0, "очень тихо"), (45.0, "тихо"), (55.0, "негромко"), (70.0, "громко"))
VERY_LOUD = "очень громко"
SILENCE = "Тихо, ничего не слышу"
#: Ухо ещё не узнало шума самого робота: он и слышен.
NOT_USED_TO_ITSELF = "Ничего не разобрал: к собственному шуму я ещё не привык"


def told(status: HeardStatus, turn: Optional[Turn]) -> Tuple[str, Dict[str, Any]]:
    """Фраза и данные тула."""
    level = status.level_dba + ZERO_DBA
    loud = next((word for limit, word in LOUDNESS if level < limit), VERY_LOUD)
    names = [WORDS.get(name, name) for name in status.sounds]
    at = side(status.angles)
    where = side_word(turn.on_robot(at)) if turn is not None and at is not None else ""
    data = {"sounds": names, "side": where, "loudness": loud, "one_side": at is not None}
    if not names and at is None:
        if level < LOUDNESS[1][0]:
            return SILENCE, data
        return (f"Шумно со всех сторон, {loud}; что это, не узнал" if status.own_known else NOT_USED_TO_ITSELF), data
    what = ", ".join(names) or "что-то, а что - не узнал"
    return f"Слышу: {', '.join(filter(None, (what, where, loud)))}", data
