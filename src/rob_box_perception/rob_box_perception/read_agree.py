"""read_agree.py - согласие двух чтений (#7302): человеку - только то, что модель прочла оба раза.

Мелкую, обрезанную или заслонённую надпись визуальная модель не пропускает, а додумывает, и каждый раз по-новому: на
кадрах этажа 27.12.2026 обрезанный плакат «Физика твёрдого тела» был то «Экология тёплого таза», то «Семинар по А».
Настоящая надпись от чтения к чтению не меняется. Поэтому кадр читают дважды и сверяют буквы: подтвердилось мало -
надписи нет, спорная буква - «?». На рисованных табличках неверных без «?» осталось 2 % вместо 8 % у одного чтения, а
верных - столько же.
"""

from __future__ import annotations

import re
from difflib import SequenceMatcher
from typing import Any, Dict, List, Optional, Sequence, Set

#: Буква, которую не разобрать.
UNREAD = "?"
#: Надпись остаётся, если второе чтение подтвердило такую долю её букв.
SURE_SHARE = 0.6
#: Рамки двух чтений - об одном месте, если сходятся, раздвинутые на столько долей кадра.
NEAR = 0.03
#: Короче этого засчитываем и одиночную совпавшую букву; в длинной надписи одиночные совпадают и случайно.
SHORT_LETTERS = 8
#: Латинская буква, которую на табличке не отличить от русской: «6PK1230» и «6РК1230» - одно и то же.
_SIMILAR = str.maketrans("abekmhopctyxё", "авекмнорстухе")


def agreed(first: Sequence[Dict[str, Any]], second: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Надписи первого чтения ``{"text", "place", "box"}``, подтверждённые вторым; порядок прежний."""
    checked = ((row, _confirmed(row, second)) for row in first)
    return [{**row, "text": text} for row, text in checked if text is not None]


def _confirmed(row: Dict[str, Any], others: Sequence[Dict[str, Any]]) -> Optional[str]:
    """Текст надписи с «?» вместо букв, которых второе чтение не нашло; подтвердилось мало - ``None``."""
    written = [(place, letter_of(char)) for place, char in enumerate(row["text"]) if letter_of(char)]
    mine = "".join(letter for _place, letter in written)
    beside = sorted((other for other in others if _near(row["box"], other["box"])), key=_top)
    lines = ["".join(map(letter_of, other["text"])) for other in beside]
    # Две строки таблички модель отдаёт то одной надписью, то двумя: сверяем и с каждой соседней, и со всеми вместе.
    sure = max((_shared(mine, line) for line in [*lines, "".join(lines)]), key=len)
    if not mine or len(sure) < SURE_SHARE * len(mine):
        return None
    doubtful = {place for index, (place, _letter_there) in enumerate(written) if index not in sure}
    text = "".join(UNREAD if place in doubtful else char for place, char in enumerate(row["text"]))
    return re.sub(r"\?+", UNREAD, text)


def _shared(mine: str, other: str) -> Set[int]:
    """Номера букв ``mine``, которые по порядку есть и в ``other``."""
    least = 1 if len(mine) < SHORT_LETTERS else 2
    blocks = SequenceMatcher(None, mine, other, autojunk=False).get_matching_blocks()
    return {block.a + step for block in blocks if block.size >= least for step in range(block.size)}


def letter_of(char: str) -> str:
    """Буква или цифра для сверки; у знаков - пусто."""
    return char.casefold().translate(_SIMILAR) if char.isalnum() else ""


def _near(one: Optional[Sequence[float]], other: Optional[Sequence[float]]) -> bool:
    """Об одном ли месте кадра рамки ``[x0, y0, x1, y1]``; рамки нет - место любое."""
    if one is None or other is None:
        return True
    return all(one[side] - NEAR <= other[side + 2] and other[side] - NEAR <= one[side + 2] for side in (0, 1))


def _top(row: Dict[str, Any]) -> float:
    return row["box"][1] if row["box"] else 0.0
