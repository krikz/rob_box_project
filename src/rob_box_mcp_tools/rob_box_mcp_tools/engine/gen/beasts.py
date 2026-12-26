"""Звери в песнях хора (#5542): как их зовут в библиотеке и в речи, кого позвать гостем и что спеть, если не названо.

Слово Шифу 26.12: «попросил пропеть мелодию аллигатором, но он этого не умеет» и, послушав, «все солисты очень круто
звучат, надо чтобы он их использовал по желанию, но не всегда одни и те же». Кого просят, узнаёт ядро
(``rob_box_dialog.beast_ask``), партию кладёт оно же (``rob_box_music.arrange.creatures``).
"""

from __future__ import annotations

import random
from collections import deque
from types import MappingProxyType
from typing import Any, Deque, Iterable, List, Mapping, Sequence, Tuple

from rob_box_music.arrange.creatures import CREATURES, ZOO

#: Солист → как о нём сказать: кто поёт и что стоит в названии записи.
SINGS: Mapping[str, str] = MappingProxyType({
    "songbird": "поёт птица", "seal": "поёт тюлень", "alligator": "поёт аллигатор", "elephant": "трубит слон",
    ZOO: "поёт хор зверей"})
#: Известные мелодии для просьбы без названия: «спой аллигатором какую-нибудь мелодию».
TUNES: Tuple[str, ...] = (
    "калинка", "инспектор гаджет", "чижик пыжик", "в пещере горного короля", "во поле береза стояла", "имперский марш",
    "два веселых гуся", "подмосковные вечера", "коробейники", "ода к радости", "в лесу родилась елочка", "катюша",
    "в траве сидел кузнечик", "крылатые качели", "полет валькирий")
#: Гость не повторяется столько песен подряд. «Никто» — тоже выбор: зверь в каждой песне приелся бы.
GUEST_REST = 2
NOBODY = ""


class Guests:
    """Кто из зверей зайдёт в следующую песню: случайно, но не тот, кто был только что."""

    def __init__(self, chance: random.Random) -> None:
        self._chance = chance
        self._recent: Deque[str] = deque(maxlen=GUEST_REST)

    def next(self) -> str:
        guest = self._chance.choice([one for one in (NOBODY, *CREATURES) if one not in self._recent])
        self._recent.append(guest)
        return guest


def tune_for(shelf: Iterable[Mapping[str, Any]], seed: int) -> str:
    """Что спеть зверю, если песню не назвали: мелодию, которой он ещё не пел, а спел все — любую из них."""
    sung = {str(tag) for row in shelf for tag in row.get("tags") or ()}
    fresh: List[str] = [tune for tune in TUNES if tune not in sung]
    return random.Random(seed).choice(fresh or list(TUNES))


def ready_text(singer: str, title: str) -> str:
    """Зверь поёт готовую запись."""
    return f"{SINGS[singer].capitalize()}: «{title}»."


def wait_text(singer: str, title: str, melody: bool) -> str:
    """Песню ещё готовить; ``melody`` — пока её ноты играет синт."""
    who = SINGS[singer].split(" ", 1)[1]
    return (f"Разучиваем «{title}» — через минуту-другую споёт {who}"
            + (", а пока послушай мелодию." if melody else "."))


__all__: Sequence[str] = ["GUEST_REST", "Guests", "NOBODY", "SINGS", "TUNES", "ready_text", "tune_for", "wait_text"]
