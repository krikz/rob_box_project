"""Песня, которую робот уже поёт: «спой весну», «включи песню под землёй» (#5542).

Спетое хором лежит на полке под названиями, которыми его просят (``gen.choir.ChoirMaker.named``). Брала его только
просьба со словом «хором»: на «спой под землёй» робот сочинял свой стишок, а «включи песню под землёй» принял за «Under
The Sea» и заказал платный кавер (робот, 27.12.2026 05:24-05:30Z). Здесь - название из такой просьбы. Есть ли песня,
отвечает полка: совпасть должно всё название, поэтому «спой про весну» и «спой песенку повеселее» - по-прежнему своё.
"""

from __future__ import annotations

from typing import Any, Dict, FrozenSet, List, Optional

from rob_box_dialog.choir_ask import CHOIR_ABOUT_WORDS, choir_asked
from rob_box_dialog.words import name_tokens

SING_VERBS: FrozenSet[str] = frozenset((
    "спой", "спойте", "споешь", "споете", "спеть", "пой", "запой", "запойте", "исполни", "исполните"))
#: Включить просят и свет, и чужую музыку: песню здесь называет слово «песню» или название длиннее слова. «Сыграй» -
#: про ноты, а не про запись голоса.
PLAY_VERBS: FrozenSet[str] = frozenset(("включи", "включите", "поставь", "поставьте", "запусти", "запустите", "заведи"))
SONG_WORDS: FrozenSet[str] = frozenset(("песню", "песенку", "песня"))
#: Слова вокруг названия: «ну спой нам ещё раз свою песню весна, пожалуйста».
ASIDE: FrozenSet[str] = frozenset((
    "а", "ну", "и", "давай", "теперь", "можешь", "мне", "нам", "пожалуйста", "еще", "раз", "снова", "опять", "свою", "твою",
    "нашу", "ту", "эту"))
#: Как спеть, а не что: «спой вживую», «спой погромче».
MANNER: FrozenSet[str] = frozenset(("вживую", "живьем", "громче", "погромче", "громко", "тише", "потише", "тихо"))


def song_title(text: str, verbs: FrozenSet[str] = SING_VERBS | PLAY_VERBS) -> str:
    """Название песни, которую просят спеть или включить: «спой свою песню весна» - «весна», «включи под землёй» - «под
    землей». Названа тема («про весну»), песню описывают («весёлую песню», «с Suno песню про кабана») или просят не о
    песне - пусто; хора просят словом «хором» - у него свой путь. ``verbs`` - какими глаголами."""
    words = name_tokens(text or "")
    verb = next((at for at, word in enumerate(words) if word in verbs), len(words))
    if verb == len(words) or not set(words[:verb]) <= ASIDE or choir_asked(text):
        return ""
    title = _bare(words[verb + 1:])
    lone = words[verb] in PLAY_VERBS and not SONG_WORDS & set(words) and len(title) < 2
    if lone or not title or title[0] in CHOIR_ABOUT_WORDS or SONG_WORDS & set(title):
        return ""
    return " ".join(title)


def _bare(words: List[str]) -> List[str]:
    """Название без слов вокруг него; одни слова о том, как спеть, - не название."""
    title = list(words)
    while title and title[0] in ASIDE | SONG_WORDS:
        title = title[1:]
    while title and title[-1] in ASIDE:
        title = title[:-1]
    return title if set(title) - MANNER else []


def own_song(maker: Any, said: str) -> Optional[Dict[str, Any]]:
    """Запись песни, которую просят по имени (``maker`` - ``gen.choir.ChoirMaker``); не просят или её нет - ``None``."""
    title = song_title(said)
    return maker.named((title,)) if title else None


__all__ = ["own_song", "song_title"]
