"""Что петь хору (#5542): готовая запись с полки или названия, по которым искать ноты.

Готовую берут под названием из просьбы; «ещё раз хором» — последнюю; не названо — то, что играет, а тихо — давно не
петую; любую из группы («детскую песенку») — по кубику. «Хором спой эту песню» после рэпа — о прочитанном. У
зверя-солиста и у рэпа хором записи свои (``gen.choir.performer``).
"""

from __future__ import annotations

import zlib
from typing import Any, Callable, Dict, Optional, Sequence, Tuple

from rob_box_dialog.words import name_tokens

from .choir_group import choir_of_group
from .choir_request import NEW, TOPIC, ChoirRequest
from .gen import beasts

#: Хор без названия, когда ни одного готового нет: песня, которую владелец послушал и принял 23.12.
FIRST_SONG = "инспектор гаджет"
#: «Ещё раз хором»: повторить тот, что звучал последним.
AGAIN_WORDS = frozenset(("еще", "снова", "опять", "повтори", "повторите", "повторить"))

#: Готовая запись (``None`` — раскладывать) и названия, по которым искать ноты.
Pick = Tuple[Optional[Dict[str, Any]], Tuple[str, ...]]


def asks_again(said: str) -> bool:
    return bool(AGAIN_WORDS & set(name_tokens(said)))


def sings_recited(asked: ChoirRequest, deck: Sequence[str]) -> bool:
    """«Эту песню» — о том, что робот читал, а не о мелодии на деке и не о прошлом хоре."""
    return asked.recited and not deck and not asks_again(asked.said)


def recital_name(given: str) -> str:
    """Имя, под которым спетое прочитанное лежит в библиотеке: те же слова второй раз не раскладывают."""
    return f"прочитанное {zlib.crc32(given.encode('utf-8')):08x}"


def pick(maker: Any, asked: ChoirRequest, deck: Tuple[str, ...], given: str, dice: Callable[[], int],
         may_order: Callable[[], bool]) -> Pick:
    """``maker`` — ``gen.choir.ChoirMaker``; ``deck`` — название того, что играет; ``given`` — прочитанное, о котором
    просят; ``dice`` — кубик заказа; ``may_order`` — можно ли сейчас раскладывать новую песню."""
    if given:
        return maker.named((recital_name(given),), asked.performer), ()
    if asked.how == NEW:  # просят сочинить — всегда новая
        return None, ()
    if asked.singer:  # не названо — то, что играет, а тихо — мелодия, которой зверь ещё не пел
        names = asked.names or deck or (beasts.tune_for(maker.shelf(asked.singer), dice()),)
        return maker.named(names, asked.singer), names
    if not asked.names:
        return _unnamed(maker, asked.said, deck), deck or (FIRST_SONG,)
    said = "" if asked.how == TOPIC else asked.names[-1]  # любую из группы просит человек, а не модель
    ready, song = choir_of_group(said, maker.shelf(), may_order, dice())
    names = (song,) if song else asked.names
    return ready or maker.named(names), names


def _unnamed(maker: Any, said: str, deck: Tuple[str, ...]) -> Optional[Dict[str, Any]]:
    """Готовый хор без названия: повтор, затем то, что играет, затем давно не петый. ``None`` — раскладывать."""
    again = maker.last() if asks_again(said) else None
    if again is not None:
        return again
    return maker.named(deck) if deck else maker.fresh()


__all__ = ["AGAIN_WORDS", "FIRST_SONG", "Pick", "asks_again", "pick", "recital_name", "sings_recited"]
