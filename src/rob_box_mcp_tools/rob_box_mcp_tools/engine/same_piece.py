"""Соперники выбора — версии одной пьесы: модель между ними не спрашивается (#3609).

На «к Элизе» каталог отдаёт восемь партитур «Für Elise» Бетховена с почти равными очками. Для ``Chooser`` это
неоднозначный выбор, и заказ ждал модель 0,4–2,6 с, хотя любая из версий — то, что просили. Правило осторожное:
название заказа стоит в каждой версии целиком, автор у всех один, остатки названий вложены друг в друга. «Соната № 8»
и «Соната № 14», «Breathe» разных групп, «Super Mario Bros» и «Super Mario Galaxy» — разные пьесы, их судит модель.
"""

from __future__ import annotations

from typing import FrozenSet, List, Sequence, Tuple

from rob_box_music.choice import Option
from rob_box_music.knowledge import CHOOSER_CLEAR_GAP, TITLE_EXACT
from rob_box_music.works import PEOPLE_STOP, TITLE_STOP, WorkCandidate, WorkRef, title_head

from .search import title_key

#: Короче этого слово поля «композитор» автора не называет: инициалы, «van», «de».
_AUTHOR_LETTERS = 4


def _words(text: str) -> FrozenSet[str]:
    return frozenset(title_key(text or "").split())


def rivals(ranked: Sequence[Tuple[float, Option]]) -> List[str]:
    """``id`` вариантов, которые по очкам не отделить от первого: из-за них ``Chooser`` и зовёт модель."""
    return [option.id for points, option in ranked if points > ranked[0][0] - CHOOSER_CLEAR_GAP]


def _one_author(ref: WorkRef, candidates: Sequence[WorkCandidate], said: FrozenSet[str]) -> bool:
    """Автора назвал человек (чужие отсеяны раньше, ``composer_only``) — или есть слово полей «композитор», которым у
    каждого кандидата начинается слово автора либо названия («Grieg» — и в «GriegArr. D. Wattis», и в «E. Grieg - …»)."""
    if ref.composer:
        return True
    signed = [_words(c.composer) | _words(c.title) for c in candidates]
    names = frozenset().union(*(_words(c.composer) for c in candidates)) - PEOPLE_STOP - said
    return any(all(any(word.startswith(name) for word in words) for words in signed)
               for name in names if len(name) >= _AUTHOR_LETTERS)


def same_piece(ref: WorkRef, candidates: Sequence[WorkCandidate]) -> bool:
    """Все ``candidates`` — версии одной пьесы, которую назвал заказ."""
    if not ref.named or not all(c.title_match >= TITLE_EXACT and all(word.named_in(c.title) for word in ref.title)
                                for c in candidates):
        return False
    said = _words(" ".join(s for word in (*ref.title, *ref.composer) for s in word.spellings))
    rest = sorted((_words(title_head(c.title)) - said - TITLE_STOP - _words(c.composer) for c in candidates), key=len)
    return all(small <= big for small, big in zip(rest, rest[1:])) and _one_author(ref, candidates, said)


__all__ = ["rivals", "same_piece"]
