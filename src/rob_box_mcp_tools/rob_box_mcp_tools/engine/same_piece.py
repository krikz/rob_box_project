"""Соперники выбора — версии одной пьесы: модель между ними не спрашивается; названа ли пьеса точно (#3609).

На «к Элизе» каталог отдаёт восемь партитур «Für Elise» Бетховена с почти равными очками. Для ``Chooser`` это
неоднозначный выбор, и заказ ждал модель 0,4–2,6 с, хотя любая из версий — то, что просили. Правило осторожное:
название заказа стоит в каждой версии целиком, автор у всех один, остатки названий вложены друг в друга. «Соната № 8»
и «Соната № 14», «Breathe» разных групп, «Super Mario Bros» и «Super Mario Galaxy» — разные пьесы, их судит модель.
"""

from __future__ import annotations

from typing import FrozenSet, List, Sequence, Tuple

from rob_box_music.choice import Option
from rob_box_music.knowledge import CHOOSER_CLEAR_GAP, COMPOSER_RU, TITLE_EXACT
from rob_box_music.works import PEOPLE_STOP, TITLE_STOP, WorkCandidate, WorkRef, title_head

from .search import title_key

#: Короче этого слово поля «композитор» автора не называет: инициалы, «van», «de».
_AUTHOR_LETTERS = 4
#: Столько источников с точным названием из одного слова: «Kalinka» — четыре, а «робот», «сирена» и «море» (more)
#: совпали с одной записью каталога случайно (#3609).
_ONE_WORD_VERSIONS = 2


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


def _exact(ref: WorkRef, candidate: WorkCandidate) -> bool:
    """Название заказа стоит в названии кандидата целиком."""
    return candidate.title_match >= TITLE_EXACT and all(word.named_in(candidate.title) for word in ref.title)


def _said(ref: WorkRef) -> FrozenSet[str]:
    return _words(" ".join(s for word in (*ref.title, *ref.composer) for s in word.spellings))


def _rest(candidate: WorkCandidate, said: FrozenSet[str]) -> FrozenSet[str]:
    """Слова главной части названия сверх заказа — без служебных и имени автора."""
    return _words(title_head(candidate.title)) - said - TITLE_STOP - _words(candidate.composer)


def same_piece(ref: WorkRef, candidates: Sequence[WorkCandidate]) -> bool:
    """Все ``candidates`` — версии одной пьесы, которую назвал заказ."""
    if not ref.named or not all(_exact(ref, c) for c in candidates):
        return False
    said = _said(ref)
    rest = sorted((_rest(c, said) for c in candidates), key=len)
    return all(small <= big for small, big in zip(rest, rest[1:])) and _one_author(ref, candidates, said)


def exactly_named(ref: WorkRef, candidates: Sequence[WorkCandidate], music: bool) -> bool:
    """Заказ назвал пьесу точно (:mod:`.known_piece`). Автор и пьеса — у автора есть пьеса с этим названием. Только
    автор — это композитор («сыграй Моцарта»), а не слово, похожее на фамилию («сыграй короля»). Только пьеса — есть
    та, что зовётся ровно так («сыграй ритм» — не «I Got Rhythm»); одному слову нужно :data:`_ONE_WORD_VERSIONS`, если
    сама реплика не говорит о музыке (``music``)."""
    if ref.named:
        said = _said(ref)
        exact = [c for c in candidates if _exact(ref, c) and (ref.composer or not _rest(c, said))]
        return len(exact) >= (1 if music or ref.composer or len(ref.title) > 1 else _ONE_WORD_VERSIONS)
    composers = [any(a in COMPOSER_RU for a in word.alts) for word in ref.composer]
    return bool(candidates and composers) and all(composers)


__all__ = ["exactly_named", "rivals", "same_piece"]
