"""Соперники выбора — версии одной пьесы: модель между ними не спрашивается; названа ли пьеса точно (#3609).

На «к Элизе» каталог отдаёт восемь партитур «Für Elise» Бетховена с почти равными очками. Для ``Chooser`` это
неоднозначный выбор, и заказ ждал модель 0,4–2,6 с, хотя любая из версий — то, что просили. Правило осторожное:
название заказа стоит в каждой версии целиком, автор у всех один, остатки названий вложены друг в друга. «Соната № 8»
и «Соната № 14», «Breathe» разных групп, «Super Mario Bros» и «Super Mario Galaxy» — разные пьесы, их судит модель.
"""

from __future__ import annotations

import unicodedata
from typing import FrozenSet, List, Sequence, Tuple

from rob_box_music.choice import Option
from rob_box_music.knowledge import CHOOSER_CLEAR_GAP, COMPOSER_RU, TITLE_EXACT
from rob_box_music.works import PEOPLE_STOP, TITLE_STOP, WorkCandidate, WorkRef, title_head

from ..core.translit_ru import strip_version_tail, transliterate_ru
from .search import title_key

#: Короче этого слово поля «композитор» автора не называет: инициалы, «van», «de».
_AUTHOR_LETTERS = 4
#: Служебные слова чужих языков в названиях: «Clair de Lune» — ровно «clair lune» (поиск «de» выбрасывает).
_FOREIGN_STOP = frozenset({"de", "la", "le", "les", "du", "des", "der", "das", "el", "il", "di", "da"})
#: Столько источников с точным названием из одного слова: «Kalinka» — четыре, а «робот», «сирена» и «море» (more)
#: совпали с одной записью каталога случайно (#3609).
_ONE_WORD_VERSIONS = 2


def _words(text: str) -> FrozenSet[str]:
    """Слова латиницей: «Калинка» — «kalinka», «Für» — «fur», а не «f» и «r»."""
    latin = unicodedata.normalize("NFKD", transliterate_ru((text or "").lower().replace("ё", "е")))
    return frozenset(title_key("".join(ch for ch in latin if not unicodedata.combining(ch))).split())


def rivals(ranked: Sequence[Tuple[float, Option]]) -> List[str]:
    """``id`` вариантов, которые по очкам не отделить от первого: из-за них ``Chooser`` и зовёт модель."""
    return [option.id for points, option in ranked if points > ranked[0][0] - CHOOSER_CLEAR_GAP]


def _said(ref: WorkRef) -> FrozenSet[str]:
    return _words(" ".join(s for word in (*ref.title, *ref.composer) for s in word.spellings))


def one_author(ref: WorkRef, candidates: Sequence[WorkCandidate]) -> bool:
    """Автора назвал человек (чужие отсеяны раньше, ``composer_only``) — или есть слово поля «композитор», которым у
    каждого кандидата начинается слово автора либо названия («Grieg»: «GriegArr. D. Wattis», «E. Grieg - …»)."""
    if ref.composer:
        return True
    signed = [_words(c.composer) | _words(c.title) for c in candidates]
    names = frozenset().union(*(_words(c.composer) for c in candidates)) - PEOPLE_STOP - _said(ref)
    return any(all(any(word.startswith(name) for word in words) for words in signed)
               for name in names if len(name) >= _AUTHOR_LETTERS)


def _exact(ref: WorkRef, candidate: WorkCandidate) -> bool:
    """Название заказа стоит в названии кандидата целиком."""
    return candidate.title_match >= TITLE_EXACT and all(word.named_in(candidate.title) for word in ref.title)


def _head(candidate: WorkCandidate) -> FrozenSet[str]:
    """Слова главной части названия; «V1.0» в конце — версия записи, а не слово."""
    return _words(strip_version_tail(title_head(candidate.title)))


def extra_words(ref: WorkRef, candidate: WorkCandidate) -> FrozenSet[str]:
    """Слова главной части названия сверх заказа — без служебных и имени автора."""
    return _head(candidate) - _said(ref) - TITLE_STOP - _FOREIGN_STOP - _words(candidate.composer)


def title_gap(ref: WorkRef, candidate: WorkCandidate) -> Tuple[int, int]:
    """Насколько название далеко от заказа; ``(0, 0)`` — ровно оно. Слово заказа, которого в названии нет, и лишнее
    слово названия — скорее всего одно слово на двух языках: «полёт валькирий» ближе к «Ride Of The Valkyries», чем к
    «Valkyrie». Поэтому считается их разница, при равной — сколько слов заказа не нашлось. Назван только автор —
    сравнивать не с чем, все его пьесы равны."""
    if not ref.title:
        return 0, 0
    head = _head(candidate)
    missing = sum(not any(_words(s) and _words(s) <= head for s in word.spellings) for word in ref.title)
    return abs(missing - len(extra_words(ref, candidate))), missing


def same_piece(ref: WorkRef, candidates: Sequence[WorkCandidate]) -> bool:
    """Все ``candidates`` — версии одной пьесы, которую назвал заказ."""
    if not ref.named or not all(_exact(ref, c) for c in candidates):
        return False
    rest = sorted((extra_words(ref, c) for c in candidates), key=len)
    return all(small <= big for small, big in zip(rest, rest[1:])) and one_author(ref, candidates)


def exactly_named(ref: WorkRef, candidates: Sequence[WorkCandidate], music: bool) -> bool:
    """Заказ назвал пьесу точно (:mod:`.known_piece`). Автор и пьеса — у автора есть пьеса с этим названием. Только
    автор — это композитор («сыграй Моцарта»), а не слово, похожее на фамилию («сыграй короля»). Только пьеса — есть
    та, что зовётся ровно так («сыграй ритм» — не «I Got Rhythm»); одному слову нужно :data:`_ONE_WORD_VERSIONS`, если
    сама реплика не говорит о музыке (``music``)."""
    if ref.named:
        exact = [c for c in candidates if _exact(ref, c) and (ref.composer or not extra_words(ref, c))]
        return len(exact) >= (1 if music or ref.composer or len(ref.title) > 1 else _ONE_WORD_VERSIONS)
    composers = [any(a in COMPOSER_RU for a in word.alts) for word in ref.composer]
    return bool(candidates and composers) and all(composers)


__all__ = ["exactly_named", "extra_words", "one_author", "rivals", "same_piece", "title_gap"]
