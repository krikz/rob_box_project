"""Соперники выбора — версии одной пьесы: модель между ними не спрашивается; названа ли пьеса точно (#3609).

На «к Элизе» каталог отдаёт восемь партитур «Für Elise» Бетховена с почти равными очками. Для ``Chooser`` это
неоднозначный выбор, и заказ ждал модель 0,4–2,6 с, хотя любая из версий — то, что просили. Правило осторожное:
название заказа стоит в каждой версии целиком, автор у всех один, остатки названий вложены друг в друга. «Соната № 8»
и «Соната № 14», «Breathe» разных групп, «Super Mario Bros» и «Super Mario Galaxy» — разные пьесы, их судит модель.

Русское название в каталоге чаще всего записано латиницей: «V Lesu Rodilas' Elochka». Слово заказа и слово названия
сверяются по звучанию (:func:`_same`), служебные слова обоих языков в счёт не идут — «в лесу родилась ёлочка» это
название целиком, а не пьеса с четырьмя лишними словами (:func:`names_whole`).
"""

from __future__ import annotations

import unicodedata
from itertools import takewhile
from typing import FrozenSet, Iterable, List, Sequence, Tuple

from rob_box_music.choice import Option
from rob_box_music.knowledge import CHOOSER_CLEAR_GAP, COMPOSER_RU, TITLE_EXACT
from rob_box_music.works import PEOPLE_STOP, SCORE, TITLE_STOP, WorkCandidate, WorkRef, WorkWord, title_head

from ..core.translit_ru import strip_version_tail, transliterate_ru
from .search import _PREFIX_SLACK, short_words, sound_key, title_key

#: Короче этого слово поля «композитор» автора не называет: инициалы, «van», «de».
_AUTHOR_LETTERS = 4
#: Служебные слова чужих языков в названиях: «Clair de Lune» — ровно «clair lune» (поиск «de» выбрасывает), «O
#: Christmas Tree» — «christmas tree».
_FOREIGN_STOP = frozenset({"de", "la", "le", "les", "du", "des", "der", "das", "el", "il", "di", "da", "o"})
#: И русские — латиницей, как в названиях каталога: «V Lesu Rodilas' Elochka» — «lesu rodilas elochka». «Со», «и»,
#: «но» сюда не входят: латиницей это английские «So Yesterday», «I'm», «No».
_RUSSIAN_STOP = frozenset({"v", "vo", "k", "ko", "na", "za", "iz", "ot", "po", "pod", "nad", "pri", "dlya", "ob"})
#: Слово заказа не короче — слово названия узнаётся и по началу: у русского слова снято окончание («elochk»).
_BY_START = 5
#: Дальше в поле «композитор» — кто переложил, а не кто сочинил: «The Police Arr. Alfons Gutiérrez».
_ARRANGER = frozenset({"arr", "arranged", "arrangement", "arreglo", "adapted", "orch", "trans", "transcribed"})
#: Слова этого поля, которые никого не называют: «Written by ABBA».
_CREDIT = frozenset({"by", "composed", "music", "musica", "original", "originally", "performed", "the", "written"})
#: Столько источников с точным названием из одного слова: «Kalinka» — четыре, а «робот», «сирена» и «море» (more)
#: совпали с одной записью каталога случайно (#3609).
_ONE_WORD_VERSIONS = 2


def _in_order(text: str) -> List[str]:
    """Слова латиницей по порядку: «Калинка» — «kalinka», «Für» — «fur», а не «f» и «r»."""
    latin = unicodedata.normalize("NFKD", transliterate_ru((text or "").lower().replace("ё", "е")))
    return title_key("".join(ch for ch in latin if not unicodedata.combining(ch))).split()


def _words(text: str) -> FrozenSet[str]:
    return frozenset(_in_order(text))


def rivals(ranked: Sequence[Tuple[float, Option]]) -> List[str]:
    """``id`` вариантов, которые по очкам не отделить от первого: из-за них ``Chooser`` и зовёт модель."""
    return [option.id for points, option in ranked if points > ranked[0][0] - CHOOSER_CLEAR_GAP]


def _said(ref: WorkRef) -> FrozenSet[str]:
    return _words(" ".join(s for word in (*ref.title, *ref.composer) for s in word.spellings))


def _same(word: str, said: Iterable[str]) -> bool:
    """Слово названия — одно из слов заказа ``said``: звучит так же («Khorovod» — «Khorowod», «Christmas» —
    «kristmas») или начинается с основы русского слова."""
    key = sound_key(word)
    return any(key == (heard_key := sound_key(heard))
               or (len(heard) >= _BY_START and key.startswith(heard_key) and len(key) - len(heard_key) <= _PREFIX_SLACK)
               for heard in said)


def signed_alone(name: WorkWord, composer: str) -> bool:
    """Поле «композитор» партитуры называет исполнителя ``name`` и больше никого: «ABBA arr. DAP», «Written by ABBA», а
    «Pink Floyd» — не Pink и «Danny Elfman» — не Danny. Известного композитора пишут и с именем: «J. S. Bach»."""
    if any(alt in COMPOSER_RU for alt in name.alts):
        return True
    author = [word for word in takewhile(lambda word: word not in _ARRANGER, _in_order(composer)) if word not in _CREDIT]
    return len(author) == 1 and author[0] in name.alts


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
    """Название заказа стоит в названии кандидата целиком. Слова, которого архив рингтонов не знает, требуется от
    партитуры: её нашли по звучанию («Khorovod»)."""
    return candidate.title_match >= TITLE_EXACT and all(
        word.named_in(candidate.title) or (not word.alts and candidate.kind == SCORE) for word in ref.title)


def _head(candidate: WorkCandidate) -> FrozenSet[str]:
    """Слова главной части названия; «V1.0» в конце — версия записи, а не слово."""
    return _words(strip_version_tail(title_head(candidate.title)))


def extra_words(ref: WorkRef, candidate: WorkCandidate) -> FrozenSet[str]:
    """Слова главной части названия сверх заказа — без служебных и имени автора."""
    rest = _head(candidate) - TITLE_STOP - _FOREIGN_STOP - _RUSSIAN_STOP - _words(candidate.composer)
    said = _said(ref)
    return frozenset(word for word in rest if not _same(word, said))


def title_gap(ref: WorkRef, candidate: WorkCandidate) -> Tuple[int, int]:
    """Насколько название далеко от заказа; ``(0, 0)`` — ровно оно. Слово заказа, которого в названии нет, и лишнее
    слово названия — скорее всего одно слово на двух языках: «полёт валькирий» ближе к «Ride Of The Valkyries», чем к
    «Valkyrie». Поэтому считается их разница, при равной — сколько слов заказа не нашлось. Назван только автор —
    сравнивать не с чем, все его пьесы равны."""
    if not ref.title:
        return 0, 0
    head = _head(candidate)
    missing = sum(not any(_stands(spelling, head) for spelling in word.spellings) for word in ref.title)
    return abs(missing - len(extra_words(ref, candidate))), missing


def _stands(spelling: str, head: FrozenSet[str]) -> bool:
    """Написание слова заказа стоит в названии ``head`` — каждой своей частью."""
    parts = _words(spelling)
    return bool(parts) and all(any(_same(word, (part,)) for word in head) for part in parts)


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


def names_whole(ref: WorkRef, candidates: Sequence[WorkCandidate], work: str) -> bool:
    """В каталоге есть пьеса, чьё название человек произнёс целиком («в лесу родилась ёлочка» — «V Lesu Rodilas'
    Elochka»): перевод модели ей не нужен. Каждое слово заказа ``work`` стоит в названии, и короткое тоже («кристмас
    **три**» — не просто Christmas). Одно слово без автора — ещё не название («снег» стоит в десятке песен): нужна
    пьеса, что зовётся ровно так, или все найденные — одна пьеса («ёлочку»)."""
    if not ref.title or not {word.said for word in (*ref.title, *ref.composer)}.issuperset(short_words(work)):
        return False
    exact = [c for c in candidates if c.title_match >= TITLE_EXACT
             and (c.kind == SCORE or all(word.named_in(c.title) for word in ref.title))]
    if ref.composer or len(ref.title) > 1 or not exact:
        return bool(exact)
    return any(not extra_words(ref, c) for c in exact) or same_piece(ref, exact)


__all__ = ["exactly_named", "extra_words", "names_whole", "one_author", "rivals", "same_piece", "signed_alone",
           "title_gap"]
