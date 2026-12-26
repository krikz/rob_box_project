"""Название пьесы без слов о том, откуда она: «из фильма матрица» — «матрица» (#3609).

«Фильм», «сериал», «саундтрек» называют не пьесу, а где она звучит. Разбор заказа считал их словами названия: каталог
«фильма» не знает, и верный ответ модели из одного слова («The Matrix» на «фильма матрица») выглядел потерей второго.
Слово рода уходит вместе с предлогом и описанием: «из старого советского фильма», «к игре», «саундтрек».

«Группа», «певица», «репертуар» говорят о другом: следом стоит имя, а не название (:func:`performer`).
"""

from __future__ import annotations

from functools import lru_cache
from typing import List, Sequence, Tuple

from .ru_song_names import _base

__all__ = ["ADJECTIVE_ENDS", "bare_title", "performer", "title_forms"]

#: Окончания прилагательных: «красивый», «советского».
ADJECTIVE_ENDS = ("ый", "ий", "ой", "ая", "яя", "ое", "ее", "ые", "ие", "ую", "юю", "ого", "его", "ым", "им", "ых",
                  "их")
_ENDS = (*ADJECTIVE_ENDS, "ому", "ему")
#: Где звучит пьеса или чем она там служит: в названии эти слова не стоят.
_KINDS = frozenset(map(_base, (
    "фильм", "кинофильм", "телефильм", "мультфильм", "мультик", "мульт", "сериал", "телесериал", "мультсериал", "аниме",
    "мюзикл", "балет", "спектакль", "передача", "телепередача", "программа", "реклама", "видеоигра", "клип", "титры",
    "саундтрек", "soundtrack", "ост", "ost", "заставка", "опенинг", "тайтл", "трейлер")))
#: Эти бывают и названием («игра престолов», «призрак оперы», «шоу маст гоу он», «из голодных игр»): род вещи — только
#: между предлогом и названием, «из компьютерной игры соник».
_MAYBE = frozenset(map(_base, ("игра", "кино", "опера", "шоу", "комедия", "сказка")))
#: А «из игры престолов» и «из игры в кальмара» — названия и после предлога.
_GAME, _GAMES = _base("игра"), ("престолов", "в", "на")
_FROM = frozenset(("из", "с", "со", "к", "ко", "от", "для"))
#: «Песня про рекламу» — о ней, а не из неё.
_ABOUT = frozenset(("про", "о", "об"))
#: Кто исполняет: следом стоит имя — «песню группы Kiss», «что-нибудь из репертуара Queen».
_PERFORMERS = frozenset(map(_base, (
    "группа", "певец", "певица", "исполнитель", "исполнительница", "артист", "артистка", "музыкант", "рэпер", "ансамбль",
    "дуэт", "репертуар", "творчество")))
#: То же самое в названиях от модели: «Twin Peaks Theme», «Star Wars Main Title».
_ENGLISH = frozenset(("theme", "main", "title", "soundtrack", "ost", "intro", "opening", "from"))


@lru_cache(maxsize=256)
def bare_title(work: str) -> str:
    """Название заказа ``work`` без слов рода; кроме них, ничего нет («из фильма», «саундтрек») — как есть."""
    words = work.split()
    left = _left(words, described=True) or _left(words, described=False)  # «из индийского фильма»: названия нет
    return " ".join(left) if left else work


def _left(words: Sequence[str], described: bool) -> List[str]:
    """Слова, которые остаются; ``described`` — описание («старого советского») уходит вместе со словом рода."""
    out: List[str] = []
    for place, word in enumerate(words, 1):
        start = _start(out)
        before = out[start - 1] if start else ""
        if not _kind(word, before, words[place:]):
            out.append(word)
            continue
        kept = [] if described and (before in _FROM or not start) else out[start:]
        out[start - (before in _FROM):] = kept
    return out


def _start(words: Sequence[str]) -> int:
    """Где в конце ``words`` начинается описание слова рода."""
    at = len(words)
    while at and words[at - 1].endswith(_ENDS):
        at -= 1
    return at


def _kind(word: str, before: str, after: Sequence[str]) -> bool:
    """Слово — род вещи, а не часть её имени; ``before`` — что стоит перед его описанием, ``after`` — после него."""
    base = _base(word.lower())
    if before in _ABOUT:
        return False
    named = base == _GAME and after[:1] and after[0] in _GAMES
    return base in _KINDS or base in _MAYBE and before in _FROM and bool(after) and not named


def performer(work: str) -> str:
    """Имя, перед которым заказ сказал, что это исполнитель: «английской группы queen», «из репертуара queen» — «queen».
    Такого слова нет, перед ним стоит что-то ещё или после него ничего — «». Имя ли это, решает каталог: «группа крови» —
    песня."""
    words = work.split()
    said = [place for place, word in enumerate(words) if _base(word.lower()) in _PERFORMERS]
    if not said:
        return ""
    before = [word for place, word in enumerate(words[:said[-1]]) if place not in said]
    return " ".join(words[said[-1] + 1:]) if all(w in _FROM or w.endswith(_ENDS) for w in before) else ""


def title_forms(title: str) -> Tuple[str, ...]:
    """Название от модели, каким его может знать каталог: как есть, без скобок («(I've Had) The Time of My Life»), без
    слов рода («Twin Peaks Theme»). От «Love Theme» осталось бы слово, которое есть в любой песне, а от «Main Title
    (Star Wars)» без скобок — главная тема любого фильма: их не берём."""
    head, _open, rest = title.partition("(")
    plain = " ".join((head + rest.partition(")")[2]).split())
    named = [word for word in plain.split() if word.lower() not in _ENGLISH]
    short = " ".join(named) if len(named) > 1 else ""
    return tuple(dict.fromkeys(form for form in (title, plain if named else "", short) if form))
