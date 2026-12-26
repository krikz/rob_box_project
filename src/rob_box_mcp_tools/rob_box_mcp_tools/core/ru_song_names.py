"""Какую русскую песню назвал человек: «голубой вагон», «белогривых лошадок», «постой паровоз не стучите колёса»
(#3609).

Песни и их имена — :mod:`.rtttl_ru`. Человек имя склоняет, договаривает строчку или называет половину, STT пишет без
знаков. Поэтому и имя, и заказ сводятся к основам слов (:func:`_bases`), а сверяются слова, стоящие подряд:

1. имя стоит в заказе (:func:`_called`), а перед ним — только слова о той же песне и служебные: «из крокодила гены
   голубой вагон», но не «бродячие артисты группы весёлые ребята». У имени из одного слова — и после него: «облака,
   белогривые лошадки», но не «катюша маслова»;
2. заказ — не меньше половины имени (:func:`_half`): «ваше благородие».

Имён в заказе несколько — песня та, о которой в нём больше слов: «голубой вагон из крокодила гены». Подошли две
поровну — не узнана ни одна, заказ разбирает обычный поиск.
"""

from __future__ import annotations

from functools import lru_cache
from itertools import chain
from typing import Any, Dict, FrozenSet, List, Optional, Tuple

from rob_box_music import knowledge as kn

from .rtttl_ru import slug, songs
from .translit_ru import stem

__all__ = ["held", "named", "ru_song"]

#: Окончания, которых нет у ``stem``: «белогривых», «весёлым».
_MORE_ENDINGS = ("ых", "их", "ым", "им")
_VOWELS = frozenset("аеиоуыэюя")
#: Одно и то же слово в разных видах: «двух весёлых гусей», «песенка Чебурашки», «оду к радости», «песни Цоя».
_SAME = {"две": "два", "двух": "два", "песенк": "песн", "оду": "ода", "оды": "ода",
         "цоя": "цой", "цою": "цой", "цоем": "цой", "цое": "цой"}
#: Предлог меняет смысл: «в семь сорок» — время, «на день победы» — повод. Поэтому он остаётся при своём слове.
_PREPOSITIONS = {"в": "в ", "во": "в ", "на": "на "}


def _base(word: str) -> str:
    """Слово без окончаний и беглой гласной: «лошадки» и «лошадок» — «лошадк», «ветра» и «ветер» — «ветр»."""
    cut = stem(word.replace("ё", "е"))
    if cut == word and len(word) > 4 and word.endswith(_MORE_ENDINGS):
        cut = word[:-2]
    if cut != word:
        return _base(cut)
    fleeting = len(word) > 3 and word[-2] in "ео" and not {word[-3], word[-1]} & _VOWELS
    return _SAME.get(word, word[:-2] + word[-1] if fleeting else word)


#: Род вещи, а не её имя: «марш весёлых ребят» — это и «весёлые ребята».
_KINDS = frozenset(map(_base, ("песня", "мелодия", "музыка", "тема", "марш", "танец", "вальс", "романс", "фильм",
                               "кинофильм", "мультфильм", "мультик")))
#: Из них те, что бывают и частью имени: «вальс снежинок» — Чайковский, а не «Песня о снежинке».
_FORMS = frozenset(map(_base, ("марш", "танец", "вальс", "романс")))
#: Слова заказа, которые есть рядом с любой песней: «включи», «пожалуйста», «нашу любимую».
_SERVICE = frozenset(map(_base, (*kn.SEARCH_STOPWORDS, "ещё", "раз", "снова", "наша", "любимая", "старая", "добрая",
                                 "детская", "народная", "русская", "советская", "военная")))


def _words(text: str) -> List[Tuple[str, str]]:
    """Слова по порядку, у каждого — его предлог. Короткие не в счёт: их и говорят, и пишут по-разному («если б я был»
    и «если бы я был»)."""
    spaced = "".join(ch if ch.isalnum() else " " for ch in text.lower().replace("ё", "е"))
    out, before = [], ""
    for word in spaced.split():
        if word in _PREPOSITIONS:
            before = _PREPOSITIONS[word]
        elif word.isdigit() or len(word) > 2 and word != "про":
            out.append((before, word))
            before = ""
    return out


def _bases(text: str) -> Tuple[str, ...]:
    """Основы слов :func:`_words`."""
    return tuple(before + _base(word) for before, word in _words(text))


def _start(words: Tuple[str, ...]) -> int:
    """Где в ``words`` кончается последний род вещи: «детскую песенку …» — за «песенкой»."""
    return max((place for place, word in enumerate(words, 1) if word in _KINDS), default=0)


def _spelled(name: str) -> Tuple[str, ...]:
    """Как имя пишут: само, без предлогов («лесу родилась ёлочка» — так слышит STT) и латиницей (так пишет модель)."""
    bare = " ".join(word for word in name.split() if word.lower() not in _PREPOSITIONS)
    return (name, bare, *(slug(form).replace("_", " ") for form in (name, name.replace("ё", "е"))))


@lru_cache(maxsize=1)
def _names() -> Tuple[Tuple[Tuple[str, ...], str, FrozenSet[str]], ...]:
    """``(основы имени без рода, name записи, основы всех слов о песне)`` по каждому имени."""
    out: Dict[Tuple[Tuple[str, ...], str], FrozenSet[str]] = {}
    for song in songs():
        names = [_bases(form) for name in song["names"] for form in _spelled(name)]
        nearby = (song["words"], song["artist"], *song.get("from", ()))
        about = _SERVICE.union(chain(*names, *map(_bases, nearby)))
        for words in names:
            out[words[_start(words[:-1]):], slug(song["names"][0])] = about
    return tuple((key, song, about) for (key, song), about in out.items())


def _at(said: Tuple[str, ...], key: Tuple[str, ...]) -> Optional[int]:
    """Где слова ``key`` стоят в ``said`` подряд; нигде — ``None``."""
    size = len(key)
    return next((at for at in range(len(said) - size + 1) if said[at:at + size] == key), None)


def _called(said: Tuple[str, ...], key: Tuple[str, ...], about: FrozenSet[str]) -> bool:
    """Заказ ``said`` называет песню именем ``key``; ``about`` — слова о ней. «Танец» перед именем — тоже о ней,
    когда она танец («танец «Яблочко»»)."""
    at = _at(said, key)
    if at is None or not about.issuperset(_FORMS.intersection(said[:at])):
        return False
    after = said[at + 1:] if len(key) == 1 else ()
    return about.issuperset(said[_start(said[:at]):at] + after)


def _half(text: str) -> FrozenSet[str]:
    """Песни, у которых заказ — половина имени или больше. Слов в нём не меньше двух, и не одни короткие: «всё равно»
    — не имя."""
    said = _bases(text)
    start = _start(said[:-1])
    part = said[start:]
    if len(part) < 2 or all(len(word) < 6 for _before, word in _words(text)[start:]):
        return frozenset()
    return frozenset(song for key, song, _about in _names()
                     if len(key) <= 2 * len(part) and _at(key, part) is not None)


@lru_cache(maxsize=256)
def named(text: str) -> str:
    """``name`` записи песни, которую называет ``text``; не называет или подошли две — «»."""
    said = _bases(text)
    words = {song: len(about.intersection(said)) for key, song, about in _names() if _called(said, key, about)}
    most = max(words.values(), default=0)
    found = [song for song, count in words.items() if count == most] or list(_half(text))
    return found[0] if len(found) == 1 else ""


def held(library: Any, name: str) -> Optional[Dict[str, Any]]:
    """Запись песни ``name``; у библиотеки её нет (свой архив) — ``None``."""
    record = library.get(name) if name and library is not None else None
    return record if isinstance(record, dict) and record.get("name") == name else None


def ru_song(library: Any, work: str) -> Optional[Dict[str, Any]]:
    """Запись русской песни, которую называет заказ ``work``; не песня — ``None``."""
    return held(library, named(work))
