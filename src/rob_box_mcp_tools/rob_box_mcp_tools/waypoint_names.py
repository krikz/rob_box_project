"""Какую точку реестра назвал человек: «в столовую» - это «столовая» (#5705).

``navigate_to_waypoint`` искал точку по точному имени. Человек называет место в падеже и с предлогом («едь в
столовую», «к лестнице», «в аудиторию 101»); модель передаёт слово как услышала, и робот отвечал «Не знаю точку
столовую» при живой точке «столовая».

Сопоставление - по форме слова, без словаря. Два слова - одно и то же, если у них общее начало не короче трёх букв,
а дальше у обоих только окончание из списка: «столов|ая» и «столов|ую», «лестниц|а» и «лестниц|ей», «холл|» и
«холл|е». Беглая гласная учтена: «конец» - «конца», «санузел» - «санузла», «огонёк» - «огонька». Слова с цифрой
сравниваются только точно: «аудитория 103» не станет «аудиторией 101».

Подошли две точки или ни одной - не выбрана никакая: ехать «куда-нибудь» робот не должен. Удаление и сохранение
точек этим модулем не пользуются: там нужна точность имени.
"""

from __future__ import annotations

import os
import re
from typing import Iterable, Iterator, List, NamedTuple, Optional, Sequence, Tuple

#: Слова перед именем, которые именем не являются: предлог и само слово «точка».
LEAD_WORDS = frozenset({
    "в", "во", "к", "ко", "на", "до", "у",
    "точка", "точку", "точке", "точки", "точкой", "место", "места", "месту",
})
#: Связка перед номером: «аудитория номер 101».
FILLERS = frozenset({"номер", "номера", "номером"})
#: Окончания существительных и прилагательных; пустое - слово в исходной форме.
ENDINGS = frozenset({
    "",
    "а", "я", "у", "ю", "ы", "и", "е", "о", "ь", "й",
    "ая", "яя", "ую", "юю", "ой", "ей", "ою", "ею", "ом", "ем", "ам", "ям", "ах", "ях", "ов", "ев",
    "ий", "ый", "ое", "ее", "ые", "ие", "ью",
    "ами", "ями", "ого", "его", "ому", "ему", "ыми", "ими",
})
#: Прилагательное в творительном и во множественном («тёмн|ым», «рыж|их») сходится только с именительным
#: прилагательного («тёмн|ый»): в общем списке окончаний «Макс|им» стал бы «Максом».
_ADJECTIVE_OBLIQUE = frozenset({"ым", "им", "ых", "их"})
_ADJECTIVE_NAMING = frozenset({"ый", "ий", "ой", "ая", "яя", "ое", "ее", "ые", "ие"})
#: Короче общего начала слова не сравниваются: «зал» и «зола» - разные слова.
MIN_COMMON = 3
_NOT_CONSONANT = frozenset("аеиоуыэюяьъй")
_WORD = re.compile(r"[0-9a-zа-я]+")


class Match(NamedTuple):
    """Итог сопоставления: имя точки реестра или ``None``; ``candidates`` - если подошли несколько."""

    name: Optional[str]
    candidates: Tuple[str, ...] = ()


def tokens(text: str) -> Tuple[str, ...]:
    """Слова имени: без регистра, «ё» как «е», знаки и дефисы - разделители."""
    return tuple(_WORD.findall((text or "").casefold().replace("ё", "е")))


def _forms(word: str) -> Iterator[str]:
    """Слово и оно же без беглой гласной: «конец» - «конц», «санузел» - «санузл». На месте беглой «е» («ё») бывает
    мягкий знак: «огонёк» - «огоньк», «палец» - «пальц»."""
    yield word
    if len(word) >= 4 and word[-2] in "ео" and word[-1] not in _NOT_CONSONANT and word[-3] not in _NOT_CONSONANT:
        yield word[:-2] + word[-1]
        if word[-2] == "е":
            yield word[:-2] + "ь" + word[-1]


def _numbered(word: str) -> bool:
    """В слове есть цифра: номер («101», «201а») - у него нет падежей."""
    return any(char.isdigit() for char in word)


def _same_ending(one: str, other: str) -> bool:
    """Оба хвоста - окончания, и одно слово может кончаться и так, и так."""
    if one in ENDINGS and other in ENDINGS:
        return True
    return (one in _ADJECTIVE_OBLIQUE and other in _ADJECTIVE_NAMING
            or one in _ADJECTIVE_NAMING and other in _ADJECTIVE_OBLIQUE)


def same_word(left: str, right: str) -> bool:
    """Одно слово в разных падежах. Слова с цифрой - только точное совпадение."""
    if left == right:
        return True
    if _numbered(left) or _numbered(right):
        return False
    for one in _forms(left):
        for other in _forms(right):
            common = len(os.path.commonprefix([one, other]))
            # Общее начало может захватить часть окончаний («больш|ой» и «больш|ому» сходятся на «большо»).
            if any(_same_ending(one[cut:], other[cut:]) for cut in range(common, MIN_COMMON - 1, -1)):
                return True
    return False


def _fits(said: Sequence[str], name: Sequence[str]) -> bool:
    """Каждому сказанному слову нашлось своё слово имени (порядок не важен)."""
    if not said:
        return True
    head, rest = said[0], said[1:]
    return any(
        same_word(head, word) and _fits(rest, name[:index] + name[index + 1:])
        for index, word in enumerate(name)
    )


def _said_variants(said: Tuple[str, ...]) -> List[Tuple[str, ...]]:
    """Сказанное как есть, затем без слов перед именем - по одному («к точке сбора» - «точке сбора» - «сбора»)."""
    variants: List[Tuple[str, ...]] = []
    current = said
    while True:
        for candidate in (current, tuple(word for word in current if word not in FILLERS)):
            if candidate and candidate not in variants:
                variants.append(candidate)
        if len(current) < 2 or current[0] not in LEAD_WORDS:
            return variants
        current = current[1:]


def _exact(variants: Sequence[Tuple[str, ...]], named: Sequence[Tuple[str, Tuple[str, ...]]]) -> Optional[str]:
    """Точка, названная слово в слово."""
    for variant in variants:
        for name, words in named:
            if words == variant:
                return name
    return None


def _by_form(
    variants: Sequence[Tuple[str, ...]], named: Sequence[Tuple[str, Tuple[str, ...]]], whole: bool
) -> Optional[Match]:
    """Те же слова в других падежах и в любом порядке; ``whole=False`` - сказана часть имени с номером («в 101»)."""
    for variant in variants:
        if not whole and not any(_numbered(word) for word in variant):
            continue
        fitting = tuple(
            name for name, words in named if (not whole or len(words) == len(variant)) and _fits(variant, words)
        )
        if fitting:
            return Match(fitting[0]) if len(fitting) == 1 else Match(None, fitting)
    return None


def resolve(spoken: str, names: Iterable[str]) -> Match:
    """Точка реестра, которую назвал человек.

    Порядок: имя слово в слово; те же слова в других падежах и в любом порядке; номер, который есть у одной точки
    («в 101» - «аудитория 101»). На каждом шаге одна подошедшая точка - ответ, несколько - отказ с перечнем.
    """
    named = [(name, tokens(name)) for name in names if tokens(name)]
    variants = _said_variants(tokens(spoken))
    exact = _exact(variants, named)
    if exact is not None:
        return Match(exact)
    return _by_form(variants, named, whole=True) or _by_form(variants, named, whole=False) or Match(None)
