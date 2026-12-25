"""Кто это написал или спел: как автора пишут каталоги и как его зовут люди."""

from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path

from melody_pack.names import words_of

#: ``слова, без которых это не он; то же иначе : слова, что бывают рядом | как зовут; как ещё``.
PEOPLE_FILE = Path(__file__).with_name("people.txt")
#: Между соавторами: «Bach/Gounod», «Peter Kay & Tony Christie».
_BETWEEN = re.compile(r"[/,;&+]|\s[-–]\s|\b(?:and|feat|ft|vs|with)\b\.?", re.I)


@dataclass(frozen=True)
class Person:
    """Строка ``people.txt``."""

    spelled: tuple  # наборы слов: любого хватит, чтобы узнать человека
    beside: frozenset  # слова, которые бывают рядом
    names: tuple

    def is_he(self, words: set) -> bool:
        """Лишнее слово — уже кто-то другой: «J. S. Bach» — это Бах, а «C. P. E. Bach» — нет."""
        extra = self.beside | {word[0] for word in self.beside} | {"the"}
        return any(must <= words and words - must <= extra for must in self.spelled)


def people_of(path: Path = PEOPLE_FILE) -> list:
    """Таблица авторов. Строка с «#» — заметка."""
    out = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.strip() and not line.startswith("#"):
            who, names = line.split("|")
            must, _colon, beside = who.partition(":")
            spelled = tuple(frozenset(words_of(one)) for one in must.split(";"))
            names = tuple(name.strip() for name in names.split(";"))
            out.append(Person(spelled, frozenset(words_of(beside)), names))
    return out


def called(author: str, people: list) -> list:
    """Имена, которыми просят этого автора: как он записан и как его ещё зовут. Соавторов узнаём и поодиночке."""
    heard = [set(words_of(one)) for one in dict.fromkeys((author, *_BETWEEN.split(author)))]
    known = (name for words in heard for one in people if words and one.is_he(words) for name in one.names)
    return list(dict.fromkeys(filter(None, (author, *known))))


def same_person(ours, author: str, people: list) -> bool:
    """Назван ли среди наших авторов ``ours`` тот, кого назвал каталог."""
    theirs = called(author, people)
    mine = [name for one in ours for name in called(one, people)]
    words = {word for name in mine for word in words_of(name) if len(word) > 3}
    return bool(set(mine) & set(theirs) or words & {word for name in theirs for word in words_of(name)})
