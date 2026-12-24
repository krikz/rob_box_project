"""Слова записей архива RTTTL в памяти: отбор кандидатов поиска без просмотра базы (#3609).

Заказ одной пьесы отбирает записи «слово стоит в названии» 8–15 раз (части названия, варианты написания), и каждый
``LIKE`` по пяти столбцам просматривал всю таблицу вместе с нотами: на Sound Pi «В пещере горного короля» искалась
643 мс (23.12.2026). Здесь лежат только название, исполнитель, имена и теги записей в нижнем регистре — ноты остаются
в базе и читаются по ``id`` найденных.

Слова запроса — латиница и цифры (``rtttl_library._tokens``), к нижнему регистру поля приводит сам SQLite, поэтому
«слово — подстрока строки» здесь то же, что было ``lower(поле) LIKE '%слово%'``.

Короткому слову подстроки мало («dre» стоит в «Dream»): заказ, где названо всё («доктор дре стил»), ищет
:meth:`ArchiveNames.naming` — целыми словами названия и исполнителя.
"""

from __future__ import annotations

import json
import sqlite3
from typing import Dict, FrozenSet, Iterable, List, Sequence, Tuple

__all__ = ["ArchiveNames"]

#: Поля — через перевод строки: слово запроса не склеится из конца одного поля и начала другого.
_NAMES = (
    "SELECT id, lower(name) || char(10) || lower(title) || char(10) || lower(artist) || char(10) || lower(rtttl_name), "
    "lower(tags) FROM rtttl_melodies ORDER BY id"
)
_ROWS = (
    "SELECT id, name, title, artist, source, tags, rtttl_name, rtttl FROM rtttl_melodies "
    "WHERE id IN (SELECT value FROM json_each(?))"
)
#: Сколько слов помнить с их записями: слова одного заказа повторяются от части названия к части.
_WORDS_KEPT = 256


def _words(text: str) -> FrozenSet[str]:
    """Слова текста: разделитель — всё, кроме букв и цифр («Still D.R.E.» — still, d, r, e)."""
    return frozenset("".join(ch if ch.isalnum() else " " for ch in text).split())


def _letters(name: str) -> str:
    """Имя слитно, одними буквами и цифрами: «Dr. Dre» и «DR Dre» — одно имя, как «R.E.M.» и «REM»."""
    return "".join(ch for ch in name.lower() if ch.isalnum())


def _named(names: str, words: Sequence[Sequence[FrozenSet[str]]]) -> bool:
    """В названии и исполнителе записи (строка :data:`_NAMES`) стоит каждое слово — хотя бы одним написанием."""
    title_artist = _words(" ".join(names.split("\n")[1:3]))
    return all(any(spelling and spelling <= title_artist for spelling in spellings) for spellings in words)


class ArchiveNames:
    """Опознавательные строки записей архива. Замок держит вызывающий (``RtttlLibrary._lock``)."""

    def __init__(self) -> None:
        self._stamp: Tuple[int, int] = (-1, -1)
        self._names: List[Tuple[int, str, str]] = []
        self._found: Dict[str, FrozenSet[int]] = {}
        self._artists: Dict[str, int] = {}

    def _fresh(self, conn: sqlite3.Connection) -> List[Tuple[int, str, str]]:
        """``(id, имена, теги)`` записей; перечитываются, если базу меняли — этим соединением или чужим."""
        stamp = (conn.execute("PRAGMA data_version").fetchone()[0], conn.total_changes)
        if stamp != self._stamp:
            self._names = [tuple(row) for row in conn.execute(_NAMES)]
            self._found = {}
            self._artists = {}
            self._stamp = stamp
        return self._names

    def _having(self, conn: sqlite3.Connection, token: str) -> FrozenSet[int]:
        """``id`` записей, где слово стоит в названии, исполнителе, именах или тегах."""
        records = self._fresh(conn)
        if token not in self._found:
            if len(self._found) >= _WORDS_KEPT:
                self._found.clear()
            self._found[token] = frozenset(rowid for rowid, names, tags in records if token in names or token in tags)
        return self._found[token]

    def rows(self, conn: sqlite3.Connection, tokens: Sequence[str], cap: int) -> List[sqlite3.Row]:
        """Кандидаты поиска: записи, где встретились все слова (их несколько), — без предела, затем те, где встретилось
        хотя бы одно, — первые ``cap``; и те и другие по порядку ``id`` (#2941)."""
        having = [self._having(conn, token) for token in tokens]
        every = sorted(frozenset.intersection(*having)) if len(having) > 1 else []
        some = sorted(frozenset().union(*having))[:cap]
        return self._read(conn, dict.fromkeys(every + some))

    def _read(self, conn: sqlite3.Connection, ids: Iterable[int]) -> List[sqlite3.Row]:
        """Записи по ``id``, в том же порядке."""
        order = list(ids)
        by_id = {row["id"]: row for row in conn.execute(_ROWS, (json.dumps(order),))}
        return [by_id[rowid] for rowid in order]

    def naming(self, conn: sqlite3.Connection, words: Sequence[Sequence[str]]) -> List[sqlite3.Row]:
        """Записи, у которых в названии и исполнителе стоит каждое из слов ``words`` — любым из своих написаний и
        целым словом: «dre» — не «Dream»; по порядку ``id``."""
        spelled = [[_words(spelling) for spelling in spellings] for spellings in words]
        if not spelled:
            return []
        near = frozenset.intersection(*(self._near(conn, spellings) for spellings in spelled))
        return self._read(conn, (rowid for rowid, names, _tags in self._fresh(conn)
                                 if rowid in near and _named(names, spelled)))

    def _near(self, conn: sqlite3.Connection, spellings: Iterable[FrozenSet[str]]) -> FrozenSet[int]:
        """``id`` записей, где слово встретилось подстрокой в любом из написаний (написание из слов — все они)."""
        return frozenset().union(*(frozenset.intersection(*(self._having(conn, word) for word in spelling))
                                   for spelling in spellings if spelling))

    def artist(self, conn: sqlite3.Connection, name: str) -> str:
        """Исполнитель, чьё имя — ровно ``name`` (:func:`_letters`), как он записан в архиве; нет такого — «»."""
        records = self._fresh(conn)
        if not self._artists:
            self._artists = {_letters(names.split("\n")[2]): rowid for rowid, names, _tags in reversed(records)}
        rowid = self._artists.get(_letters(name))
        return "" if rowid is None else str(self._read(conn, (rowid,))[0]["artist"])

    def count(self, conn: sqlite3.Connection, token: str) -> int:
        """В скольких записях слово стоит в названии, исполнителе или именах (теги не в счёт)."""
        return sum(token in names for _rowid, names, _tags in self._fresh(conn))
