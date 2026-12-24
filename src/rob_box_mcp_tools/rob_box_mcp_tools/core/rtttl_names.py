"""Слова записей архива RTTTL в памяти: отбор кандидатов поиска без просмотра базы (#3609).

Заказ одной пьесы отбирает записи «слово стоит в названии» 8–15 раз (части названия, варианты написания), и каждый
``LIKE`` по пяти столбцам просматривал всю таблицу вместе с нотами: на Sound Pi «В пещере горного короля» искалась
643 мс (23.12.2026). Здесь лежат только название, исполнитель, имена и теги записей в нижнем регистре — ноты остаются
в базе и читаются по ``id`` найденных.

Слова запроса — латиница и цифры (``rtttl_library._tokens``), к нижнему регистру поля приводит сам SQLite, поэтому
«слово — подстрока строки» здесь то же, что было ``lower(поле) LIKE '%слово%'``.
"""

from __future__ import annotations

import json
import sqlite3
from typing import Dict, FrozenSet, List, Sequence, Tuple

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


class ArchiveNames:
    """Опознавательные строки записей архива. Замок держит вызывающий (``RtttlLibrary._lock``)."""

    def __init__(self) -> None:
        self._stamp: Tuple[int, int] = (-1, -1)
        self._names: List[Tuple[int, str, str]] = []
        self._found: Dict[str, FrozenSet[int]] = {}

    def _fresh(self, conn: sqlite3.Connection) -> List[Tuple[int, str, str]]:
        """``(id, имена, теги)`` записей; перечитываются, если базу меняли — этим соединением или чужим."""
        stamp = (conn.execute("PRAGMA data_version").fetchone()[0], conn.total_changes)
        if stamp != self._stamp:
            self._names = [tuple(row) for row in conn.execute(_NAMES)]
            self._found = {}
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
        order = list(dict.fromkeys(every + some))
        by_id = {row["id"]: row for row in conn.execute(_ROWS, (json.dumps(order),))}
        return [by_id[rowid] for rowid in order]

    def count(self, conn: sqlite3.Connection, token: str) -> int:
        """В скольких записях слово стоит в названии, исполнителе или именах (теги не в счёт)."""
        return sum(token in names for _rowid, names, _tags in self._fresh(conn))
