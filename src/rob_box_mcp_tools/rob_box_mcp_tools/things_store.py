#!/usr/bin/env python3
"""things_store.py - что где лежит: рюкзак, коробка, инструмент (#7610).

Пишет обход (``tools.patrol``): на каждом месте зрение перечисляет вещи (``rob_box_perception.room_look``). Читает
``map_items``: «где мой рюкзак?». Лежит в базе реестра карт и точек, как журнал встреч: у стенда HIL она своя.
"""

from __future__ import annotations

import sqlite3
import time
from contextlib import closing, contextmanager
from typing import Any, Callable, Dict, Iterable, Iterator, List, Mapping, Optional

from rob_box_core.tools_db import waypoint_db_path

TABLE = "seen_things"
#: Месяц: дольше вещи на месте не лежат.
KEEP_S = 30 * 86400.0
#: О вещи: как зовётся, цвет и примета, где лежит и ``id`` снимка в архиве наблюдений.
FIELDS = ("name", "look", "place", "photo")

_DDL = f"""
CREATE TABLE IF NOT EXISTS {TABLE} (t REAL NOT NULL, room TEXT NOT NULL, {", ".join(f"{field} TEXT NOT NULL" for field in FIELDS)});
"""


class ThingsStore:
    """Журнал вещей. Базу открывает каждый вызов: узел с тулами создаётся и там, где её нет (CI)."""

    def __init__(self, db_path: Optional[str] = None, clock: Callable[[], float] = time.time) -> None:
        self._db_path = db_path
        self._clock = clock

    @contextmanager
    def _open(self) -> Iterator[sqlite3.Connection]:
        with closing(sqlite3.connect(self._db_path or waypoint_db_path(), timeout=5.0)) as conn, conn:
            conn.row_factory = sqlite3.Row
            conn.execute(_DDL)
            yield conn

    def add(self, room: str, things: Iterable[Mapping[str, str]]) -> None:
        """Записать, что лежит в ``room``, и забыть старое."""
        now = self._clock()
        rows = [(now, room, *(thing[field] for field in FIELDS)) for thing in things]
        with self._open() as conn:
            conn.executemany(f"INSERT INTO {TABLE} VALUES ({', '.join('?' * (len(FIELDS) + 2))})", rows)
            conn.execute(f"DELETE FROM {TABLE} WHERE t < ?", (now - KEEP_S,))

    def seen(self) -> List[Dict[str, Any]]:
        """Всё, что помним, свежее первым."""
        with self._open() as conn:
            return [dict(row) for row in conn.execute(f"SELECT * FROM {TABLE} ORDER BY t DESC, rowid")]
