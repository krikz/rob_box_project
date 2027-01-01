#!/usr/bin/env python3
"""sightings_store.py - журнал встреч («кто, где, когда») в базе реестра карт и точек (``waypoint_db_path``).

Почему в той же базе, что точки: координаты встречи имеют смысл только в кадре своей карты - строка несёт ``map_id``
активной карты реестра, как точка. Стенд HIL пересоздаёт ``voice-assistant`` со своим реестром
(``WAYPOINT_DB_PATH=/data/hil/...``, #4392) - люди симулятора в боевой журнал не попадают сами собой.

Таблицу создаёт сам владелец (``CREATE TABLE IF NOT EXISTS``), как ``WaypointStore`` - свои колонки: потока
миграций ядра журнал не трогает. Хранится не больше ``keep_per_person`` встреч на человека и карту (старые - удаляются
при записи). Потокобезопасно: каждый вызов под замком, соединение на вызов.
"""

from __future__ import annotations

import sqlite3
import threading
import time
from contextlib import closing, contextmanager
from typing import Dict, Iterable, Iterator, List, Optional

from rob_box_core.tools_db import waypoint_db_path

TABLE = "face_sightings"
#: Сколько встреч держим на человека и карту.
KEEP_PER_PERSON = 300

_COLUMNS = (
    "map_id", "person_id", "t_start", "t_end", "samples", "robot_x", "robot_y", "robot_yaw",
    "person_x", "person_y", "person_source", "max_face_px", "similarity",
)

_DDL = f"""
CREATE TABLE IF NOT EXISTS {TABLE} (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    map_id TEXT NOT NULL,
    person_id TEXT NOT NULL,
    t_start REAL NOT NULL,
    t_end REAL NOT NULL,
    samples INTEGER NOT NULL,
    robot_x REAL,
    robot_y REAL,
    robot_yaw REAL,
    person_x REAL,
    person_y REAL,
    person_source TEXT,
    max_face_px REAL,
    similarity REAL,
    created_at REAL NOT NULL
);
CREATE INDEX IF NOT EXISTS idx_{TABLE}_person ON {TABLE}(map_id, person_id, t_end);
"""


def registry_map_id(conn: sqlite3.Connection) -> Optional[str]:
    """``map_id`` активной карты реестра (таблица ``maps`` ``WaypointStore``); нет таблицы или карты - ``None``."""
    try:
        row = conn.execute("SELECT map_id FROM maps WHERE is_active = 1 ORDER BY created_at DESC LIMIT 1").fetchone()
    except sqlite3.Error:
        return None
    return None if row is None else str(row[0])


class SightingsStore:
    """Журнал встреч на файле реестра карт и точек."""

    def __init__(self, db_path: Optional[str] = None, keep_per_person: int = KEEP_PER_PERSON) -> None:
        self.db_path = db_path or waypoint_db_path()
        self.keep_per_person = int(keep_per_person)
        self._lock = threading.Lock()
        with self._connect() as conn:
            conn.executescript(_DDL)

    @contextmanager
    def _connect(self) -> Iterator[sqlite3.Connection]:
        """Соединение на вызов, под замком: запись закрепить, файл закрыть.

        ``with sqlite3.connect(...)`` только закрепляет. Закрытие доставалось сборщику мусора, тот не успевал: за 15 часов
        узел набрал 1024 открытых файла базы и упал (30.12.2026).
        """
        with self._lock, closing(sqlite3.connect(self.db_path, timeout=5.0)) as conn, conn:
            conn.row_factory = sqlite3.Row
            yield conn

    def active_map_id(self) -> Optional[str]:
        """``map_id`` активной карты реестра; нет таблицы или карты - ``None``."""
        with self._connect() as conn:
            return registry_map_id(conn)

    def add(self, map_id: str, row: Dict[str, object], now: Optional[float] = None) -> int:
        """Записать встречу (строка :meth:`rob_box_mcp_tools.core.sightings.Visit.summary`); вернуть её ``id``."""
        values = [map_id] + [row.get(column) for column in _COLUMNS[1:]]
        created = time.time() if now is None else float(now)
        placeholders = ", ".join("?" for _ in range(len(_COLUMNS) + 1))
        with self._connect() as conn:
            cursor = conn.execute(
                f"INSERT INTO {TABLE} ({', '.join(_COLUMNS)}, created_at) VALUES ({placeholders})",
                values + [created],
            )
            new_id = int(cursor.lastrowid)
            conn.execute(
                f"DELETE FROM {TABLE} WHERE map_id = ? AND person_id = ? AND id NOT IN ("
                f"SELECT id FROM {TABLE} WHERE map_id = ? AND person_id = ? ORDER BY t_end DESC LIMIT ?)",
                (map_id, row.get("person_id"), map_id, row.get("person_id"), self.keep_per_person),
            )
        return new_id

    def visits(self, map_id: str, person_ids: Iterable[str]) -> List[Dict[str, object]]:
        """Встречи этих людей на карте, свежие первыми. ``person_ids`` - полные id или префиксы (8 знаков)."""
        ids = [str(pid) for pid in person_ids if pid]
        if not ids:
            return []
        clauses = " OR ".join("person_id LIKE ?" for _ in ids)
        params = [map_id] + [f"{pid}%" for pid in ids]
        with self._connect() as conn:
            rows = conn.execute(
                f"SELECT * FROM {TABLE} WHERE map_id = ? AND ({clauses}) ORDER BY t_end DESC", params
            ).fetchall()
        return [dict(row) for row in rows]

    def forget(self, person_ids: Iterable[str]) -> int:
        """«Забудь меня» (ADR-0123 §11): стереть встречи этих людей на всех картах; сколько их было. Id - полные; строки
        под коротким id (8 знаков) - тоже их."""
        full = [str(pid) for pid in person_ids if pid]
        if not full:
            return 0
        ids = [*full, *(pid[:8] for pid in full)]
        with self._connect() as conn:
            places = ", ".join("?" for _ in ids)
            return int(conn.execute(f"DELETE FROM {TABLE} WHERE person_id IN ({places})", ids).rowcount)

    def count(self, map_id: Optional[str] = None) -> int:
        with self._connect() as conn:
            if map_id is None:
                return int(conn.execute(f"SELECT COUNT(*) FROM {TABLE}").fetchone()[0])
            return int(conn.execute(f"SELECT COUNT(*) FROM {TABLE} WHERE map_id = ?", (map_id,)).fetchone()[0])
