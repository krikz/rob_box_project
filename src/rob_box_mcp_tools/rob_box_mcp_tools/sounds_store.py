#!/usr/bin/env python3
"""sounds_store.py - журнал звуков: где, когда и насколько громко было вокруг робота (#7608).

Строка - минута на одном месте: средняя громкость, самое тихое и самое громкое в ней, откуда шло и что узнал по имени.
Самого звука нет.

База своя, ``sounds.db`` рядом с реестром карт и точек: за :data:`KEEP_DAYS` набирается 170 тысяч строк, а реестр
маленький, и копируют его целиком. Каталог общий, поэтому у стенда HIL журнал свой, как и реестр. ``map_id`` активной
карты - из реестра: место без карты бессмысленно.
"""

from __future__ import annotations

import json
import sqlite3
import threading
from contextlib import closing, contextmanager
from pathlib import Path
from typing import Any, Dict, Iterator, List, Optional

from rob_box_core.tools_db import waypoint_db_path

from rob_box_mcp_tools.sightings_store import registry_map_id

FILE_NAME = "sounds.db"
TABLE = "sounds"
#: Столько дней держим журнал: хватает сравнить этот месяц с прошлыми.
KEEP_DAYS = 120
_DAY_S = 86400.0

COLUMNS = (
    "map_id", "t_start", "t_end", "clips", "robot_x", "robot_y", "robot_yaw", "level_dba", "quiet_dba", "loud_dba", "own_known", "sectors",
    "sounds",
)
#: Эти колонки - JSON.
_LISTS = ("sectors", "sounds")

_DDL = f"""
CREATE TABLE IF NOT EXISTS {TABLE} (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    map_id TEXT NOT NULL,
    t_start REAL NOT NULL,
    t_end REAL NOT NULL,
    clips INTEGER NOT NULL,
    robot_x REAL NOT NULL,
    robot_y REAL NOT NULL,
    robot_yaw REAL NOT NULL,
    level_dba REAL NOT NULL,
    quiet_dba REAL NOT NULL,
    loud_dba REAL NOT NULL,
    own_known INTEGER NOT NULL,
    sectors TEXT NOT NULL,
    sounds TEXT NOT NULL
);
CREATE INDEX IF NOT EXISTS idx_{TABLE}_time ON {TABLE}(map_id, t_end);
"""


class SoundsStore:
    """Журнал звуков. ``registry_path`` - база реестра карт и точек; журнал лежит рядом с ней."""

    def __init__(self, registry_path: Optional[str] = None, keep_days: float = KEEP_DAYS) -> None:
        self.registry_path = registry_path or waypoint_db_path()
        self.db_path = str(Path(self.registry_path).with_name(FILE_NAME))
        self.keep_s = float(keep_days) * _DAY_S
        self._lock = threading.Lock()
        with self._connect() as conn:
            conn.executescript(_DDL)

    @contextmanager
    def _connect(self) -> Iterator[sqlite3.Connection]:
        """Соединение на вызов, под замком: запись закрепить, файл закрыть (почему - ``SightingsStore._connect``)."""
        with self._lock, closing(sqlite3.connect(self.db_path, timeout=5.0)) as conn, conn:
            conn.row_factory = sqlite3.Row
            yield conn

    def active_map_id(self) -> Optional[str]:
        """``map_id`` активной карты реестра; нет реестра или карты - ``None``."""
        if not Path(self.registry_path).exists():
            return None
        with closing(sqlite3.connect(self.registry_path, timeout=5.0)) as conn:
            return registry_map_id(conn)

    def add(self, map_id: str, row: Dict[str, Any]) -> None:
        """Записать минуту и забыть то, что старше срока."""
        packed = {**row, **{column: json.dumps(row[column], ensure_ascii=False) for column in _LISTS}}
        values = [map_id, *(packed[column] for column in COLUMNS[1:])]
        with self._connect() as conn:
            conn.execute(f"INSERT INTO {TABLE} ({', '.join(COLUMNS)}) VALUES ({', '.join('?' for _ in COLUMNS)})", values)
            conn.execute(f"DELETE FROM {TABLE} WHERE t_end < ?", (float(row["t_end"]) - self.keep_s,))

    def minutes(self, map_id: str, since: float, until: float) -> List[Dict[str, Any]]:
        """Минуты карты за промежуток, старые первыми."""
        with self._connect() as conn:
            rows = conn.execute(
                f"SELECT {', '.join(COLUMNS)} FROM {TABLE} WHERE map_id = ? AND t_end >= ? AND t_end < ? ORDER BY t_end",
                (map_id, float(since), float(until)),
            ).fetchall()
        return [{**dict(row), **{column: json.loads(row[column]) for column in _LISTS}} for row in rows]
