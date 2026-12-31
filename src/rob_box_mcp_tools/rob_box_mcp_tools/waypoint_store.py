#!/usr/bin/env python3
"""
waypoint_store.py — SQLite-backed CRUD for named waypoints, scoped per map.

Reuses the same database file as VoiceMemory (the tools DB, path from
``rob_box_core.tools_db.waypoint_db_path``: the tools DB unless ``WAYPOINT_DB_PATH``
moves the map/waypoint registry to its own file — HIL, #4371/#4392).
Migration ``003_waypoints.sql`` is applied idempotently on first init.

Кадр точки (#4390): колонка ``waypoints.frame_id`` — в каком кадре TF записаны
``x, y, theta`` (``save_waypoint`` пишет ``map`` из TF ``map ← base_footprint``).
В DDL 003 её нет: на существующей БД её добавляет
:meth:`WaypointStore._ensure_frame_id_column` (``ALTER TABLE ... ADD COLUMN``,
идемпотентно). Строки, записанные до этого, получают ``NULL`` — кадр
неизвестен (их писали из ``/odom``); данные не переписываются, трактовку
выбирает потребитель (``navigation.NavigateToWaypointTool``).

Путь базы карты (#4346): колонка ``maps.db_path``. В DDL 003 её тоже нет —
миграция уже на боевых БД, файл не правится. На существующей БД колонку
добавляет :meth:`WaypointStore._ensure_db_path_column` тем же
``ALTER TABLE``. Путь в строке значит одно: узел rtabmap открывал этот файл
под эту карту. Поэтому владелец путь из имени не считает — его передаёт
тот, кто загрузил базу (``tools.mapping``): :meth:`WaypointStore.create_map`
и :meth:`WaypointStore.set_map_db_path`. Один файл — одна строка: новая
запись пути снимает его с остальных строк (их геометрию в этом файле уже
заменила новая карта). ``NULL`` — файла у карты нет или он неизвестен;
значение не из ``map_places.is_map_db_path`` (старая раскладка
``/maps/<место>/rtabmap.db``, которую узел не открывал) читается как ``NULL``.

За что держится точка: колонка ``waypoints.holders`` — узлы графа rtabmap рядом и
место точки от каждого (``map_hold``). ``NULL`` — не держится: записана до
колонки или узел rtabmap не ответил.

NOT on ``/data/harness_voice.db`` (issue #2000 / ADR-0055): the dialogue
node's ``SQLiteVoiceMemory`` already creates its own ``waypoints`` table
there with an incompatible schema (``name`` PRIMARY KEY, no ``map_id``).
Pointing this class at that file would make ``CREATE TABLE IF NOT EXISTS``
a no-op against the wrong schema and every insert here would then fail
with "no such column: map_id". Deliberate, documented blocker — not an
oversight. See the ``sqlite_db_path`` comment in
``docker/sound/config/voice_assistant/dialogue_node.yaml`` and
``docs/adr/removed.md#0055-voice-memory-db-unify-with-harness``.

Thread-safe: every public method acquires ``self._lock``.

Usage (inside MCPServer)::

    store = WaypointStore()                    # waypoint_db_path()
    map_id = store.create_map("квартира")      # new mapping session
    store.save_waypoint("кухня", 2.0, 1.0, 0.0)
    store.list_waypoints()                     # → [{"name": "кухня", ...}]
    store.get_waypoint("кухня")                # → {"name": ..., "x": ..., ...}
    store.delete_waypoint("кухня")             # → True
    store.clear_waypoints()                    # → count deleted
"""

import os
import sqlite3
import threading
import time
import uuid
from typing import Dict, List, Optional

from rob_box_core import migrations as core_migrations
from rob_box_core.tools_db import waypoint_db_path
from rob_box_mcp_tools.map_places import is_map_db_path

#: Схема карт и точек - шаг потока миграций ядра (данные пакета ``rob_box_core.migrations``, ADR-0167 Ш1а).
#: Раньше файл искался в корне чекаута (``parents[4]``), а на роботе его там не было - шла копия DDL в коде.
_MIGRATION_NAME = "003_waypoints.sql"


def map_name_key(name: Optional[str]) -> str:
    """Ключ сравнения имён карт: без пробелов по краям и без регистра (``lower()`` SQLite кириллицу не понижает)."""
    return (name or "").strip().casefold()


def _checked_db_path(db_path: object) -> Optional[str]:
    """Путь для ``maps.db_path``: база места или наследие, иначе ``None`` (``NULL``)."""
    return db_path if is_map_db_path(db_path) else None


def _map_row(row: sqlite3.Row) -> Dict:
    """Строка ``maps`` наружу. ``db_path`` — проверенный путь базы или ``None``."""
    return {
        "map_id": row["map_id"],
        "name": row["name"],
        "created_at": row["created_at"],
        "db_path": _checked_db_path(row["db_path"]),
    }


#: Колонка кадра точки (#4390); NULL — точка записана до неё, кадр неизвестен.
_FRAME_ID_COLUMN = "frame_id"
#: Колонка пути базы места (#4346); NULL — строка до колонки, путь неизвестен.
_DB_PATH_COLUMN = "db_path"
#: Колонка узлов, за которые держится точка (``map_hold``); NULL — не держится.
_HOLDERS_COLUMN = "holders"


class WaypointStore:
    """SQLite CRUD for maps and waypoints."""

    def __init__(self, db_path: Optional[str] = None) -> None:
        self._db_path = db_path or waypoint_db_path()
        self._lock = threading.Lock()

        # Ensure parent directory exists
        os.makedirs(os.path.dirname(self._db_path) or ".", exist_ok=True)

        self._conn = sqlite3.connect(self._db_path, check_same_thread=False)
        self._conn.execute("PRAGMA journal_mode=WAL")
        self._conn.execute("PRAGMA foreign_keys=ON")
        self._conn.row_factory = sqlite3.Row

        self._apply_migration()

    # ------------------------------------------------------------------
    # Migration
    # ------------------------------------------------------------------

    def _apply_migration(self) -> None:
        """Run 003_waypoints DDL (idempotent thanks to IF NOT EXISTS)."""
        ddl = core_migrations.script(_MIGRATION_NAME)

        with self._lock:
            cur = self._conn.cursor()
            cur.executescript(ddl)
            self._conn.commit()
        self._ensure_frame_id_column()
        self._ensure_db_path_column()
        self._ensure_column("waypoints", _HOLDERS_COLUMN)

    def _ensure_frame_id_column(self) -> None:
        """Добавить ``waypoints.frame_id`` (TEXT NULL), если её нет; старые строки не трогает."""
        self._ensure_column("waypoints", _FRAME_ID_COLUMN)

    def _ensure_db_path_column(self) -> None:
        """Добавить ``maps.db_path`` (TEXT NULL), если её нет; старые строки не трогает (#4346)."""
        self._ensure_column("maps", _DB_PATH_COLUMN)

    def _ensure_column(self, table: str, column: str) -> None:
        """``ALTER TABLE ... ADD COLUMN``, если колонки нет. Имена — константы модуля, не ввод."""
        with self._lock:
            columns = {
                row["name"] for row in self._conn.execute(f"PRAGMA table_info({table})")
            }
            if column not in columns:
                self._conn.execute(f"ALTER TABLE {table} ADD COLUMN {column} TEXT")
                self._conn.commit()

    # ------------------------------------------------------------------
    # Map management
    # ------------------------------------------------------------------

    def create_map(
        self, name: Optional[str] = None, db_path: Optional[str] = None
    ) -> str:
        """Create a new map entry and make it the active map.

        ``db_path`` — файл, который узел rtabmap открыл под эту карту (#4346):
        путь места или наследие. Не передан или не проходит
        :func:`rob_box_mcp_tools.map_places.is_map_db_path` — в колонку пишется
        ``NULL``; из имени путь не считается. Файл теперь принадлежит новой
        карте: у остальных строк этот путь снимается.

        Returns the generated ``map_id`` (UUID4 string).
        """
        map_id = str(uuid.uuid4())
        now = time.time()
        stored_path = _checked_db_path(db_path)

        with self._lock:
            cur = self._conn.cursor()
            # Deactivate all previous maps
            cur.execute("UPDATE maps SET is_active = 0 WHERE is_active = 1")
            if stored_path is not None:
                cur.execute("UPDATE maps SET db_path = NULL WHERE db_path = ?", (stored_path,))
            cur.execute(
                "INSERT INTO maps (map_id, name, created_at, is_active, db_path) VALUES (?, ?, ?, 1, ?)",
                (map_id, name, now, stored_path),
            )
            self._conn.commit()
        return map_id

    def set_active_map(self, map_id: str) -> bool:
        """Сделать карту ``map_id`` активной. ``False`` — такой строки нет, активная карта прежняя.

        Зовёт только тот, кто загрузил базу этой карты в узел rtabmap и убедился,
        что она загружена (``tools.mapping.LoadMapTool``, #4346): активная строка —
        место правды о том, какая карта в узле (#4392).
        """
        with self._lock:
            cur = self._conn.cursor()
            found = cur.execute("SELECT 1 FROM maps WHERE map_id = ?", (map_id,)).fetchone()
            if found is None:
                return False
            cur.execute("UPDATE maps SET is_active = 0 WHERE is_active = 1")
            cur.execute("UPDATE maps SET is_active = 1 WHERE map_id = ?", (map_id,))
            self._conn.commit()
        return True

    def set_map_db_path(self, map_id: str, db_path: str) -> bool:
        """Записать карте ``map_id`` её файл базы; у остальных строк этот путь снимается.

        ``False`` — путь не база места и не наследие, или строки ``map_id`` нет:
        ничего не изменено.
        """
        stored_path = _checked_db_path(db_path)
        if stored_path is None:
            return False
        with self._lock:
            cur = self._conn.cursor()
            found = cur.execute("SELECT 1 FROM maps WHERE map_id = ?", (map_id,)).fetchone()
            if found is None:
                return False
            cur.execute(
                "UPDATE maps SET db_path = NULL WHERE db_path = ? AND map_id != ?",
                (stored_path, map_id),
            )
            cur.execute("UPDATE maps SET db_path = ? WHERE map_id = ?", (stored_path, map_id))
            self._conn.commit()
        return True

    def get_active_map_id(self) -> Optional[str]:
        """Return the ``map_id`` of the current active map, or *None*."""
        with self._lock:
            row = self._conn.execute(
                "SELECT map_id FROM maps WHERE is_active = 1 LIMIT 1"
            ).fetchone()
        return row["map_id"] if row else None

    def get_active_map(self) -> Optional[Dict]:
        """Return full row for the active map, or *None*.

        ``db_path`` — файл базы этой карты или ``None``: у строк до колонки
        #4346 и у карт, чью базу тулы не открывали. Ключ есть всегда: чтение
        старой строки не падает и путь за неё не выдумывает.
        """
        with self._lock:
            row = self._conn.execute(
                "SELECT map_id, name, created_at, db_path FROM maps WHERE is_active = 1 LIMIT 1"
            ).fetchone()
        if row is None:
            return None
        return _map_row(row)

    def rename_map(self, map_id: str, name: str) -> bool:
        """Переименовать карту. ``db_path`` не меняется: файл базы остаётся за этой строкой (#4346)."""
        with self._lock:
            cur = self._conn.execute(
                "UPDATE maps SET name = ? WHERE map_id = ?", (name, map_id)
            )
            self._conn.commit()
        return cur.rowcount > 0

    def ensure_active_map(self) -> str:
        """Return active map_id, creating a default map if none exists."""
        map_id = self.get_active_map_id()
        if map_id is None:
            map_id = self.create_map(name="default")
        return map_id

    def delete_inactive_maps_by_name(self, name: str) -> int:
        """Удалить строки карт с именем ``name`` (без учёта регистра), кроме активной; их точки - каскадом.

        Активную карту так не удалить (#4392): она загружена в узел rtabmap, и без её строки неизвестно, что
        в узле. Файлы баз удалённых карт остаются на томе карт (#4346): он на другой Pi. Возвращает число
        удалённых строк (``0`` - таких неактивных карт нет).
        """
        wanted = map_name_key(name)
        if not wanted:
            return 0
        with self._lock:
            rows = self._conn.execute(
                "SELECT map_id, name FROM maps WHERE is_active = 0"
            ).fetchall()
            doomed = [r["map_id"] for r in rows if map_name_key(r["name"]) == wanted]
            cur = self._conn.cursor()
            for map_id in doomed:
                cur.execute("DELETE FROM waypoints WHERE map_id = ?", (map_id,))
                cur.execute("DELETE FROM maps WHERE map_id = ?", (map_id,))
            self._conn.commit()
        return len(doomed)

    def list_maps(self) -> list:
        """Return all maps ordered by creation time (newest first)."""
        with self._lock:
            rows = self._conn.execute(
                "SELECT map_id, name, created_at, is_active, db_path "
                "FROM maps ORDER BY created_at DESC, id DESC"
            ).fetchall()
        return [{**_map_row(r), "is_active": bool(r["is_active"])} for r in rows]

    # ------------------------------------------------------------------
    # Waypoint CRUD
    # ------------------------------------------------------------------

    def save_waypoint(
        self,
        name: str,
        x: float,
        y: float,
        theta: float = 0.0,
        frame_id: Optional[str] = None,
    ) -> bool:
        """Insert or update a waypoint on the active map.

        ``frame_id`` — кадр TF координат (#4390); ``None`` — неизвестен.
        Creates a default map if none is active.  Returns True on success.
        """
        map_id = self.ensure_active_map()
        now = time.time()
        name_lower = name.strip().lower()

        with self._lock:
            self._conn.execute(
                """
                INSERT INTO waypoints (map_id, name, x, y, theta, frame_id, created_at, updated_at)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?)
                ON CONFLICT(map_id, name) DO UPDATE SET
                    x = excluded.x,
                    y = excluded.y,
                    theta = excluded.theta,
                    frame_id = excluded.frame_id,
                    holders = NULL,
                    updated_at = excluded.updated_at
                """,
                (map_id, name_lower, x, y, theta, frame_id, now, now),
            )
            self._conn.commit()
        return True

    def get_waypoint(self, name: str) -> Optional[Dict]:
        """Look up a single waypoint by name on the active map.

        ``frame_id`` в ответе — кадр координат, ``None`` у точек до #4390.
        """
        map_id = self.get_active_map_id()
        if map_id is None:
            return None

        name_lower = name.strip().lower()
        with self._lock:
            row = self._conn.execute(
                "SELECT name, x, y, theta, frame_id FROM waypoints WHERE map_id = ? AND name = ?",
                (map_id, name_lower),
            ).fetchone()

        if row is None:
            return None
        return {
            "name": row["name"],
            "x": row["x"],
            "y": row["y"],
            "theta": row["theta"],
            "frame_id": row["frame_id"],
        }

    def list_waypoints(self) -> List[Dict]:
        """Return all waypoints for the active map, ordered by name."""
        map_id = self.get_active_map_id()
        if map_id is None:
            return []

        with self._lock:
            rows = self._conn.execute(
                "SELECT name, x, y, theta FROM waypoints WHERE map_id = ? ORDER BY name",
                (map_id,),
            ).fetchall()

        return [
            {"name": r["name"], "x": r["x"], "y": r["y"], "theta": r["theta"]}
            for r in rows
        ]

    def hold_waypoint(self, name: str, x: float, y: float, holders: str) -> bool:
        """Записать точке ``(x, y)``, за какие узлы графа она держится. ``False`` — её с тех пор переставили."""
        with self._lock:
            cur = self._conn.execute(
                "UPDATE waypoints SET holders = ? WHERE name = ? AND x = ? AND y = ? "
                "AND map_id = (SELECT map_id FROM maps WHERE is_active = 1 LIMIT 1)",
                (holders, name.strip().lower(), x, y),
            )
            self._conn.commit()
        return cur.rowcount > 0

    def held_waypoints(self) -> List[Dict]:
        """Точки активной карты, которые держатся за узлы графа: имя, место и ``holders``."""
        with self._lock:
            rows = self._conn.execute(
                "SELECT name, x, y, theta, holders FROM waypoints WHERE holders IS NOT NULL "
                "AND map_id = (SELECT map_id FROM maps WHERE is_active = 1 LIMIT 1) ORDER BY name"
            ).fetchall()
        return [dict(row) for row in rows]

    def move_waypoint(self, name: str, x: float, y: float, theta: float) -> bool:
        """Переставить точку активной карты; за что она держится, не меняется."""
        with self._lock:
            cur = self._conn.execute(
                "UPDATE waypoints SET x = ?, y = ?, theta = ?, updated_at = ? WHERE name = ? "
                "AND map_id = (SELECT map_id FROM maps WHERE is_active = 1 LIMIT 1)",
                (x, y, theta, time.time(), name.strip().lower()),
            )
            self._conn.commit()
        return cur.rowcount > 0

    def delete_waypoint(self, name: str) -> bool:
        """Delete a waypoint by name on the active map.  Returns True if deleted."""
        map_id = self.get_active_map_id()
        if map_id is None:
            return False

        name_lower = name.strip().lower()
        with self._lock:
            cur = self._conn.execute(
                "DELETE FROM waypoints WHERE map_id = ? AND name = ?",
                (map_id, name_lower),
            )
            self._conn.commit()
        return cur.rowcount > 0

    def clear_waypoints(self) -> int:
        """Delete ALL waypoints on the active map.  Returns count deleted."""
        map_id = self.get_active_map_id()
        if map_id is None:
            return 0

        with self._lock:
            cur = self._conn.execute(
                "DELETE FROM waypoints WHERE map_id = ?", (map_id,)
            )
            self._conn.commit()
        return cur.rowcount

    # ------------------------------------------------------------------
    # Convenience
    # ------------------------------------------------------------------

    def close(self) -> None:
        """Close the database connection."""
        with self._lock:
            self._conn.close()
