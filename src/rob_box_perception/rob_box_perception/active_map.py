"""Активная карта rtabmap глазами контейнера ``perception`` (#6760, #5896): какая база, как её зовут и та ли она.

Какая база активна — правило ``active_db.py resolve`` (``docker/main/scripts/rtabmap/active_db.py``, хозяин — rtabmap):
путь последней подтверждённой загрузки из ``/maps/.active_db``, а если его нет или базы по нему нет — путь из compose
``/maps/rtabmap.db``. Правило повторено здесь один в один (:func:`resolve_active_db`), тест сверяет с оригиналом.

Та ли это карта — по штампу первого узла базы (:func:`first_node_stamp`). За первый узел держится кадр ``map``, поэтому
отпечаток отвечает ровно на вопрос раскладки меток: «кадр тот же?». Дозапись съёмки, локализация, закрытие базы и
возврат из копии его не меняют, а пересъёмка под тем же именем («начни съёмку» стирает файл) — меняет. Размер и время
файла не годятся: rtabmap дописывает базу при каждом закрытии.

Только чтение: ``/maps`` смонтирован в ``perception`` с ``:ro``.
"""

from __future__ import annotations

import math
import os
import re
import sqlite3
from contextlib import closing
from datetime import datetime, timezone
from pathlib import Path
from typing import NamedTuple, Optional, Tuple

#: Как в ``active_db.py``: файл состояния rtabmap, база из compose и том карт.
DEFAULT_STATE = "/maps/.active_db"
DEFAULT_DB = "/maps/rtabmap.db"
MAPS_ROOT = "/maps"
LAYOUT_SUFFIX = ".tags.json"
#: Поле раскладки: штамп первого узла базы, по которой её сняли.
MAP_STAMP_KEY = "map_first_node_stamp"
#: Штамп в базе и в файле — одно и то же число; допуск — на случай, если файл правили руками.
SAME_STAMP_S = 0.001
_SEGMENT_RE = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.-]*")


def is_allowed_db_path(path: object, maps_root: str = MAPS_ROOT) -> bool:
    """``True`` для ``/maps/<имя>.db`` и ``/maps/<каталог>/<имя>.db`` — как ``active_db.is_allowed_db_path``."""
    if not isinstance(path, str) or not path.startswith(maps_root + "/") or not path.endswith(".db"):
        return False
    segments = path[len(maps_root) + 1 :].split("/")
    if not 1 <= len(segments) <= 2:
        return False
    return all(_SEGMENT_RE.fullmatch(segment) and ".." not in segment for segment in segments)


def resolve_active_db(state_path: str, default: str, maps_root: str = MAPS_ROOT) -> Tuple[str, str]:
    """Активная база и причина — один в один ``active_db.resolve`` (сверка — в тесте)."""
    try:
        recorded = Path(state_path).read_text(encoding="utf-8").strip()
    except OSError:
        return default, "файла состояния нет"
    if not recorded:
        return default, "файл состояния пуст"
    if recorded == default:
        return default, "в состоянии та же база"
    if not is_allowed_db_path(recorded, maps_root):
        return default, f"путь из состояния не база на томе карт: {recorded!r}"
    try:
        size = os.path.getsize(recorded) if os.path.isfile(recorded) else 0
    except OSError:
        size = 0
    if size <= 0:
        return default, f"базы из состояния нет на месте: {recorded}"
    return recorded, "база из состояния на месте"


def layout_path_for(db_path: str) -> Path:
    """Файл раскладки рядом с базой: ``…/place-a.db`` → ``…/place-a.tags.json``."""
    path = Path(db_path)
    stem = path.name[: -len(".db")] if path.name.endswith(".db") else path.name
    return path.with_name(stem + LAYOUT_SUFFIX)


def map_name_for(db_path: str, maps_root: str = MAPS_ROOT) -> str:
    """Имя карты для сообщения: путь базы от тома карт без ``.db`` (``place-a/rtabmap``)."""
    name = db_path[len(maps_root) + 1 :] if db_path.startswith(maps_root + "/") else Path(db_path).name
    return name[: -len(".db")] if name.endswith(".db") else name


def first_node_stamp(db_path: str) -> Optional[float]:
    """Отпечаток карты: штамп первого узла базы, с; узлов ещё нет — ``None``. Базу не прочесть — ``sqlite3.Error``.

    ``immutable=1`` — без блокировок: rtabmap держит базу открытой, а том здесь только для чтения. За это чтение
    посреди записи изредка отвечает «database disk image is malformed» — спросить ещё раз.
    """
    uri = Path(db_path).absolute().as_uri() + "?mode=ro&immutable=1"
    try:
        with closing(sqlite3.connect(uri, uri=True)) as connection:
            row = connection.execute("SELECT stamp FROM Node ORDER BY id LIMIT 1").fetchone()
    except sqlite3.Error as error:
        raise sqlite3.DatabaseError(f"базу {db_path} не прочесть ({error})") from error
    return None if row is None or row[0] is None else float(row[0])


def same_stamp(one: Optional[float], other: Optional[float]) -> bool:
    """Один и тот же первый узел; нет штампа хотя бы у одной — не один."""
    return one is not None and other is not None and abs(one - other) <= SAME_STAMP_S


def stamp_text(stamp: float) -> str:
    """Штамп узла для журнала: ``2026-12-16 08:21:07 UTC``; не дата — числом."""
    if math.isfinite(stamp) and 0.0 <= stamp < 1e11:
        return datetime.fromtimestamp(stamp, timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")
    return str(stamp)


class MapId(NamedTuple):
    """Какая карта: путь базы и штамп её первого узла."""

    db: str
    first_node: Optional[float]


def active_map(state_path: str = DEFAULT_STATE, default_db: str = DEFAULT_DB, maps_root: str = MAPS_ROOT) -> MapId:
    """Активная карта сейчас. Базу не прочесть — ``sqlite3.Error``."""
    db, _reason = resolve_active_db(state_path, default_db, maps_root)
    return MapId(db, first_node_stamp(db))
