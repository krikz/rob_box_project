#!/usr/bin/env python3
"""active_db — последняя загруженная база rtabmap переживает перезапуск контейнера (#4346).

Команда сервиса rtabmap в compose всегда несёт ``database_path:=/maps/rtabmap.db``. Базу на ходу меняет
сервис ``/rtabmap/rtabmap/load_database`` (тулы ``start_mapping`` и ``load_map``), и после перезапуска
контейнера — деплой, ``hil.sh off``, сторож процессов — узел снова поднимал бы базу из compose, а не ту,
в которой робот работал.

Узнать у узла, какая база загружена, нельзя (замер 08.12.2026 на RTAB-Map 0.25.2, образ робота): ответ
``LoadDatabase`` пустой и при отказе, параметр ``database_path`` после переключения не меняется. Об исходе
узел говорит только в своём журнале::

    LoadDatabase: Loading database (/maps/place-c.db, clear=true)...
    LoadDatabase: Saving current map (/maps/rtabmap.db)...
    LoadDatabase: Loading database... done!

    LoadDatabase: Loading database (/maps/place-a/rtabmap.db, clear=true)...
    [ERROR] Directory /maps/place-a/rtabmap.db doesn't exist! Cannot load database "/maps/place-a"

Поэтому стартовый скрипт пропускает вывод launch через ``record``: строки идут дальше как есть, а путь
каждой подтверждённой загрузки пишется в файл состояния рядом с картами (``/maps/.active_db``). При
следующем старте ``resolve`` отдаёт этот путь, если база на месте, иначе путь из compose.

ROS-узел не создаётся, граф не трогается (#5242). Разбор строк обёрнут целиком: сбой разбора не должен
останавливать поток вывода launch — от него зависит жизнь узла.

Использование::

    ros2 launch ... > >(active_db.py record --state /maps/.active_db)
    active_db.py resolve --state /maps/.active_db --default /maps/rtabmap.db
    active_db.py selftest
"""

from __future__ import annotations

import argparse
import os
import re
import sys
from pathlib import Path
from typing import BinaryIO, Optional, Tuple

#: Файл состояния по умолчанию: том карт, переживает пересоздание контейнера. У HIL том свой — и файл свой.
DEFAULT_STATE = "/maps/.active_db"
#: Запоминаются только базы на томе карт.
MAPS_ROOT = "/maps"

_ANSI_RE = re.compile(r"\x1b\[[0-9;]*m")
#: Начало загрузки: путь узел печатает только здесь.
_LOAD_BEGIN_RE = re.compile(r"LoadDatabase: Loading database \((?P<path>.+), clear=(?:true|false)\)\.\.\.")
#: Загрузка состоялась. «Saving current map (…)... done!» — другая строка и сюда не подходит.
_LOAD_DONE = "LoadDatabase: Loading database... done!"
#: Отказ: каталога нет, у пути не то расширение и прочее — узел остаётся на прежней базе.
_LOAD_FAILED_RE = re.compile(r"Cannot load database|LoadDatabase: Could not load database")
#: База, с которой узел стартовал.
_START_RE = re.compile(r'rtabmap: Using database from "(?P<path>[^"]+)"')
#: Сегмент пути: без пробелов и без служебных символов оболочки.
_SEGMENT_RE = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.-]*")


def is_allowed_db_path(path: object) -> bool:
    """``True`` для ``/maps/<имя>.db`` и ``/maps/<каталог>/<имя>.db``. Всё остальное не запоминается."""
    if not isinstance(path, str) or not path.startswith(MAPS_ROOT + "/") or not path.endswith(".db"):
        return False
    segments = path[len(MAPS_ROOT) + 1 :].split("/")
    if not 1 <= len(segments) <= 2:
        return False
    return all(_SEGMENT_RE.fullmatch(segment) and ".." not in segment for segment in segments)


class LoadTracker:
    """Какая база загружена — по строкам журнала узла rtabmap."""

    def __init__(self) -> None:
        self.pending: Optional[str] = None
        self.active: Optional[str] = None

    def feed(self, line: str) -> Optional[str]:
        """Принять строку. Возвращает путь базы, если эта строка подтвердила новую загрузку."""
        text = _ANSI_RE.sub("", line)
        started = _START_RE.search(text)
        if started:
            return self._confirm(started.group("path"))
        begin = _LOAD_BEGIN_RE.search(text)
        if begin:
            self.pending = begin.group("path")
            return None
        if _LOAD_FAILED_RE.search(text):
            self.pending = None
            return None
        if _LOAD_DONE in text and self.pending is not None:
            path, self.pending = self.pending, None
            return self._confirm(path)
        return None

    def _confirm(self, path: str) -> Optional[str]:
        self.pending = None
        if path == self.active:
            return None
        self.active = path
        return path


def write_state(state_path: str, db_path: str) -> bool:
    """Записать путь базы в файл состояния целиком (через временный файл). ``False`` — не получилось."""
    target = Path(state_path)
    temporary = target.with_name(target.name + ".tmp")
    try:
        temporary.write_text(db_path + "\n", encoding="utf-8")
        os.replace(temporary, target)
    except OSError:
        return False
    return True


def resolve(state_path: str, default: str) -> Tuple[str, str]:
    """База для старта и причина выбора. Всё сомнительное — ``default`` (путь из compose)."""
    try:
        recorded = Path(state_path).read_text(encoding="utf-8").strip()
    except OSError:
        return default, "файла состояния нет"
    if not recorded:
        return default, "файл состояния пуст"
    if recorded == default:
        return default, "в состоянии та же база"
    if not is_allowed_db_path(recorded):
        return default, f"путь из состояния не база на томе карт: {recorded!r}"
    try:
        size = os.path.getsize(recorded) if os.path.isfile(recorded) else 0
    except OSError:
        size = 0
    if size <= 0:
        return default, f"базы из состояния нет на месте: {recorded}"
    return recorded, "база из состояния на месте"


def record(stream_in: BinaryIO, stream_out: BinaryIO, state_path: str) -> int:
    """Пропустить вывод launch дальше как есть и вести файл состояния. Возвращает число записей состояния."""
    tracker = LoadTracker()
    written = 0
    complained = False
    for raw in iter(stream_in.readline, b""):
        stream_out.write(raw)
        stream_out.flush()
        try:
            confirmed = tracker.feed(raw.decode("utf-8", "replace"))
            if confirmed is None or not is_allowed_db_path(confirmed):
                continue
            if write_state(state_path, confirmed):
                written += 1
            elif not complained:
                complained = True
                print(f"[active_db] не могу записать {state_path}: база места не запомнится", file=sys.stderr)
        except Exception as error:  # noqa: BLE001 - разбор не должен останавливать вывод launch
            if not complained:
                complained = True
                print(f"[active_db] разбор строки не удался: {error!r}", file=sys.stderr)
    return written


def main(argv: Optional[list] = None) -> int:
    parser = argparse.ArgumentParser(description="Последняя загруженная база rtabmap (#4346)")
    commands = parser.add_subparsers(dest="command", required=True)
    record_parser = commands.add_parser("record", help="пропустить stdin в stdout и вести файл состояния")
    record_parser.add_argument("--state", default=DEFAULT_STATE)
    resolve_parser = commands.add_parser("resolve", help="напечатать базу для старта")
    resolve_parser.add_argument("--state", default=DEFAULT_STATE)
    resolve_parser.add_argument("--default", required=True, help="база из команды сервиса (compose)")
    commands.add_parser("selftest", help="код 0, если скрипт запускается")
    arguments = parser.parse_args(argv)

    if arguments.command == "selftest":
        return 0
    if arguments.command == "resolve":
        chosen, reason = resolve(arguments.state, arguments.default)
        print(f"[active_db] старт с {chosen}: {reason}", file=sys.stderr)
        print(chosen)
        return 0
    record(sys.stdin.buffer, sys.stdout.buffer, arguments.state)
    return 0


if __name__ == "__main__":
    sys.exit(main())
