#!/usr/bin/env python3
"""Достроить базу rtabmap, которую узел не успел закрыть (#5397).

    repair_unclosed_db.py check <база.db>     сколько связей без обратной строки (база не меняется)
    repair_unclosed_db.py repair <база.db>    достроить; база без таких связей не открывается на запись

Что не так в незакрытой базе. Связь между двумя узлами графа узел rtabmap пишет двумя строками таблицы ``Link``:
от нового узла к старому — сразу, от старого к новому — когда закрывает съёмку. Оборвали узел во время съёмки
(кнопка питания, KILL) — вторых строк нет. Стенд HIL 10.12.2026, образ с RTAB-Map 0.25.2: в двух файлах обрыва
односторонние все связи, 53 из 53 и 167 из 167; в закрытой карте этажа — 0 из 7116.

По такой базе граф проходится только от нового узла к старым:

* продолженная после обрыва съёмка привязывает новый узел к соседям по месту и видит только узлы старше них.
  На стенде от карты в 64 узла в графе осталось 4, и штатное завершение съёмки записало это в базу;
* кэш графа и сетки в ``Admin`` остаётся от последнего закрытия: после обрыва при продолжении карты узел
  поднялся с 32 узлами из 64.

Что делает ``repair``, ничего не пересчитывая и не трогая узлы:

1. на каждую связь A→B без строки B→A дописывает обратную: преобразование обращено, матрица информации и
   данные те же — как ``Link::inverse()`` в rtabmap;
2. сбрасывает в ``Admin`` кэш оптимизированного графа и сетки: узел построит их на старте по полному графу.

Систему координат карты, номера узлов и последнюю позу скрипт не трогает. ``rtabmap-recovery`` для этого не
годится: он проигрывает узлы заново от одометрии — на стенде продолженная карта уехала на 10.3 м и 15.7°,
а первый сеанс съёмки из графа пропал.

На стенде после ``repair`` тот же файл обрыва дал 64 узла из 64 на старте и 65 из 65 после продолжения съёмки.

Связи узел → метка (``to_id`` < 0) и связи узла с самим собой обратной строки не имеют и не трогаются.
Любая неожиданность — незнакомая схема, связь без преобразования — и база остаётся как была: код выхода 2.
"""

from __future__ import annotations

import os
import sqlite3
import struct
import sys
from typing import List, Optional, Sequence, Tuple

#: Столбцы ``Admin`` с кэшем, который узел строит по графу сам. Последняя поза (``opt_last_localization``) —
#: не кэш: её скрипт не трогает.
ADMIN_CACHE_COLUMNS = (
    "opt_cloud",
    "opt_ids",
    "opt_poses",
    "opt_map",
    "opt_map_x_min",
    "opt_map_y_min",
    "opt_map_resolution",
)
LINK_COLUMNS = ("from_id", "to_id", "type", "information_matrix", "transform", "user_data")
#: Преобразование в ``Link.transform``: матрица 3x4 построчно, 12 float32.
TRANSFORM_BYTES = 48

ONE_WAY_QUERY = (
    "select a.from_id, a.to_id, a.type, a.information_matrix, a.transform, a.user_data from Link a "
    "where a.from_id > 0 and a.to_id > 0 and a.from_id != a.to_id and not exists "
    "(select 1 from Link b where b.from_id = a.to_id and b.to_id = a.from_id and b.type = a.type)"
)

Row = Tuple[int, int, int, Optional[bytes], Optional[bytes], Optional[bytes]]


class Refused(Exception):
    """База не того вида, чтобы её достраивать: остаётся как была."""


def say(text: str) -> None:
    print(f"[repair_unclosed_db] {text}", flush=True)


def inverse_transform(blob: bytes) -> bytes:
    """Обратное жёсткое преобразование: R' = Rᵀ, t' = −Rᵀ·t."""
    values = struct.unpack("<12f", blob[:TRANSFORM_BYTES])
    rotation = (values[0:3], values[4:7], values[8:11])
    translation = (values[3], values[7], values[11])
    flat: List[float] = []
    for row in range(3):
        transposed = [rotation[column][row] for column in range(3)]
        flat.extend(transposed)
        flat.append(-sum(transposed[column] * translation[column] for column in range(3)))
    return struct.pack("<12f", *flat)


def table_columns(connection: sqlite3.Connection, table: str) -> List[str]:
    return [row[1] for row in connection.execute(f"pragma table_info({table})")]


def one_way_links(connection: sqlite3.Connection) -> List[Row]:
    """Связи между узлами графа без обратной строки. ``Refused`` — схема не та."""
    columns = table_columns(connection, "Link")
    missing = [column for column in LINK_COLUMNS if column not in columns]
    if missing:
        raise Refused(f"в таблице Link нет столбцов {missing}: схема базы незнакомая")
    return connection.execute(ONE_WAY_QUERY).fetchall()


def check(path: str) -> int:
    """Число односторонних связей. База открывается только на чтение."""
    connection = sqlite3.connect(f"file:{path}?mode=ro", uri=True)
    try:
        return len(one_way_links(connection))
    finally:
        connection.close()


def repair(path: str) -> int:
    """Достроить базу. Возвращает число дописанных строк; 0 — база закрыта штатно и не открывалась на запись."""
    if check(path) == 0:
        return 0
    connection = sqlite3.connect(path)
    try:
        rows = one_way_links(connection)
        broken = [row for row in rows if row[4] is None or len(row[4]) < TRANSFORM_BYTES]
        if broken:
            raise Refused(f"у {len(broken)} связей нет преобразования")
        admin_columns = table_columns(connection, "Admin")
        with connection:
            connection.executemany(
                "insert into Link (from_id, to_id, type, information_matrix, transform, user_data) "
                "values (?, ?, ?, ?, ?, ?)",
                [(row[1], row[0], row[2], row[3], inverse_transform(row[4]), row[5]) for row in rows],
            )
            for column in ADMIN_CACHE_COLUMNS:
                if column in admin_columns:
                    connection.execute(f"update Admin set {column} = NULL")
        left = len(one_way_links(connection))
        if left:
            raise Refused(f"после записи осталось {left} связей без обратной строки")
        return len(rows)
    finally:
        connection.close()


def main(arguments: Sequence[str]) -> int:
    if len(arguments) != 2 or arguments[0] not in ("check", "repair"):
        print(__doc__.split("\n\n")[1], file=sys.stderr)
        return 2
    command, path = arguments
    if not os.path.isfile(path):
        return 0  # базы ещё нет (первый старт): чинить нечего
    try:
        if command == "check":
            say(f"{path}: связей без обратной строки — {check(path)}")
            return 0
        added = repair(path)
    except (Refused, sqlite3.Error, OSError, struct.error) as error:
        say(f"{path}: не трогаю — {error}")
        return 2
    if added:
        say(
            f"{path}: база не была закрыта — дописано {added} обратных строк связей, "
            "кэш графа и сетки сброшен (узел построит их на старте)"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
