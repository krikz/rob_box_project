#!/usr/bin/env python3
"""Пересчитать позы меток в базе rtabmap после смены крепления камеры (#5790).

    retarget_landmarks.py check <база.db> --was "x y z roll pitch yaw" --real "x y z roll pitch yaw"
    retarget_landmarks.py apply <база.db> --was "x y z roll pitch yaw" --real "x y z roll pitch yaw"
    необязательно: --base-z 0.085 (высота base_link над кадром узлов), --landmark 21 (только эти метки; можно несколько)

Когда нужно. Позу метки узел rtabmap пишет в базу через TF камеры: камера видит метку в своих осях, TF переводит
это в корпус. Если при съёмке TF камеры не совпадал с тем, как камера стояла на самом деле, поза метки в базе
неверна. Так было на роботе 15–17.12.2026: в URDF камера уже стояла на проставке 15° (#5859), а на железе — ровно.
Карту комнаты сняли 16.12; когда 17.12 поставили проставку, камера стала видеть метку там, где та есть, и спорить
с картой: локализацию тянуло на 21 см вперёд от лидара. Пересчёт той же связи через настоящее крепление дал
позу метки, с которой новый взгляд камеры совпал в 1,5 см; после правки метка и лидар расходятся на 4–5 см.

    --was     поза camera_link в base_link, через которую узел считал метки при съёмке (URDF тогда):
              x y z — метры, roll pitch yaw — радианы (как origin в xacro);
    --real    где камера при съёмке стояла на самом деле — в тех же единицах;
    --base-z  высота base_link над кадром узлов карты (frame_id rtabmap — base_footprint), по умолчанию 0.085 м.
              Карта снята до поправки base_footprint (#6983) — 0.114: он тогда лежал на 29 мм ниже пола.

Поправка связи узел → метка: T' = Z · T_real · T_was⁻¹ · Z⁻¹ · T, где Z — сдвиг base_footprint → base_link.
Что камера измерила в своих осях, не меняется — меняется только TF, через который это перевели в корпус.

``check`` печатает поправку и связи до/после и базу не меняет. ``apply``:

1. копия базы рядом — ``<база>.bak-retarget-<время UTC>``;
2. переписывает связи узел → метка (``Link``: ``to_id`` < 0, тип 8), остальные связи и узлы не трогает;
3. сбрасывает в ``Admin`` кэш графа и сетки — узел построит его на старте по связям, как после
   ``repair_unclosed_db.py``; последняя поза (``opt_last_localization``) не трогается.

Узел rtabmap на время ``apply`` должен быть остановлен: при закрытии он пишет кэш из памяти поверх базы. Рядом с
базой файл ``-wal`` или ``-journal`` — база открыта или не закрыта: не трогаю. Любая неожиданность (незнакомая
схема, связь без преобразования) — база остаётся как была, код выхода 2. Нулевая поправка — база не меняется.
"""

from __future__ import annotations

import argparse
import datetime
import math
import os
import pathlib
import shutil
import sqlite3
import struct
import sys
from typing import Dict, List, Optional, Sequence, Tuple

#: Тип связи узел → метка в RTAB-Map (``Link::kLandmark``).
LANDMARK_LINK_TYPE = 8
#: Преобразование в ``Link.transform``: матрица 3x4 построчно, 12 float32.
TRANSFORM_BYTES = 48
#: Высота base_link над base_footprint у РОББОКСа (URDF): кадр узлов карты — base_footprint. До #6983 была 0.114.
DEFAULT_BASE_Z = 0.085
#: Столбцы ``Admin`` с кэшем графа и сетки — тот же список, что у ``repair_unclosed_db.py``.
ADMIN_CACHE_COLUMNS = (
    "opt_cloud",
    "opt_ids",
    "opt_poses",
    "opt_map",
    "opt_map_x_min",
    "opt_map_y_min",
    "opt_map_resolution",
)
#: Поправка, меньше которой база не меняется: 0,1 мм и 1e-5 рад.
ZERO_TRANSLATION_M = 1e-4
ZERO_ROTATION = 1e-5

Matrix = List[List[float]]
LandmarkLink = Tuple[int, int, int, int, bytes]


class Refused(Exception):
    """База не того вида, чтобы её править: остаётся как была."""


def say(text: str) -> None:
    print(f"[retarget_landmarks] {text}", flush=True)


def pose_matrix(x: float, y: float, z: float, roll: float, pitch: float, yaw: float) -> Matrix:
    """Жёсткое преобразование из origin xacro: R = Rz(yaw) · Ry(pitch) · Rx(roll), затем сдвиг."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y],
        [-sp, cp * sr, cp * cr, z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def multiply(a: Matrix, b: Matrix) -> Matrix:
    return [[sum(a[row][k] * b[k][column] for k in range(4)) for column in range(4)] for row in range(4)]


def inverse(m: Matrix) -> Matrix:
    """Обратное жёсткое преобразование: R' = Rᵀ, t' = −Rᵀ·t."""
    rotation = [[m[column][row] for column in range(3)] for row in range(3)]
    translation = [-sum(rotation[row][k] * m[k][3] for k in range(3)) for row in range(3)]
    return [rotation[row] + [translation[row]] for row in range(3)] + [[0.0, 0.0, 0.0, 1.0]]


def correction(was: Matrix, real: Matrix, base_z: float) -> Matrix:
    """Поправка связей узел → метка в кадре узлов: Z · T_real · T_was⁻¹ · Z⁻¹."""
    lift = pose_matrix(0.0, 0.0, base_z, 0.0, 0.0, 0.0)
    return multiply(multiply(lift, multiply(real, inverse(was))), inverse(lift))


def is_zero(m: Matrix) -> bool:
    moved = max(abs(m[row][3]) for row in range(3))
    turned = max(abs(m[row][column] - (1.0 if row == column else 0.0)) for row in range(3) for column in range(3))
    return moved < ZERO_TRANSLATION_M and turned < ZERO_ROTATION


def unpack(blob: bytes) -> Matrix:
    values = struct.unpack("<12f", blob[:TRANSFORM_BYTES])
    return [list(values[0:4]), list(values[4:8]), list(values[8:12]), [0.0, 0.0, 0.0, 1.0]]


def pack(m: Matrix) -> bytes:
    return struct.pack("<12f", *[m[row][column] for row in range(3) for column in range(4)])


def parse_pose(text: str) -> Matrix:
    parts = text.replace(",", " ").split()
    if len(parts) != 6:
        raise ValueError(f"нужно 6 чисел «x y z roll pitch yaw», а не {text!r}")
    return pose_matrix(*[float(part) for part in parts])


def table_columns(connection: sqlite3.Connection, table: str) -> List[str]:
    return [row[1] for row in connection.execute(f"pragma table_info({table})")]


def landmark_links(connection: sqlite3.Connection, landmarks: Optional[Sequence[int]]) -> List[LandmarkLink]:
    """Связи узел → метка: ``(rowid, from_id, to_id, type, transform)``. ``Refused`` — схема не та."""
    columns = table_columns(connection, "Link")
    missing = [column for column in ("from_id", "to_id", "type", "transform") if column not in columns]
    if missing:
        raise Refused(f"в таблице Link нет столбцов {missing}: схема базы незнакомая")
    rows = connection.execute(
        "select rowid, from_id, to_id, type, transform from Link where to_id < 0 and type = ? order by to_id, from_id",
        (LANDMARK_LINK_TYPE,),
    ).fetchall()
    if landmarks:
        wanted = {-abs(int(landmark)) for landmark in landmarks}
        rows = [row for row in rows if row[2] in wanted]
    broken = [row for row in rows if row[4] is None or len(row[4]) != TRANSFORM_BYTES]
    if broken:
        raise Refused(f"у {len(broken)} связей с меткой преобразование не из 12 float32")
    return rows


def refuse_open_database(path: str) -> None:
    for suffix in ("-wal", "-journal"):
        if os.path.exists(path + suffix):
            raise Refused(f"рядом {os.path.basename(path)}{suffix}: база открыта или не закрыта — остановите узел")


def describe(m: Matrix) -> str:
    return "(%.3f; %.3f; %.3f)" % (m[0][3], m[1][3], m[2][3])


def plan(path: str, was: Matrix, real: Matrix, base_z: float,
         landmarks: Optional[Sequence[int]]) -> Tuple[Matrix, List[Tuple[LandmarkLink, Matrix, Matrix]]]:
    """Поправка и пары «было/станет» для каждой связи. База открывается только на чтение."""
    fix = correction(was, real, base_z)
    connection = sqlite3.connect(pathlib.Path(path).absolute().as_uri() + "?mode=ro", uri=True)
    try:
        rows = landmark_links(connection, landmarks)
    finally:
        connection.close()
    return fix, [(row, unpack(row[4]), multiply(fix, unpack(row[4]))) for row in rows]


def apply(path: str, was: Matrix, real: Matrix, base_z: float, landmarks: Optional[Sequence[int]],
          stamp: Optional[str] = None) -> Tuple[int, Optional[str]]:
    """Переписать связи с метками. ``(сколько связей, путь копии)``; 0 и ``None`` — база не менялась."""
    refuse_open_database(path)
    fix, changes = plan(path, was, real, base_z, landmarks)
    if not changes or is_zero(fix):
        return 0, None
    stamp = stamp or datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    backup = f"{path}.bak-retarget-{stamp}"
    if os.path.exists(backup):
        raise Refused(f"копия {backup} уже есть")
    shutil.copy2(path, backup)
    connection = sqlite3.connect(path)
    try:
        admin_columns = table_columns(connection, "Admin")
        with connection:
            connection.executemany(
                "update Link set transform = ? where rowid = ?",
                [(pack(after), row[0]) for row, _before, after in changes],
            )
            for column in ADMIN_CACHE_COLUMNS:
                if column in admin_columns:
                    connection.execute(f"update Admin set {column} = NULL")
        written = {row[0]: row[4] for row in landmark_links(connection, landmarks)}
    finally:
        connection.close()
    expected: Dict[int, bytes] = {row[0]: pack(after) for row, _before, after in changes}
    if any(written.get(rowid) != blob for rowid, blob in expected.items()):
        shutil.copy2(backup, path)
        raise Refused("после записи связи не те — база возвращена из копии")
    return len(changes), backup


def main(arguments: Sequence[str]) -> int:
    parser = argparse.ArgumentParser(prog="retarget_landmarks.py", add_help=True)
    parser.add_argument("command", choices=("check", "apply"))
    parser.add_argument("database")
    parser.add_argument("--was", required=True, help="camera_link в base_link при съёмке (URDF тогда)")
    parser.add_argument("--real", required=True, help="где камера при съёмке стояла на самом деле")
    parser.add_argument("--base-z", type=float, default=DEFAULT_BASE_Z)
    parser.add_argument("--landmark", type=int, action="append", default=None)
    try:
        options = parser.parse_args(arguments)
        was, real = parse_pose(options.was), parse_pose(options.real)
    except SystemExit as exit_request:
        return 0 if exit_request.code == 0 else 2
    except ValueError as error:
        say(str(error))
        return 2
    path = options.database
    if not os.path.isfile(path):
        say(f"{path}: базы нет")
        return 2
    try:
        if options.command == "check":
            fix, changes = plan(path, was, real, options.base_z, options.landmark)
            say(f"поправка: сдвиг {describe(fix)} м, нулевая — {'да' if is_zero(fix) else 'нет'}")
            for row, before, after in changes:
                say(f"узел {row[1]} → метка {-row[2]}: {describe(before)} → {describe(after)}")
            say(f"{path}: связей с метками — {len(changes)} (база не менялась)")
            return 0
        count, backup = apply(path, was, real, options.base_z, options.landmark)
    except (Refused, sqlite3.Error, OSError, struct.error) as error:
        say(f"{path}: не трогаю — {error}")
        return 2
    if count:
        say(f"{path}: переписано связей с метками — {count}, кэш графа и сетки сброшен; копия — {backup}")
    else:
        say(f"{path}: менять нечего (меток нет или поправка нулевая) — база не менялась")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
