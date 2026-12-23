"""Пересчёт поз меток в базе rtabmap после смены крепления камеры (#5790).

Причина и замер на роботе — в ``docker/main/scripts/rtabmap/retarget_landmarks.py``. Базы в тестах синтетические,
со столбцами ``Link`` и ``Admin`` как в RTAB-Map 0.25.2; числа одной связи — с карты комнаты робота 17.12.2026.

Что держат тесты:

* связь узел → метка, записанная при неверном TF камеры, пересчитывается в ту позу, где камера на проставке видит
  метку сейчас (17.12.2026: (1,192; −0,210; 1,112) → (1,280; −0,210; 0,760), камера видела (1,279; −0,212; 0,775));
* ``check`` базу не меняет; нулевая поправка базу не меняет;
* ``apply`` трогает только связи с метками (и только выбранные ``--landmark``), сбрасывает кэш графа и сетки
  в ``Admin``, последнюю позу не трогает, оставляет копию с прежними байтами;
* база открыта (``-wal``/``-journal`` рядом) или связь без 12 float32 — база как была, код выхода 2.
"""

from __future__ import annotations

import hashlib
import importlib.util
import math
import sqlite3
import struct
from pathlib import Path
from typing import Iterable, Tuple

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "docker" / "main" / "scripts" / "rtabmap" / "retarget_landmarks.py"

_spec = importlib.util.spec_from_file_location("retarget_landmarks", SCRIPT)
retarget = importlib.util.module_from_spec(_spec)
assert _spec is not None and _spec.loader is not None
_spec.loader.exec_module(retarget)

#: URDF робота с #5859 (камера на проставке 15°) и крепление до проставки — как 16.12.2026, когда снимали карту.
URDF_SPACER = "-0.1079 -0.0002 0.4567 0 -0.2617993877991494 0"
LEVEL_MOUNT = "-0.115772 -0.000238 0.4595 0 0 0"
#: Высота base_link над base_footprint, с которой карту сняли: до #6983 base_footprint лежал на 29 мм ниже пола.
MAP_BASE_Z = "0.114"
#: Связь узел 1 → метка 21 с карты комнаты робота (Link, тип 8), построчно 3x4.
ROBOT_LINK = (0.003, 0.948, -0.319, 1.192, -1.0, 0.007, 0.013, -0.21, 0.014, 0.319, 0.948, 1.112)
INFORMATION = struct.pack("<36d", *[float(index) for index in range(36)])
CACHE = b"cached"
LAST_POSE = struct.pack("<12f", 1.0, 0.0, 0.0, 0.3, 0.0, 1.0, 0.0, -0.2, 0.0, 0.0, 1.0, 0.0)

Link = Tuple[int, int, int, bytes, bytes]


def flat(x: float, y: float, yaw_degrees: float) -> bytes:
    yaw = math.radians(yaw_degrees)
    return struct.pack("<12f", math.cos(yaw), -math.sin(yaw), 0.0, x, math.sin(yaw), math.cos(yaw), 0.0, y,
                       0.0, 0.0, 1.0, 0.0)


def make_database(path: Path, links: Iterable[Link]) -> None:
    connection = sqlite3.connect(path)
    connection.execute("create table Node (id integer primary key, map_id integer, weight integer)")
    connection.execute(
        "create table Link (from_id integer, to_id integer, type integer, information_matrix blob, "
        "transform blob, user_data blob)"
    )
    connection.execute(
        "create table Admin (version text, opt_cloud blob, opt_ids blob, opt_poses blob, opt_last_localization blob, "
        "opt_map blob, opt_map_x_min real, opt_map_y_min real, opt_map_resolution real)"
    )
    connection.execute(
        "insert into Admin values ('0.25.2', ?, ?, ?, ?, ?, -1.5, -2.5, 0.05)", (CACHE, CACHE, CACHE, LAST_POSE, CACHE)
    )
    connection.executemany(
        "insert into Link values (?, ?, ?, ?, ?, NULL)", [(a, b, kind, info, blob) for a, b, kind, info, blob in links]
    )
    connection.commit()
    connection.close()


def room_links() -> list:
    """Два узла, связь между ними и по связи с меткой 21; ещё метка 7 у второго узла."""
    return [
        (2, 1, 0, INFORMATION, flat(0.003, 0.001, 0.4)),
        (1, 2, 0, INFORMATION, flat(-0.003, -0.001, -0.4)),
        (1, -21, 8, INFORMATION, struct.pack("<12f", *ROBOT_LINK)),
        (2, -21, 8, INFORMATION, struct.pack("<12f", *ROBOT_LINK)),
        (2, -7, 8, INFORMATION, flat(2.0, 1.0, 90.0)),
    ]


def rows(path: Path, query: str) -> list:
    connection = sqlite3.connect(path.absolute().as_uri() + "?mode=ro", uri=True)
    try:
        return connection.execute(query).fetchall()
    finally:
        connection.close()


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def translation(blob: bytes) -> Tuple[float, float, float]:
    values = struct.unpack("<12f", blob)
    return values[3], values[7], values[11]


def run(database: Path, command: str = "apply", *extra: str) -> int:
    poses = ["--was", URDF_SPACER, "--real", LEVEL_MOUNT, "--base-z", MAP_BASE_Z]
    return retarget.main([command, str(database), *poses, *extra])


def test_robot_link_lands_where_the_camera_sees_the_tag_now(tmp_path: Path) -> None:
    database = tmp_path / "room.db"
    make_database(database, room_links())
    assert run(database) == 0
    blob = rows(database, "select transform from Link where from_id = 1 and to_id = -21")[0][0]
    assert translation(blob) == pytest.approx((1.280, -0.210, 0.760), abs=0.002)
    # 17.12.2026 камера на проставке видела метку в (1,279; −0,212; 0,775) - пересчитанная поза в 1,5 см от неё
    assert math.dist(translation(blob), (1.279, -0.212, 0.775)) < 0.02
    values = struct.unpack("<12f", blob)
    rotation = [values[0:3], values[4:7], values[8:11]]
    for row in range(3):
        assert math.fsum(value * value for value in rotation[row]) == pytest.approx(1.0, abs=1e-3)


def test_only_landmark_links_change_and_the_cache_is_dropped(tmp_path: Path) -> None:
    database = tmp_path / "room.db"
    make_database(database, room_links())
    neighbours_before = rows(database, "select from_id, to_id, transform from Link where to_id > 0")
    assert run(database) == 0
    assert rows(database, "select from_id, to_id, transform from Link where to_id > 0") == neighbours_before
    admin = rows(
        database, "select opt_cloud, opt_ids, opt_poses, opt_map, opt_map_x_min, opt_last_localization from Admin"
    )
    assert admin == [(None, None, None, None, None, LAST_POSE)], "кэш сброшен, последняя поза на месте"
    info = rows(database, "select distinct information_matrix from Link where to_id < 0")
    assert info == [(INFORMATION,)]


def test_backup_keeps_the_original_bytes(tmp_path: Path) -> None:
    database = tmp_path / "room.db"
    make_database(database, room_links())
    original = digest(database)
    count, backup = retarget.apply(str(database), retarget.parse_pose(URDF_SPACER), retarget.parse_pose(LEVEL_MOUNT),
                                   retarget.DEFAULT_BASE_Z, None, stamp="T")
    assert count == 3 and backup == f"{database}.bak-retarget-T"
    assert digest(Path(backup)) == original and digest(database) != original


def test_landmark_filter_touches_only_the_named_tag(tmp_path: Path) -> None:
    database = tmp_path / "room.db"
    make_database(database, room_links())
    seven_before = rows(database, "select transform from Link where to_id = -7")
    assert run(database, "apply", "--landmark", "21") == 0
    assert rows(database, "select transform from Link where to_id = -7") == seven_before
    changed = rows(database, "select transform from Link where to_id = -21")
    assert all(translation(blob)[2] == pytest.approx(0.760, abs=0.002) for (blob,) in changed)


def test_check_does_not_touch_the_database(tmp_path: Path, capsys: pytest.CaptureFixture) -> None:
    database = tmp_path / "room.db"
    make_database(database, room_links())
    before = digest(database)
    assert run(database, "check") == 0
    assert digest(database) == before
    output = capsys.readouterr().out
    assert "узел 1 → метка 21: (1.192; -0.210; 1.112) → (1.280; -0.210; 0.760)" in output
    assert "связей с метками — 3 (база не менялась)" in output


def test_zero_correction_leaves_the_database_alone(tmp_path: Path) -> None:
    database = tmp_path / "room.db"
    make_database(database, room_links())
    before = digest(database)
    assert retarget.main(["apply", str(database), "--was", LEVEL_MOUNT, "--real", LEVEL_MOUNT]) == 0
    assert digest(database) == before
    assert not list(tmp_path.glob("*.bak-retarget-*"))


@pytest.mark.parametrize("suffix", ["-wal", "-journal"])
def test_open_database_is_refused(tmp_path: Path, suffix: str) -> None:
    database = tmp_path / "room.db"
    make_database(database, room_links())
    before = digest(database)
    Path(f"{database}{suffix}").write_bytes(b"")
    assert run(database) == 2
    assert digest(database) == before


def test_link_without_twelve_floats_is_refused(tmp_path: Path) -> None:
    database = tmp_path / "room.db"
    make_database(database, room_links() + [(3, -21, 8, INFORMATION, b"short")])
    before = digest(database)
    assert run(database) == 2
    assert digest(database) == before


def test_bad_pose_and_missing_database_are_errors(tmp_path: Path) -> None:
    database = tmp_path / "room.db"
    make_database(database, room_links())
    assert retarget.main(["apply", str(database), "--was", "1 2 3", "--real", LEVEL_MOUNT]) == 2
    assert retarget.main(["apply", str(tmp_path / "none.db"), "--was", URDF_SPACER, "--real", LEVEL_MOUNT]) == 2
    assert retarget.main(["apply", str(database)]) == 2


def test_pose_matrix_follows_the_xacro_origin_convention() -> None:
    """origin rpy в xacro: R = Rz(yaw)·Ry(pitch)·Rx(roll); отрицательный pitch поднимает ось x вверх."""
    up = retarget.pose_matrix(0.0, 0.0, 0.0, 0.0, -math.radians(15.0), 0.0)
    forward = [up[row][0] for row in range(3)]
    assert forward[2] == pytest.approx(math.sin(math.radians(15.0)))
    turn = retarget.pose_matrix(0.0, 0.0, 0.0, 0.0, 0.0, math.radians(90.0))
    assert [turn[row][0] for row in range(3)] == pytest.approx([0.0, 1.0, 0.0], abs=1e-12)
    m = retarget.pose_matrix(0.1, -0.2, 0.3, 0.2, -0.3, 0.4)
    identity = retarget.multiply(m, retarget.inverse(m))
    unit = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    assert identity == [pytest.approx(row, abs=1e-12) for row in unit]
