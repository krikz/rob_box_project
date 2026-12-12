"""Починка базы rtabmap, которую узел не успел закрыть (#5397).

Причина и замеры — в ``docker/main/scripts/rtabmap/repair_unclosed_db.py``. Базы в тестах синтетические, со
столбцами таблиц ``Link`` и ``Admin`` как в RTAB-Map 0.25.2. На настоящих файлах обрыва (53 и 167 связей) и на
закрытой карте этажа (7116 строк) скрипт проверен руками, на стенде HIL — вместе с узлом (сырьё в PR).

Что держат тесты:

* обратная строка дописывается к каждой односторонней связи узел–узел, преобразование обращено верно;
* кэш ``Admin`` сбрасывается только вместе с починкой, последняя поза не трогается никогда;
* база, закрытая штатно, не меняется ни на байт; повторная починка — тоже;
* связи узел → метка и связи узла с собой не трогаются;
* при любой неожиданности база остаётся как была;
* ``start_rtabmap.sh`` зовёт починку после решения сторожа о позе, до запуска узла, и её сбой старту не мешает.
"""

from __future__ import annotations

import hashlib
import importlib.util
import math
import sqlite3
import struct
from pathlib import Path
from typing import Iterable, Optional, Tuple

import pytest

ROOT = Path(__file__).resolve().parents[3]
RTABMAP_SCRIPTS = ROOT / "docker" / "main" / "scripts" / "rtabmap"
START_SCRIPT = RTABMAP_SCRIPTS / "start_rtabmap.sh"

_spec = importlib.util.spec_from_file_location("repair_unclosed_db", RTABMAP_SCRIPTS / "repair_unclosed_db.py")
repair_unclosed_db = importlib.util.module_from_spec(_spec)
assert _spec is not None and _spec.loader is not None
_spec.loader.exec_module(repair_unclosed_db)

INFORMATION = struct.pack("<36d", *[float(index) for index in range(36)])
CACHE = b"cached"
LAST_POSE = struct.pack("<12f", 1.0, 0.0, 0.0, 0.3, 0.0, 1.0, 0.0, -0.2, 0.0, 0.0, 1.0, 0.0)

Link = Tuple[int, int, int, Optional[bytes], Optional[bytes], Optional[bytes]]


def transform(x: float, y: float, yaw_degrees: float) -> bytes:
    yaw = math.radians(yaw_degrees)
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return struct.pack("<12f", cosine, -sine, 0.0, x, sine, cosine, 0.0, y, 0.0, 0.0, 1.0, 0.0)


def make_database(path: Path, links: Iterable[Link], link_columns: Optional[str] = None) -> None:
    connection = sqlite3.connect(path)
    connection.execute("create table Node (id integer primary key, map_id integer, weight integer)")
    connection.execute(
        f"create table Link ({link_columns or 'from_id integer, to_id integer, type integer, information_matrix blob, transform blob, user_data blob'})"
    )
    connection.execute(
        "create table Admin (version text, opt_cloud blob, opt_ids blob, opt_poses blob, opt_last_localization blob, "
        "opt_map blob, opt_map_x_min real, opt_map_y_min real, opt_map_resolution real)"
    )
    connection.execute(
        "insert into Admin values ('0.25.2', ?, ?, ?, ?, ?, -1.5, -2.5, 0.05)", (CACHE, CACHE, CACHE, LAST_POSE, CACHE)
    )
    if link_columns is None:
        connection.executemany("insert into Link values (?, ?, ?, ?, ?, ?)", list(links))
    connection.commit()
    connection.close()


def rows(path: Path, query: str) -> list:
    connection = sqlite3.connect(f"file:{path.as_posix()}?mode=ro", uri=True)
    try:
        return connection.execute(query).fetchall()
    finally:
        connection.close()


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def as_matrix(blob: bytes) -> list:
    values = struct.unpack("<12f", blob)
    return [list(values[0:4]), list(values[4:8]), list(values[8:12]), [0.0, 0.0, 0.0, 1.0]]


def unclosed_links() -> list:
    """Три узла, съёмка оборвана: связи только от нового узла к старому (как в файлах обрыва со стенда)."""
    return [
        (2, 1, 0, INFORMATION, transform(-0.10, 0.02, 3.0), b"scan-2-1"),
        (3, 2, 0, INFORMATION, transform(-0.11, -0.01, -4.0), None),
        (3, 1, 2, INFORMATION, transform(-0.21, 0.03, -1.0), b"proximity"),
    ]


def test_reverse_rows_are_added_with_inverse_transform(tmp_path: Path) -> None:
    database = tmp_path / "cut.db"
    make_database(database, unclosed_links())

    assert repair_unclosed_db.check(str(database)) == 3
    assert repair_unclosed_db.main(["repair", str(database)]) == 0

    assert repair_unclosed_db.check(str(database)) == 0
    assert rows(database, "select count(*) from Link")[0][0] == 6
    for from_id, to_id, link_type, information, forward, user_data in unclosed_links():
        (back,) = rows(
            database,
            f"select information_matrix, transform, user_data from Link where from_id = {to_id} and to_id = {from_id} and type = {link_type}",
        )
        assert back[0] == information and back[2] == user_data
        left, right = as_matrix(forward), as_matrix(back[1])
        product = [[sum(left[row][k] * right[k][column] for k in range(4)) for column in range(4)] for row in range(4)]
        for row in range(4):
            for column in range(4):
                assert product[row][column] == pytest.approx(1.0 if row == column else 0.0, abs=1e-6)


def test_cache_is_reset_and_last_pose_is_kept(tmp_path: Path) -> None:
    database = tmp_path / "cut.db"
    make_database(database, unclosed_links())

    assert repair_unclosed_db.main(["repair", str(database)]) == 0

    admin = rows(
        database,
        "select opt_cloud, opt_ids, opt_poses, opt_map, opt_map_x_min, opt_map_y_min, opt_map_resolution, "
        "opt_last_localization, version from Admin",
    )[0]
    assert admin[:7] == (None,) * 7
    assert admin[7] == LAST_POSE and admin[8] == "0.25.2"


def test_closed_database_is_not_touched(tmp_path: Path) -> None:
    database = tmp_path / "closed.db"
    forward = transform(-0.10, 0.02, 3.0)
    make_database(
        database,
        [
            (2, 1, 0, INFORMATION, forward, None),
            (1, 2, 0, INFORMATION, repair_unclosed_db.inverse_transform(forward), None),
        ],
    )
    before = digest(database)

    assert repair_unclosed_db.check(str(database)) == 0
    assert repair_unclosed_db.main(["repair", str(database)]) == 0

    assert digest(database) == before
    assert sorted(path.name for path in tmp_path.iterdir()) == ["closed.db"]  # ни журнала, ни wal рядом
    assert rows(database, "select opt_ids from Admin")[0][0] == CACHE


def test_second_repair_changes_nothing(tmp_path: Path) -> None:
    database = tmp_path / "cut.db"
    make_database(database, unclosed_links())
    assert repair_unclosed_db.main(["repair", str(database)]) == 0
    once = digest(database)

    assert repair_unclosed_db.main(["repair", str(database)]) == 0

    assert digest(database) == once


def test_landmark_and_self_links_are_left_alone(tmp_path: Path) -> None:
    database = tmp_path / "landmarks.db"
    forward = transform(-0.10, 0.02, 3.0)
    make_database(
        database,
        [
            (2, 1, 0, INFORMATION, forward, None),
            (1, 2, 0, INFORMATION, repair_unclosed_db.inverse_transform(forward), None),
            (2, -7, 13, INFORMATION, transform(1.0, 0.0, 0.0), None),  # узел → метка
            (2, 2, 9, INFORMATION, transform(0.0, 0.0, 0.0), None),  # связь узла с собой
        ],
    )
    before = digest(database)

    assert repair_unclosed_db.check(str(database)) == 0
    assert repair_unclosed_db.main(["repair", str(database)]) == 0
    assert digest(database) == before


@pytest.mark.parametrize("bad_transform", [None, b"short"])
def test_link_without_transform_refuses_whole_repair(tmp_path: Path, bad_transform: Optional[bytes]) -> None:
    database = tmp_path / "broken.db"
    links = unclosed_links() + [(4, 3, 0, INFORMATION, bad_transform, None)]
    make_database(database, links)
    before = digest(database)

    assert repair_unclosed_db.main(["repair", str(database)]) == 2

    assert digest(database) == before  # ни одной строки не дописано, кэш на месте


def test_unknown_schema_is_refused(tmp_path: Path) -> None:
    database = tmp_path / "old.db"
    make_database(database, [], link_columns="from_id integer, to_id integer, type integer, rot_variance real")
    before = digest(database)

    assert repair_unclosed_db.main(["repair", str(database)]) == 2
    assert digest(database) == before


def test_missing_database_is_not_an_error(tmp_path: Path) -> None:
    assert repair_unclosed_db.main(["repair", str(tmp_path / "нет.db")]) == 0
    assert list(tmp_path.iterdir()) == []


def test_file_that_is_not_a_database_is_left_alone(tmp_path: Path) -> None:
    garbage = tmp_path / "rtabmap.db"
    garbage.write_bytes(b"not a sqlite file" * 64)
    before = digest(garbage)

    assert repair_unclosed_db.main(["repair", str(garbage)]) == 2
    assert digest(garbage) == before


def test_start_script_repairs_after_pose_decision_and_before_launch() -> None:
    script = START_SCRIPT.read_text(encoding="utf-8")
    call = "python3 /scripts/repair_unclosed_db.py repair"
    assert script.count(call) == 1
    # починка меняет файл базы, а сторож сверяет его отметку: сначала решение о позе, потом починка
    assert script.index("pose_keeper.py start-pose") < script.index(call)
    # до запуска узла: узел читает базу один раз, на старте
    assert script.index(call) < script.index('"${LAUNCH_COMMAND[@]}"')


def test_start_script_survives_repair_failure() -> None:
    script = START_SCRIPT.read_text(encoding="utf-8")
    start = script.index("python3 /scripts/repair_unclosed_db.py repair")
    statement = script[start : script.index(";;", start)]
    assert "|| echo" in statement and "exit" not in statement
    # в mapping (только сим, база стирается на старте) чинить нечего
    guard = script.rfind('if [ "$RTABMAP_START_MODE" = "localization" ]; then', 0, start)
    assert guard >= 0 and "fi\n" not in script[guard:start]
