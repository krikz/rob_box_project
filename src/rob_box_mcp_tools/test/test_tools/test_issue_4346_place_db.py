"""#4346: имя места → безопасный путь базы, колонка ``maps.db_path``.

Здесь чистые функции ``map_places`` и запись/чтение колонки в ``WaypointStore``. Файлов на диске модуль не создаёт.
Путь плоский - ``/maps/place-<slug>.db``: каталог места узел rtabmap не создаёт (замер 08.12.2026). Корень
``/maps/rtabmap.db`` - наследие одной базы (#4392), не путь места. Путь в строке карты пишет только тот, кто загрузил
базу в узел (``tools.mapping``, тесты - ``test_issue_4346_place_tools.py``): владелец его из имени не считает.
"""

import sqlite3

import pytest

from rob_box_core import migrations as core_migrations
from rob_box_mcp_tools.map_places import (
    LEGACY_DB_PATH,
    PlacePathError,
    is_legacy_db_path,
    is_map_db_path,
    is_place_db_path,
    legacy_db_path,
    place_db_path,
    place_slug,
    same_place_path,
    unnamed_db_path,
)
from rob_box_mcp_tools.waypoint_store import WaypointStore

_DDL = core_migrations.script("003_waypoints.sql")


def _open(path: str) -> sqlite3.Connection:
    conn = sqlite3.connect(path)
    conn.row_factory = sqlite3.Row
    return conn


def _columns(path: str, table: str) -> set:
    with _open(path) as conn:
        return {row["name"] for row in conn.execute(f"PRAGMA table_info({table})")}


def _paths(store: WaypointStore) -> dict:
    return {row["name"]: row["db_path"] for row in store.list_maps()}


@pytest.mark.unit
@pytest.mark.parametrize(
    "name, slug",
    [
        ("Мастерская", "masterskaja"),
        ("  Квартира  ", "kvartira"),
        ("хил-офис", "hil-ofis"),
        ("Hall 2", "hall-2"),
        ("workshop_a", "workshop_a"),
    ],
)
def test_place_slug_is_lowercase_safe_alphabet(name, slug):
    got = place_slug(name)
    assert got == slug
    assert got == got.lower()
    assert all(ch in "abcdefghijklmnopqrstuvwxyz0123456789_-" for ch in got)


@pytest.mark.unit
def test_place_slug_is_deterministic():
    assert (
        place_slug("Мастерская") == place_slug("мастерская") == place_slug("МАСТЕРСКАЯ")
    )


@pytest.mark.unit
def test_place_db_path_is_a_flat_file_under_maps_not_the_legacy_root():
    """Каталога на место нет: узел rtabmap его не создаёт и базу в нём не открывает."""
    path = place_db_path("мастерская")
    assert path == "/maps/place-masterskaja.db"
    assert path.count("/") == 2
    assert path != LEGACY_DB_PATH
    assert not is_legacy_db_path(path)
    assert legacy_db_path() == LEGACY_DB_PATH == "/maps/rtabmap.db"


@pytest.mark.unit
@pytest.mark.parametrize(
    "bad",
    [
        "",
        "   ",
        "..",
        "../etc",
        "maps/../../etc",
        "a/b",
        "a\\b",
        ".",
        "..hidden",
        "???",
        "---",
    ],
)
def test_place_slug_rejects_empty_slash_and_dotdot(bad):
    with pytest.raises(PlacePathError):
        place_slug(bad)
    with pytest.raises(PlacePathError):
        place_db_path(bad)


@pytest.mark.unit
@pytest.mark.parametrize("bad", [None, 12, b"ceh", ["цех"]])
def test_place_slug_rejects_non_string(bad):
    with pytest.raises(PlacePathError):
        place_slug(bad)


@pytest.mark.unit
def test_no_place_name_gives_the_legacy_root():
    """Наследие от путей мест отделяет приставка файла, а не проверка: даже место «rtabmap» его не занимает."""
    assert is_legacy_db_path(legacy_db_path())
    names = ("квартира", "офис", "default", "rtabmap", "rtabmap.db", "Rtabmap")
    assert LEGACY_DB_PATH not in {place_db_path(name) for name in names}
    assert place_db_path("rtabmap") == "/maps/place-rtabmap.db"


@pytest.mark.unit
def test_unnamed_map_gets_its_own_file_per_start():
    assert unnamed_db_path(1796742934.78) == "/maps/unnamed-1796742934.db"
    assert unnamed_db_path(1) != unnamed_db_path(2)
    assert is_place_db_path(unnamed_db_path(1796742934))
    # карта без имени и место с любым именем - разные файлы по построению
    assert unnamed_db_path(1796742934) != place_db_path("unnamed-1796742934")


@pytest.mark.unit
@pytest.mark.parametrize("bad", [-1, None, "вчера", float("nan"), float("inf")])
def test_unnamed_db_path_rejects_a_bad_stamp(bad):
    with pytest.raises(PlacePathError):
        unnamed_db_path(bad)


@pytest.mark.unit
@pytest.mark.parametrize(
    "bad",
    [
        "/maps/rtabmap.db",
        "/maps/rtabmap.db.back",
        "/maps/.active_db",
        "/maps/ceh/rtabmap.db",
        "/maps/place-ceh/rtabmap.db",
        "/maps/../place-ceh.db",
        "/maps/place-ceh/../place-ofis.db",
        "/other/place-ceh.db",
        "/maps/ceh.db",
        "/maps/place-.db",
        "/maps/place-ЦЕХ.db",
        "/maps/place-ceh.db.back",
        "/maps/place-ceh.sqlite",
        "/maps//place-ceh.db",
        "/maps/unnamed-.db",
        "/maps/unnamed-abc.db",
        "place-ceh.db",
        "",
        None,
        12,
        b"/maps/place-ceh.db",
    ],
)
def test_is_place_db_path_rejects_root_dotdot_foreign_empty_nonstr(bad):
    assert is_place_db_path(bad) is False


@pytest.mark.unit
def test_is_place_db_path_accepts_only_a_place_file():
    assert is_place_db_path("/maps/place-ceh.db") is True
    assert is_place_db_path(place_db_path("мастерская")) is True
    assert is_place_db_path("/maps/unnamed-1796742934.db") is True


@pytest.mark.unit
def test_registry_path_is_a_place_or_the_legacy_root():
    """В реестре карт допустимы путь места и наследие: карта, записанная до баз мест, лежит в нём."""
    assert is_map_db_path(place_db_path("цех")) is True
    assert is_map_db_path(unnamed_db_path(5)) is True
    assert is_map_db_path(LEGACY_DB_PATH) is True
    for bad in ("/maps/ceh/rtabmap.db", "/maps/rtabmap.db.back", "/etc/passwd", "", None, 7):
        assert is_map_db_path(bad) is False


@pytest.mark.unit
def test_same_place_path_follows_the_slug():
    assert same_place_path("хил-офис", "hil-ofis")
    assert same_place_path("Офис", "офис ")
    assert not same_place_path("офис", "цех")
    assert not same_place_path("офис", "..")


# ---------------------------------------------------------------- колонка maps.db_path


@pytest.mark.unit
def test_db_path_column_added_on_empty_db(tmp_path):
    db = str(tmp_path / "empty.db")
    store = WaypointStore(db_path=db)
    assert "db_path" in _columns(db, "maps")
    assert store.get_active_map() is None


@pytest.mark.unit
def test_db_path_migration_is_idempotent_on_already_migrated_db(tmp_path):
    db = str(tmp_path / "twice.db")
    WaypointStore(db_path=db)
    again = WaypointStore(db_path=db)
    again.create_map("цех", db_path=place_db_path("цех"))
    assert again.get_active_map()["db_path"] == place_db_path("цех")
    assert _columns(db, "maps").issuperset(
        {"map_id", "name", "created_at", "is_active", "db_path"}
    )


@pytest.mark.unit
def test_create_map_does_not_invent_a_path_from_the_name(tmp_path):
    """Путь в строке значит «узел открывал этот файл под эту карту». Владелец его из имени не считает."""
    store = WaypointStore(db_path=str(tmp_path / "maps.db"))
    store.create_map("мастерская")
    assert store.get_active_map()["name"] == "мастерская"
    assert store.get_active_map()["db_path"] is None
    store.create_map()
    assert store.get_active_map()["db_path"] is None
    assert store.ensure_active_map() == store.get_active_map_id()

    fresh = WaypointStore(db_path=str(tmp_path / "fresh.db"))
    fresh.ensure_active_map()
    assert fresh.get_active_map()["name"] == "default"
    assert fresh.get_active_map()["db_path"] is None


@pytest.mark.unit
def test_create_map_keeps_the_given_path_and_lists_it(tmp_path):
    store = WaypointStore(db_path=str(tmp_path / "maps.db"))
    store.create_map("цех", db_path="/maps/place-ceh.db")
    active = store.get_active_map()
    assert active["db_path"] == "/maps/place-ceh.db"
    assert store.list_maps()[0]["db_path"] == active["db_path"]


@pytest.mark.unit
@pytest.mark.parametrize(
    "bad", ["/maps/ceh/rtabmap.db", "/etc/passwd", "/maps/../secret.db", "ceh.db", "", 12]
)
def test_create_map_stores_null_for_a_path_that_is_not_a_map_file(tmp_path, bad):
    store = WaypointStore(db_path=str(tmp_path / "maps.db"))
    store.create_map("цех", db_path=bad)
    assert store.get_active_map()["name"] == "цех"
    assert store.get_active_map()["db_path"] is None


@pytest.mark.unit
def test_new_map_takes_its_file_from_the_older_rows(tmp_path):
    """Один файл - одна строка: геометрию прежней карты в этом файле заменила новая."""
    store = WaypointStore(db_path=str(tmp_path / "maps.db"))
    store.create_map("хил-офис", db_path="/maps/place-hil-ofis.db")
    store.create_map("цех", db_path="/maps/place-ceh.db")
    store.create_map("hil-ofis", db_path="/maps/place-hil-ofis.db")
    assert _paths(store) == {
        "hil-ofis": "/maps/place-hil-ofis.db",
        "цех": "/maps/place-ceh.db",
        "хил-офис": None,
    }


@pytest.mark.unit
def test_old_rows_without_path_still_read(tmp_path):
    """Строка, записанная до колонки, читается с ``db_path is None`` и не падает."""
    db = str(tmp_path / "legacy.db")
    with _open(db) as conn:
        conn.executescript(_DDL)
        conn.execute(
            "INSERT INTO maps (map_id, name, created_at, is_active) VALUES (?, ?, ?, 1)",
            ("old-id", "двор", 1.0),
        )
        conn.commit()
    assert "db_path" not in _columns(db, "maps")

    store = WaypointStore(db_path=db)
    active = store.get_active_map()
    assert active["map_id"] == "old-id"
    assert active["name"] == "двор"
    assert active["db_path"] is None
    assert store.list_maps()[0]["db_path"] is None


@pytest.mark.unit
def test_path_of_the_directory_layout_reads_as_no_path(tmp_path):
    """Инкремент 1 писал ``/maps/<место>/rtabmap.db`` из имени, а узел такой файл не открывал: это не путь карты."""
    db = str(tmp_path / "increment1.db")
    store = WaypointStore(db_path=db)
    map_id = store.create_map("кухня")
    with _open(db) as conn:
        conn.execute("UPDATE maps SET db_path = ? WHERE map_id = ?", ("/maps/kuhnja/rtabmap.db", map_id))
        conn.commit()
    assert store.get_active_map()["db_path"] is None
    assert store.list_maps()[0]["db_path"] is None


@pytest.mark.unit
def test_rename_map_does_not_move_db_path(tmp_path):
    """Файл остаётся за строкой: карта без имени, названная при завершении, живёт в своём файле."""
    store = WaypointStore(db_path=str(tmp_path / "maps.db"))
    map_id = store.create_map(None, db_path=unnamed_db_path(1796742934))
    assert store.rename_map(map_id, "хил-офис") is True
    active = store.get_active_map()
    assert active["name"] == "хил-офис"
    assert active["db_path"] == "/maps/unnamed-1796742934.db"


@pytest.mark.unit
def test_set_active_map_switches_only_to_an_existing_row(tmp_path):
    store = WaypointStore(db_path=str(tmp_path / "maps.db"))
    office = store.create_map("офис", db_path=place_db_path("офис"))
    workshop = store.create_map("цех", db_path=place_db_path("цех"))
    assert store.get_active_map_id() == workshop

    assert store.set_active_map(office) is True
    assert store.get_active_map()["name"] == "офис"
    assert [row["is_active"] for row in store.list_maps()] == [False, True]

    assert store.set_active_map("нет-такой") is False
    assert store.get_active_map()["name"] == "офис"


@pytest.mark.unit
def test_set_map_db_path_records_the_legacy_root_for_its_map(tmp_path):
    """Карта, что была в узле до баз мест, лежит в наследии: путь наследия пишется её строке, и только ей."""
    store = WaypointStore(db_path=str(tmp_path / "maps.db"))
    yard = store.create_map("двор")
    workshop = store.create_map("мастерская")
    assert store.set_map_db_path(workshop, LEGACY_DB_PATH) is True
    assert _paths(store) == {"мастерская": LEGACY_DB_PATH, "двор": None}

    assert store.set_map_db_path(yard, LEGACY_DB_PATH) is True
    assert _paths(store) == {"мастерская": None, "двор": LEGACY_DB_PATH}
    # активная карта от записи пути не меняется
    assert store.get_active_map_id() == workshop


@pytest.mark.unit
def test_set_map_db_path_refuses_a_bad_path_and_an_unknown_map(tmp_path):
    store = WaypointStore(db_path=str(tmp_path / "maps.db"))
    workshop = store.create_map("мастерская", db_path=place_db_path("мастерская"))
    assert store.set_map_db_path(workshop, "/maps/masterskaja/rtabmap.db") is False
    assert store.set_map_db_path(workshop, "/etc/passwd") is False
    assert store.set_map_db_path("нет-такой", LEGACY_DB_PATH) is False
    assert _paths(store) == {"мастерская": place_db_path("мастерская")}


@pytest.mark.unit
def test_adapter_passes_the_map_file_calls_through(tmp_path):
    from rob_box_mcp_tools.waypoint_adapter import WaypointAdapter

    adapter = WaypointAdapter(store=WaypointStore(db_path=str(tmp_path / "maps.db")))
    yard = adapter.create_map("двор")
    office = adapter.create_map("офис", db_path=place_db_path("офис"))
    assert adapter.get_active_map()["db_path"] == place_db_path("офис")
    assert adapter.set_map_db_path(yard, LEGACY_DB_PATH) is True
    assert adapter.set_active_map(yard) is True
    active = adapter.get_active_map()
    assert active["name"] == "двор" and active["db_path"] == LEGACY_DB_PATH
    assert adapter.set_active_map(office) is True
    assert adapter.get_active_map()["name"] == "офис"
