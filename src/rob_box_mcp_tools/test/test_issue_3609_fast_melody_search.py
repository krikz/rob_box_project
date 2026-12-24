"""#3609: поиск мелодии по словам не просматривает всю базу и находит то же, что находил ``LIKE``.

Живой прогон 23.12.2026: на заказ «сыграй В пещере горного короля» поиск мелодий занял 643 мс — пятнадцать отборов, и
каждый просматривал таблицу из 10 тысяч записей вместе с нотами.
"""

from __future__ import annotations

import sqlite3
from typing import List

import pytest

from rob_box_mcp_tools.core import rtttl_names
from rob_box_mcp_tools.core.rtttl_catalog import add_melody, purge_web_melodies
from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary
from rob_box_mcp_tools.engine.search import theme_search

NOTES = "Zvonok:d=4,o=5,b=120:c,e,g,c6"


@pytest.fixture(scope="module")
def library(tmp_path_factory):
    """Настоящий архив из пакета."""
    return RtttlLibrary(db_path=str(tmp_path_factory.mktemp("rtttl") / "melodies.db"))


@pytest.fixture()
def statements(library):
    """Запросы, которые поиск отправил в базу."""
    seen: List[str] = []
    library._conn.set_trace_callback(seen.append)
    yield seen
    library._conn.set_trace_callback(None)


def _by_like(conn: sqlite3.Connection, tokens: List[str], cap: int) -> List[tuple]:
    """Кандидаты прежними запросами: все слова — без предела, затем любое слово — первые ``cap``."""
    fields = ("name", "title", "artist", "tags", "rtttl_name")
    clauses = ["(" + " OR ".join(f"lower({field}) LIKE ?" for field in fields) + ")" for _token in tokens]
    params = [f"%{token}%" for token in tokens for _field in fields]
    select = "SELECT id, name, title, artist, source, tags, rtttl_name, rtttl FROM rtttl_melodies WHERE "
    every = conn.execute(select + " AND ".join(clauses), params).fetchall() if len(tokens) > 1 else []
    some = conn.execute(select + " OR ".join(clauses) + " LIMIT ?", params + [cap]).fetchall()
    return list(dict.fromkeys(tuple(row) for row in [*every, *some]))


@pytest.mark.parametrize("tokens, cap", [
    (["hall", "mountain", "king"], 2000),
    (["still", "dre"], 2000),
    (["russia", "anthem"], 50),  # частое слово: полные совпадения стоят впереди первых пятидесяти
    (["dam", "dam"], 2000),
    (["e"], 500),  # одно слово почти у всех записей - предел действует
    (["movie"], 2000),  # слово из тегов
    (["zzz", "mario"], 2000),
    (["zzz"], 2000),
])
def test_same_records_in_same_order_as_like(library, tokens, cap):
    found = library._candidates(tokens, cap)

    assert [tuple(row) for row in found] == _by_like(library._conn, tokens, cap)


@pytest.mark.parametrize("theme, name", [
    ("в пещере горного короля", "mountainking"),
    ("к элизе", "furelise"),
    ("полёт валькирий", "rideofth"),
])
def test_search_reads_only_found_records(library, statements, theme, name):
    library.search("mario")  # слова архива уже прочитаны
    statements.clear()

    assert name in theme_search(library, theme).names
    assert not [sql for sql in statements if "LIKE" in sql]
    assert not [sql for sql in statements if rtttl_names._NAMES in sql]


def test_word_weight_counts_names_without_tags(library):
    counted = library._conn.execute(
        "SELECT COUNT(*) FROM rtttl_melodies WHERE lower(name) LIKE '%movie%' OR lower(title) LIKE '%movie%' "
        "OR lower(artist) LIKE '%movie%' OR lower(rtttl_name) LIKE '%movie%'").fetchone()[0]

    assert library.document_frequency("movie") == counted


def test_added_and_purged_melody_is_seen_at_once(tmp_path):
    here = RtttlLibrary(db_path=str(tmp_path / "melodies.db"))
    there = RtttlLibrary(db_path=str(tmp_path / "melodies.db"))
    assert here.search("dvernoyzvonok") == there.search("dvernoyzvonok") == []

    add_melody(here, NOTES, "dvernoyzvonok", source="web", tags=["web", "звонок"])
    assert [record["name"] for record in here.search("dvernoyzvonok")] == ["dvernoyzvonok"]
    assert [record["name"] for record in there.search("dvernoyzvonok")] == ["dvernoyzvonok"]  # писало чужое соединение

    assert purge_web_melodies(there, "звонок", ttl_s=0.0, keep_tag="проверено") == 1
    assert here.search("dvernoyzvonok") == there.search("dvernoyzvonok") == []


def test_words_kept_are_bounded(library):
    for word in sorted(library.vocabulary())[: rtttl_names._WORDS_KEPT + 20]:
        library.search(word)

    assert len(library._names._found) <= rtttl_names._WORDS_KEPT


def test_exact_name_is_read_by_index(library):
    plan = library._conn.execute(
        "EXPLAIN QUERY PLAN SELECT * FROM rtttl_melodies WHERE lower(name) = ? LIMIT 1", ("mario",)).fetchall()

    assert "idx_rtttl_melodies_lname" in " ".join(str(row["detail"]) for row in plan)
    assert library.get("MountainKing")["name"] == "mountainking"
