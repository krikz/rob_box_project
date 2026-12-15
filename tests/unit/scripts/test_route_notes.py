"""Скрипт записной книжки маршрута ``scripts/dialog/route_notes.py`` (#5756, шаг 2в).

Слово владельца 14.12.2026 21:29Z: «Можно для теста уже положить память. Об успешных продажах и кто что говорил и
кто хамил». Скрипт кладёт записи в базу инструментов под владельцем ``knowledge.ROUTE_NOTES_PERSON`` - тем же
``VoiceMemory.save_fact``, что тул ``memory_save``. Здесь - настоящая ``VoiceMemory`` во временном файле: посев
находится поиском по имени точки, повторный посев не двоит записи, ``clear`` убирает только посеянное.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "dialog"))

import route_notes  # noqa: E402
from rob_box_dialog import knowledge as kn  # noqa: E402

SEED = REPO / "scripts" / "dialog" / "route_notes_stand_floor.yaml"
PLACES = ("аудитория 101", "столовая", "аудитория 102", "деканат", "холл")


@pytest.fixture()
def db(tmp_path):
    return str(tmp_path / "voice_memory.db")


@pytest.fixture()
def memory(db):
    opened = route_notes.open_memory(db)
    yield opened
    opened.close()


def found(memory, place):
    hits = memory.search(place, limit=kn.ROUTE_NOTES_READ_LIMIT, speaker_id=kn.ROUTE_NOTES_PERSON)
    return [hit["content"] for hit in hits]


def test_seed_of_the_stand_floor_has_notes_for_each_of_the_five_places_and_names_everyone():
    data = yaml.safe_load(SEED.read_text(encoding="utf-8"))
    notes = route_notes.load_notes(SEED)
    for place in PLACES:
        assert any(note.startswith(f"{place}:") for note in notes), f"нет записи о месте {place}"
    for person in data["people"]:
        assert person["place"] in PLACES
        about = [note for note in notes if note.startswith(f"{person['place']}:") and person["name"] in note]
        assert about, f"нет записи о {person['name']} в месте {person['place']}"
    assert any("нахамил" in note for note in notes) and any("купил" in note for note in notes)


def test_seeded_notes_are_found_by_the_name_of_the_place_first(memory):
    added = route_notes.seed(memory, route_notes.load_notes(SEED))
    assert len(added) == len(route_notes.load_notes(SEED))
    for place in PLACES:
        own = [note for note in added if note.startswith(f"{place}:")]
        assert found(memory, place)[: len(own)] and set(found(memory, place)[: len(own)]) == set(own), place


def test_seeding_twice_adds_nothing(memory):
    notes = route_notes.load_notes(SEED)
    route_notes.seed(memory, notes)
    assert route_notes.seed(memory, notes) == []
    assert len(route_notes.notes_of(memory)) == len(notes)


def test_clear_removes_the_seed_and_keeps_what_the_robot_wrote_and_what_people_said(
    memory,
):
    route_notes.seed(memory, route_notes.load_notes(SEED))
    own = "холл: Фёдор Иванович взял ещё один календарь"
    memory.save_fact(own, category="general", speaker_id=kn.ROUTE_NOTES_PERSON)
    memory.save_fact("Саша любит зелёный чай", category="preference", speaker_id="p-sasha")
    assert route_notes.clear(memory) == len(route_notes.load_notes(SEED))
    assert [row["fact"] for row in route_notes.notes_of(memory)] == [own]
    assert [row["fact"] for row in memory.get_facts(speaker_id="p-sasha")] == ["Саша любит зелёный чай"]


def test_clear_all_removes_the_notes_of_the_robot_too_but_never_the_facts_of_people(memory, db, capsys):
    route_notes.seed(memory, route_notes.load_notes(SEED))
    memory.save_fact(
        "холл: Фёдор Иванович взял ещё один календарь", category="general", speaker_id=kn.ROUTE_NOTES_PERSON
    )
    memory.save_fact("Саша любит зелёный чай", category="preference", speaker_id="p-sasha")
    assert route_notes.main(["--db", db, "clear", "--all"]) == 0
    assert f"убрано записей: {len(route_notes.load_notes(SEED)) + 1}" in capsys.readouterr().out
    assert route_notes.notes_of(memory) == []
    assert [row["fact"] for row in memory.get_facts(speaker_id="p-sasha")] == ["Саша любит зелёный чай"]


def test_facts_of_people_and_ownerless_legacy_rows_are_not_notes(memory):
    memory.save_fact("Саша преподаёт в аудитории 101", category="general", speaker_id="p-sasha")
    memory.save_fact("общий факт старой базы", category="general", speaker_id=None)
    assert route_notes.notes_of(memory) == []


def test_command_line_seeds_lists_and_clears(db, capsys):
    assert route_notes.main(["--db", db, "seed", str(SEED)]) == 0
    seeded = capsys.readouterr().out
    assert f"положено записей: {len(route_notes.load_notes(SEED))}" in seeded and "аудитория 101: Костя" in seeded
    assert route_notes.main(["--db", db, "list"]) == 0
    assert f"[{route_notes.SEED_CATEGORY}] холл: Фёдор Иванович" in capsys.readouterr().out
    assert route_notes.main(["--db", db, "clear"]) == 0
    cleared = capsys.readouterr().out
    assert f"убрано посеянных записей: {len(route_notes.load_notes(SEED))}" in cleared
    assert f"в записной книжке {kn.ROUTE_NOTES_PERSON}: 0" in cleared


def test_file_without_a_list_of_notes_is_refused(tmp_path):
    bad = tmp_path / "bad.yaml"
    bad.write_text("notes: одна строка, а не список\n", encoding="utf-8")
    with pytest.raises(ValueError):
        route_notes.load_notes(bad)
