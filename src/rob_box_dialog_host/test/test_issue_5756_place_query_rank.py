"""Поиск фактов по запросу из нескольких слов: факт со всеми словами - выше факта с одним (rob_box_project#5756).

Записи записной книжки маршрута код ищет по имени точки (``turn.recall_place``): «аудитория 101». Счёт факта
режется потолком 1.0, и по нему запись про аудиторию 101 не отличалась от записи про аудиторию 102 - первыми шли
более свежие, то есть чужие для этой остановки.
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog_host.voice_memory import VoiceMemory, fact_match_strength, fact_overlap_score

ROOM_101 = [
    "аудитория 101: Костя нахамил, ничего не купил",
    "аудитория 101: Анна Петровна купила два блокнота",
]
ROOM_102 = [
    "аудитория 102: Игорь купил кружку",
    "аудитория 102: Дима сказал «потом»",
]


@pytest.fixture()
def notebook(tmp_path):
    memory = VoiceMemory(str(tmp_path / "voice_memory.db"), ollama_base_url="http://127.0.0.1:9")
    for note in ROOM_101 + ROOM_102:  # записи про 102 свежее
        memory.save_fact(note, category="general", speaker_id=kn.ROUTE_NOTES_PERSON)
    memory.save_fact("Саша преподаёт в аудитории 101", category="general", speaker_id="p-sasha")
    yield memory
    memory.close()


def found(memory, query, limit):
    return [row["content"] for row in memory.search(query, limit=limit, speaker_id=kn.ROUTE_NOTES_PERSON)]


def test_notes_of_the_asked_room_come_before_the_fresher_notes_of_another_room(notebook):
    assert sorted(found(notebook, "аудитория 101", limit=2)) == sorted(ROOM_101)
    assert sorted(found(notebook, "аудитория 102", limit=2)) == sorted(ROOM_102)
    everything = found(notebook, "аудитория 101", limit=kn.ROUTE_NOTES_READ_LIMIT)
    assert sorted(everything[:2]) == sorted(ROOM_101) and sorted(everything[2:]) == sorted(ROOM_102)


def test_notes_of_one_person_are_never_found_for_another(notebook):
    assert "Саша преподаёт в аудитории 101" not in found(notebook, "аудитория 101", limit=10)


def test_score_of_a_hit_keeps_its_ceiling(notebook):
    hits = notebook.search("аудитория 101", limit=10, speaker_id=kn.ROUTE_NOTES_PERSON)
    assert [hit["score"] for hit in hits] == [1.0] * 4, "счёт в выдаче - прежний, с потолком"
    assert {hit["source"] for hit in hits} == {"fact"}


def test_strength_counts_every_word_of_the_query_and_score_is_capped():
    both, one = ["аудитория", "101"], ["аудитория"]
    assert fact_match_strength(ROOM_101[0], both) == 2.0 and fact_match_strength(ROOM_102[0], both) == 1.0
    assert fact_overlap_score(ROOM_101[0], both) == fact_overlap_score(ROOM_102[0], both) == 1.0
    assert fact_match_strength(ROOM_101[0], one) == 1.0 and fact_match_strength("холл: пусто", both) == 0.0
    assert fact_match_strength("луковицу не ест", ["лук"]) == 0.5, "подстрока - половина, как в счёте"
