"""Одиночная пьеса звучит в своём размере (#3609, ADR-0154 §3.6): партитуры и русские песни — на роботе.

Правило такта и длины нот проверяет ядро (``rob_box_music/test/test_issue_3609_song_meter.py``). Здесь — дорога от
заказа до программы: размер берётся из записи, вальс находится и играет, срок и сетка тактов считаются по его такту. И
то, что открылось вместе с размерами: какую часть симфонии играть и что за песня «Собачий вальс».
"""

from __future__ import annotations

from collections import defaultdict
from functools import partial

import pytest

from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary
from rob_box_mcp_tools.core.rtttl_ru import records
from rob_box_mcp_tools.engine.classic import pick_record, record_bar
from rob_box_mcp_tools.engine.player_owner import beat_fields
from rob_box_mcp_tools.engine.score_library import ScoreIndex
from rob_box_mcp_tools.engine.slot_memory import ready_answers, phrase_key
from rob_box_mcp_tools.engine.work_parts import by_fame, part_of
from rob_box_music.render.events import program_events
from rob_box_music.works import WorkCandidate, WorkRef, WorkWord

from .test_issue_3577_piece_titles import _row
from .test_issue_3609_title_by_words import Model, _order, _title, piece_chain, score_catalog, slot_parser

pytestmark = pytest.mark.unit

WALTZES = sorted(name for name, record in records().items() if record["meter"] == "3/4")


def _heard(program):
    """Роль → доли, на которых она звучит."""
    _parsed, events = program_events(program.code, program.form_beats)
    roles = {slot: role for role, slot in program.slots.items()}
    out = defaultdict(set)
    for event in events:
        out[roles[event.slot]].add(event.beat)
    return {role: sorted(beats) for role, beats in out.items()}


# ── русские песни на 3/4 ───────────────────────────────────────────────────────────────────────────────────────

@pytest.mark.parametrize("name", WALTZES)
def test_a_russian_waltz_plays_as_a_waltz(name):
    """«Александра», «Синий платочек»…: бочка — на каждой первой доле такта песни и нигде больше. Раньше их размер
    знал один хор, а синт вёл их под бочку 4/4."""
    record = records()[name]
    pick = pick_record(record, record["title"], record["title"], seed=3)
    assert pick.found, pick.reason
    assert record_bar(record) == pick.program.bar_beats == 3.0
    kick = _heard(pick.program)["kick"]
    assert kick == [kick[0] + 3 * i for i in range(len(kick))] and kick[0] % 3 == 0


def test_a_ringtone_without_a_meter_stays_in_four():
    record = {"name": "x", "title": "X", "rtttl": "x:d=4,o=5,b=120:c,d,e,f,g,a,b,c6"}
    assert record_bar(record) == 4.0
    assert pick_record(record, "X", "x", seed=1).program.bar_beats == 4.0


# ── заказ вальса из каталога партитур ──────────────────────────────────────────────────────────────────────────

NOTES = (("pdmx:flowers", "Waltz of the Flowers", "Tchaikovsky", (3, 4)),
         ("pdmx:morning", "Morning Mood", "Edvard Grieg", (6, 8)))


@pytest.fixture(scope="module")
def archive(tmp_path_factory):
    return RtttlLibrary(db_path=str(tmp_path_factory.mktemp("meters") / "voice_memory.db"))


@pytest.fixture(scope="module")
def pieces(tmp_path_factory, archive):
    return piece_chain(archive, score_catalog(tmp_path_factory.mktemp("meters_scores"), NOTES))


@pytest.mark.parametrize(("text", "work", "title"), [
    ("сыграй вальс цветов", "Waltz of the Flowers", "Waltz of the Flowers"),
    ("сыграй утро грига", "Morning Mood", "Morning Mood"),
])
def test_a_piece_in_three_or_six_is_played_and_not_refused(archive, pieces, text, work, title):
    """«Ноты «Вальса цветов» есть, но сыграть их у меня не выходит» — отвечал робот до 0.7.262."""
    parser = partial(slot_parser, archive, pieces._dj._scores, pieces)
    result = _order(parser(Model({text: {"work": work}}, {text: {"work": work}})), pieces, text)
    assert result.success and _title(result) == title


# ── такт пьесы в событии «заиграло» ────────────────────────────────────────────────────────────────────────────

def test_started_tells_the_bar_of_the_piece():
    """Речь поверх музыки ставится на её такт: у вальса он в три доли."""
    snap = {"bpm": 120.0, "late_beats": 0.0, "latency_s": 0.0}
    assert beat_fields({**snap, "bar_beats": 3.0}, 10.0)["bar_beats"] == 3.0
    assert beat_fields(snap, 10.0)["bar_beats"] == 4.0


# ── какую часть симфонии играть ────────────────────────────────────────────────────────────────────────────────

@pytest.mark.parametrize(("title", "part"), [
    ("Mozart Symphony No. 40 - II - Andante", 2),
    ("Mozart: Symphony No. 40 in G Minor K. 550: I. Molto Allegro", 1),
    ("String Quartet no. 5 Movement 2", 2),
    ("Beethoven Symphony No. 9 (4th movement) Piano solo with chorus", 4),
    ("Brahms Symphony 1 first movement", 1),
    ("Rousseau: Vivaldi ''Summer'' 3rd Mvt.", 3),
    ("Ed Sheeran - I See Fire", None),
    ("Kingdom Hearts II", None),
    ("Howl's Moving Castle", None),
])
def test_the_number_of_the_part_is_read_from_the_title(title, part):
    assert part_of(title) == part


#: Сороковая Моцарта в индексе робота 26.12: просмотры, такты и размер каждой части.
FORTIETH = [
    _row("one", "Mozart Symphony No. 40 - I - Allegro molto", "W. A. MOZART", 16099, 299, "2/2", rating=4.83),
    _row("two", "Mozart Symphony No. 40 - II - Andante", "W. A. Mozart", 1358, 123, "6/8", rating=4.83),
    _row("three", "Mozart Symphony No. 40 - III - Menuetto", "W. A. Mozart", 907, 84, "3/4", rating=4.83),
]


def test_the_whole_symphony_is_ordered_by_fame_and_not_by_length():
    """Пока 6/8 не играли, вторая часть проигрывала первой по размеру; теперь её выбирал бы штраф за длину."""
    words = tuple(WorkWord((word,), (word,), word) for word in ("symphony", "40"))
    found = ScoreIndex(FORTIETH).work_candidates(WorkRef(title=words))
    assert [c.id for c in found][0] == "pdmx:one"


def test_length_still_counts_when_there_is_nothing_to_choose_a_part_from():
    whole = WorkCandidate("a", "score", "Mozart Symphony No. 40 - I - Allegro", title_match=1.0, long=1.0)
    assert by_fame({0: whole}) == {0: whole}
    other = WorkCandidate("b", "score", "Sonata - II - Andante", title_match=0.0, long=1.0)
    assert by_fame({0: whole, 1: other}) == {0: whole, 1: other}, "часть другого произведения — не выбор"


# ── «Собачий вальс» ────────────────────────────────────────────────────────────────────────────────────────────

def test_the_dog_waltz_is_known_by_its_tune_not_by_a_translation(archive):
    """Дословный перевод вёл к «The Dog Wrestler Waltz». Мелодия «Собачьего вальса» записана в архиве как «Chopsticks»:
    ми-ре-соль, соль, соль."""
    record = archive.get(ready_answers()[phrase_key("собачий вальс")]["work"])
    assert record["rtttl"].split(":")[2].startswith("16e6,16d6,8g,16g6")
