"""Хор поёт слова песни: ноты со словами ищет код (#5542, хендофф 25.12, раздел 4).

Слова под нотами есть у 17 843 партитур из 139 549, у 7 594 — английские, а голос Химеры читает по английскому словарю.
Поиск ставит первой ту партитуру песни, что известнее, и слов в ней обычно нет.
"""

from __future__ import annotations

import json
import sqlite3
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.engine.choir_find import piece_of
from rob_box_mcp_tools.engine.classic import ClassicPick
from rob_box_mcp_tools.engine.gen.choir_notes import order_song
from rob_box_mcp_tools.engine.piece import PieceChain
from rob_box_mcp_tools.engine.score_library import INDEX_FILE, ScoreLibrary
from rob_box_mcp_tools.engine.search import ThemeHits
from rob_box_music.choice import DeterministicChooser
from rob_box_music.material import SungPart, to_json
from rob_box_music.works import WorkRef, WorkWord

from .test_adr0154_pr5_score_search import make_library, synthetic
from .test_issue_3609_piece_tune import OTHER, ROUGH, TUNE, Model, Shelf, _query, _ringtone
from .test_piece_fail_open import _records

pytestmark = pytest.mark.unit

ENGLISH = "silent night holy night all is calm all is bright"
GERMAN = "stille nacht heilige nacht alles schläft einsam wacht"
#: Мелодия заказа, где чужих нот треть: годность 0,67.
FAINT = (*TUNE[:8], 71, 71, 70, 66)
RINGTONE = ("Silent Night", "Traditional", TUNE)
PLAIN = ("Silent Night", "", TUNE)


def _worded(score, words):
    """Партитура, где под мелодией поют ``words``: слово — нота."""
    verse = tuple((note, word, True) for note, word in enumerate(words.split()))
    return replace(score, sung=(SungPart("part:0", "Soprano", score.melody, verses=(verse,)),))


def _ask(folder, scores, ringtones=(), words=()):
    """«Спой хором silent night»: ``words`` — слова партитуры с таким номером. Ответ — находка и песня для раскладки."""
    shelf = Shelf(scores)
    for number, text in dict(words).items():
        shelf.materials[f"pdmx:{number}"] = _worded(shelf.materials[f"pdmx:{number}"], text)

    def source(material_id):
        path = folder / f"{material_id.replace(':', '_')}.json"
        path.write_text(to_json(shelf.materials[material_id]), encoding="utf-8")
        return path, "folk"

    shelf.source = source
    table = {f"ring{n}": (title, _ringtone(notes), artist) for n, (title, artist, notes) in enumerate(ringtones)}
    hits = ThemeHits(tuple(table), query=_query("silent night", {"silent": "silent", "night": "night"}))
    dj = SimpleNamespace(work_hits=lambda _work: hits, _scores=shelf)
    chain = PieceChain(dj, _records(table), lambda _word: ThemeHits(), lambda q, **_kw: ClassicPick(q, False, ""),
                       chooser=DeterministicChooser(Model(silent=True)))
    pick, _played = chain.asked("silent night", "", 5)
    piece = piece_of(SimpleNamespace(_dj=dj, _pieces=chain), pick, ("silent night",))
    return pick, order_song(json.loads(json.dumps(piece.order(Path("choir.mp3")))))


@pytest.mark.parametrize("ringtones", [(RINGTONE,), ()])
def test_the_choir_takes_the_notes_with_words_and_the_synth_keeps_its_own(tmp_path, ringtones):
    """Пока хор раскладывают, играет то же, что на «сыграй»; ноты со словами — той же песни, с рингтоном и без него."""
    pick, song = _ask(tmp_path, [PLAIN, ("Silent Night SATB", "", TUNE)], ringtones, {1: ENGLISH})
    assert (pick.found, pick.melody_id, pick.sung) == (True, "pdmx:0", "pdmx:1")
    assert [syllable for _beat, syllable, _end in song.lyrics[0]] == ENGLISH.split()


@pytest.mark.parametrize("ringtones", [(RINGTONE,), ()])
def test_another_song_of_that_name_does_not_lend_its_words(tmp_path, ringtones):
    pick, song = _ask(tmp_path, [PLAIN, ("Silent Night, Lonely Night", "", OTHER)], ringtones, {1: ENGLISH})
    assert (pick.melody_id, pick.sung, song.lyrics) == ("pdmx:0", "", ())


@pytest.mark.parametrize("title, notes, words, same", [
    ("Silent Night", FAINT, ENGLISH, True),  # зовётся как заказ и поёт своё название: гитарного перебора в ней нет
    ("Silent Night", FAINT, "all is calm all is bright", False),
    ("Silent Night", ROUGH, "all is calm all is bright", True),
    ("Silent Night SATB", ROUGH, ENGLISH, False),  # в названии лишнее — нот должно совпасть больше
    ("Silent Night SATB", TUNE, ENGLISH, True),
])
def test_the_further_the_title_the_more_notes_have_to_match(tmp_path, title, notes, words, same):
    pick, _song = _ask(tmp_path, [PLAIN, (title, "", notes)], words={1: words})
    assert (pick.melody_id, pick.sung) == ("pdmx:0", "pdmx:1" if same else "")


def test_a_song_known_only_as_a_ringtone_gets_words_from_the_score(tmp_path):
    """Партитура со словами без аккордов синту не по силам: пока играет рингтон, а споёт хор по ней."""
    shelf = [("Silent Night", "", TUNE)]
    pick, song = _ask(tmp_path, shelf, (RINGTONE,), {0: ENGLISH})
    assert pick.sung == "pdmx:0" and pick.theme == (_ringtone(TUNE),)
    assert len(song.lyrics[0]) == len(ENGLISH.split())


def test_words_the_voice_cannot_read_are_not_looked_for(tmp_path):
    pick, _song = _ask(tmp_path, [PLAIN, ("Silent Night (Stille Nacht)", "", TUNE)], (RINGTONE,), {1: GERMAN})
    assert pick.sung == ""


# ── индекс ──

SILENT = WorkRef(title=(WorkWord(("silent",)), WorkWord(("night",))))


def _library(folder):
    return make_library(folder, [synthetic("pdmx:plain", "Silent Night"),
                                 _worded(synthetic("pdmx:sung", "Silent Night"), ENGLISH),
                                 _worded(synthetic("pdmx:german", "Silent Night"), GERMAN)])


def test_the_library_finds_the_scores_with_words_to_sing(tmp_path):
    library = _library(tmp_path)
    assert {found.id for found in library.work_candidates(SILENT)} == {"pdmx:plain", "pdmx:sung", "pdmx:german"}
    assert [found.id for found in library.work_candidates(SILENT, sung=True)] == ["pdmx:sung"]


def test_a_library_older_than_the_words_still_opens(tmp_path):
    """Пак, собранный раньше: столбца ``words`` нет — партитуры ищутся, а о словах никто не знает."""
    _library(tmp_path)
    conn = sqlite3.connect(str(tmp_path / INDEX_FILE))
    conn.execute("ALTER TABLE score_index DROP COLUMN words")
    conn.commit()
    conn.close()
    library = ScoreLibrary(str(tmp_path))
    assert len(library.work_candidates(SILENT)) == 3
    assert library.work_candidates(SILENT, sung=True) == []
