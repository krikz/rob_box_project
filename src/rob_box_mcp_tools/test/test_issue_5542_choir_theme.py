"""Хор ведёт голос, в котором звучит тема (#5542, хендофф 25.12, раздел 3).

В партитуре хор пел ту партию, что чаще других звучит верхней: у Greensleeves и Silent Night это подголосок. Рингтоны
того же произведения поиск уже нашёл, чтобы отсеять чужие партитуры; здесь — что они доходят от названия до раскладки.
"""

from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.engine.choir_find import piece_of
from rob_box_mcp_tools.engine.classic import ClassicPick
from rob_box_mcp_tools.engine.gen.choir_notes import order_song
from rob_box_mcp_tools.engine.piece import PieceChain, notes_only
from rob_box_mcp_tools.engine.piece_tune import PieceTune
from rob_box_mcp_tools.engine.search import ThemeHits
from rob_box_music.choice import DeterministicChooser
from rob_box_music.material import PartVoice, to_json
from rob_box_music.model import PitchEvent
from rob_box_music.works import SCORE, WorkCandidate

from .test_issue_3609_piece_tune import OTHER, TUNE, Model, Shelf, _query, _ringtone, _score
from .test_piece_fail_open import _records

pytestmark = pytest.mark.unit

RINGTONE = ("Greensleeves", "Traditional", TUNE)


def _line(notes, step=0):
    return tuple(PitchEvent(midi + step, float(n), 1.0, 2) for n, midi in enumerate((notes * 3)[:32]))


def _sung(folder, *ringtones):
    """«Спой хором greensleeves»: в партитуре тема — у второй партии, сверху и в первой — другое. Ответ — находка и
    песня, которую разложит дочерний процесс."""
    shelf = Shelf([("Greensleeves", "", OTHER)])
    score = shelf.materials["pdmx:0"]
    score = replace(score, melody=_line(OTHER, 12),
                    voices=(PartVoice("part:0", _line(OTHER)), PartVoice("part:1", _line(TUNE))))
    shelf.materials["pdmx:0"] = score
    path = folder / "score.json"
    path.write_text(to_json(score), encoding="utf-8")
    shelf.source = lambda _mid: (path, "folk")
    table = {f"ring{n}": (title, _ringtone(notes), artist) for n, (title, artist, notes) in enumerate(ringtones)}
    hits = ThemeHits(tuple(table), query=_query("greensleeves", {"greensleeves": "greensleeves"}))
    dj = SimpleNamespace(work_hits=lambda _work: hits, _scores=shelf)
    chain = PieceChain(dj, _records(table), lambda _word: ThemeHits(), lambda q, **_kw: ClassicPick(q, False, ""),
                       chooser=DeterministicChooser(Model()))
    pick, _played = chain.asked("greensleeves", "", 5)
    piece = piece_of(SimpleNamespace(_dj=dj, _pieces=chain), pick, ("greensleeves",))
    return pick, order_song(json.loads(json.dumps(piece.order(Path("choir.mp3")))))


def test_the_part_with_the_tune_of_the_ringtone_leads(tmp_path):
    pick, song = _sung(tmp_path, RINGTONE)
    assert (pick.source, pick.theme) == (SCORE, (_ringtone(TUNE),))
    assert [note[0] for note in song.lead] == [event.midi for event in _line(TUNE)]


def test_a_score_the_synth_cannot_play_keeps_its_ringtones():
    """Синт не собрал ничего («Лакримоза» на 12/8): песни нет, а ноты для хора есть — и тема в них известна."""
    asked = WorkCandidate("pdmx:0", SCORE, "Greensleeves", "")
    tune = PieceTune(refs=(_ringtone(TUNE),), materials={asked.id: _score(asked.id, "Greensleeves", "", TUNE)})
    pick = notes_only("greensleeves", [asked], tune, "нет аккордов")
    assert (pick.found, pick.melody_id, pick.theme) == (False, "pdmx:0", (_ringtone(TUNE),))


def test_without_a_ringtone_the_first_part_leads(tmp_path):
    pick, song = _sung(tmp_path)
    assert pick.theme == ()
    assert [note[0] for note in song.lead] == [event.midi for event in _line(OTHER)]
