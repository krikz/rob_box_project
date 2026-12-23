"""Тесты поющих линий ``score_sung.py`` (#5542) на синтетических MusicXML, через весь импортёр ``build_material``.

Запуск и окружение — как у ``test_score_import.py``. Такт пишется строкой: «C5/1/Ка- D5/1/тю- R/2» — высота, длина в
четвертях, слог; дефис в конце — слово не кончилось, «C5+A4» — аккорд, «C5~ ~C5» — лига.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

pytest.importorskip("music21")
sys.path.insert(0, str(Path(__file__).resolve().parent))

from music21 import chord, converter, dynamics, expressions, instrument, meter, note, stream, tie  # noqa: E402

import score_import as si  # noqa: E402
from rob_box_music import material as mt  # noqa: E402

CHOIR, PIANO, SAX = 52, 0, 65
META = {"material_id": "local:deadbeef", "license": "PD", "composer": "", "source": "synthetic", "title": "x"}
#: Восемь тактов песни по две половинных: у каждой ноты слог, слово — из двух слогов.
TUNE = ["C5/2/ла- D5/2/ду", "E5/2/ра- C5/2/но", "F5/2/ве- E5/2/чер", "D5/2/по- D5/2/ле"] * 2


def _element(text):
    pitch, length, *words = text.split("/")
    names = pitch.strip("~").split("+")
    one = note.Note(names[0]) if len(names) == 1 else chord.Chord(names)
    one.quarterLength = float(length)
    if "~" in pitch:
        one.tie = tie.Tie("start" if pitch.endswith("~") else "stop")
    for number, word in enumerate(words, start=1):
        if word:
            one.addLyric(word, number)
    return one


def _part(title, bars, program=CHOIR, ts="4/4", pickup=""):
    """Партия: такты ``bars`` (кортеж строк — голоса одного стана) размера ``ts`` и затакт ``pickup`` перед ними."""
    part = stream.Part()
    voice = instrument.Instrument(title)
    voice.midiProgram, voice.partName = program, title
    part.insert(0, voice)
    part.partName = title
    for number, bar in enumerate([pickup, *bars] if pickup else bars, start=0 if pickup else 1):
        measure = stream.Measure(number=number)
        if not len(part.getElementsByClass("Measure")):
            measure.append(meter.TimeSignature(ts))
        if isinstance(bar, tuple):
            for one in bar:
                voice = stream.Voice()
                voice.append([_element(text) for text in one.split()])
                measure.insert(0, voice)
        else:
            measure.append([_element(text) for text in bar.split()])
        if number == 0:
            measure.padAsAnacrusis()
        part.append(measure)
    return part


def _build(tmp_path, *parts):
    score = stream.Score()
    for part in parts:
        score.insert(0, part)
    path = tmp_path / "song.musicxml"
    score.write("musicxml", fp=str(path))
    material, _info = si.build_material(converter.parse(str(path)), META)
    assert mt.from_json(mt.to_json(material)) == material
    return material


def _bare(bars):
    """Те же такты без слов."""
    return [" ".join("/".join(text.split("/")[:2]) for text in bar.split()) for bar in bars]


def _lower(bars, semitones):
    out = []
    for bar in bars:
        moved = [text.split("/") for text in bar.split()]
        out.append(" ".join("/".join([str(note.Note(one[0]).pitch.transpose(-semitones)), *one[1:]]) for one in moved))
    return out


# ── кто поёт ──────────────────────────────────────────────────────────────────────────────────────────────────

def test_choir_keeps_every_voice_with_words_and_leaves_the_accompaniment_out(tmp_path):
    choir = [_part(title, _lower(TUNE, shift)) for title, shift in
             (("Soprano", 0), ("Alto", 5), ("Tenor", 12), ("Bass", 21))]
    material = _build(tmp_path, *choir, _part("Piano", _bare(_lower(TUNE, 7)), PIANO))
    assert [(line.name, line.title) for line in material.sung] == [
        ("part:0", "Soprano"), ("part:1", "Alto"), ("part:2", "Tenor"), ("part:3", "Bass")]
    soprano = material.sung[0]
    assert [event.midi for event in soprano.events[:4]] == [72, 74, 76, 72]
    assert soprano.verses[0][:4] == ((0, "ла", False), (1, "ду", True), (2, "ра", False), (3, "но", True))
    assert len(soprano.verses) == 1


def test_choir_without_words_still_sings_and_one_voice_without_words_does_not(tmp_path):
    lines = [_part("S", _bare(TUNE)), _part("A", _bare(_lower(TUNE, 5)))]
    material = _build(tmp_path, *lines)
    assert [line.verses for line in material.sung] == [(), ()]
    assert _build(tmp_path, lines[0]).sung == ()


def test_instruments_named_like_voices_do_not_sing(tmp_path):
    material = _build(tmp_path, _part("Alto Sax", _bare(TUNE), SAX), _part("Bass Guitar", _bare(_lower(TUNE, 24)), 33),
                      _part("Tenor Trombone", _bare(_lower(TUNE, 12)), 57))
    assert material.sung == ()


def test_hymn_on_two_staves_sings_four_lines_though_only_the_top_has_words(tmp_path):
    upper = [bar.replace("C5/", "C5+G4/").replace("D5/", "D5+B4/").replace("E5/", "E5+G4/").replace("F5/", "F5+A4/")
             for bar in TUNE]
    lower = [bar.replace("C5/", "E4+C3/").replace("D5/", "G3+G2/").replace("E5/", "C4+C3/").replace("F5/", "C4+F2/")
             for bar in _bare(TUNE)]
    material = _build(tmp_path, _part("Piano", upper, PIANO), _part("Piano", lower, PIANO))
    assert [line.name for line in material.sung] == ["part:0.0", "part:0.1", "part:1.0", "part:1.1"]
    assert [bool(line.verses) for line in material.sung] == [True, True, False, False]
    assert [line.events[0].midi for line in material.sung] == [72, 67, 64, 48]


def test_piano_figuration_under_a_song_does_not_sing(tmp_path):
    figure = ["C4/0.5 E4/0.5 G4/0.5 E4/0.5 C4/0.5 E4/0.5 G4/0.5 E4/0.5"] * 8
    material = _build(tmp_path, _part("Voice", TUNE, PIANO), _part("Piano", figure, PIANO))
    assert [line.title for line in material.sung] == ["Voice"]


def test_line_repeating_another_an_octave_lower_is_sung_once(tmp_path):
    material = _build(tmp_path, _part("Voice", TUNE), _part("Piano", _lower(TUNE, 12), PIANO))
    assert [line.title for line in material.sung] == ["Voice"]


def test_two_voices_on_one_staff_are_two_lines(tmp_path):
    bars = [(top, low) for top, low in zip(TUNE, _bare(_lower(TUNE, 5)))]
    material = _build(tmp_path, _part("Sopranos Altos", bars))
    assert [line.name for line in material.sung] == ["part:0.0", "part:0.1"]
    assert [line.events[0].midi for line in material.sung] == [72, 67]


# ── слова ─────────────────────────────────────────────────────────────────────────────────────────────────────

def test_every_verse_is_kept_and_the_refrain_is_the_same_in_each(tmp_path):
    verse = ["C5/2/ла-/ми- D5/2/ду/ре", "E5/2/ра-/лу- C5/2/но/на",
             "F5/2/ве-/ут- E5/2/чер/ро", "D5/2/по-/ре- D5/2/ле/ка"]
    refrain = ["G5/2/ой G5/2/да", "F5/2/ой F5/2/да", "E5/2/ой D5/2/да", "C5/4/ой"]
    line, = _build(tmp_path, _part("Voice", verse + refrain)).sung
    first, second = (" ".join(text for _note, text, _end in words) for words in line.verses)
    assert first == "ла ду ра но ве чер по ле ой да ой да ой да ой"
    assert second == "ми ре лу на ут ро ре ка ой да ой да ой да ой"


def test_pickup_is_sung_before_the_first_bar(tmp_path):
    line, = _build(tmp_path, _part("Voice", TUNE, pickup="G4/1/Ой,")).sung
    assert (line.events[0].beat, line.events[0].midi, line.events[1].beat) == (-1.0, 67, 0.0)
    assert line.verses[0][0] == (0, "Ой,", True)


def test_tied_notes_are_one_note_and_a_melisma_has_no_syllable(tmp_path):
    bars = ["C5/2 C5~/2/ла-", "~C5/2 D5/2/ду", "E5/2 F5/2/ве-", *TUNE[3:]]
    line, = _build(tmp_path, _part("Voice", bars)).sung
    assert [(event.midi, event.dur_beats) for event in line.events[:4]] == [(72, 2.0), (72, 4.0), (74, 2.0), (76, 2.0)]
    assert line.verses[0][:3] == ((1, "ла", False), (2, "ду", True), (4, "ве", False))


def test_verse_number_credit_and_hand_typed_hyphen_are_not_part_of_a_syllable(tmp_path):
    song = _part("Voice", TUNE)
    notes = list(song.recurse().notes)
    for at, text in ((0, "1. Ой"), (1, "By Genevan Psalter, 1551"), (2, "cor-"), (3, "__")):
        notes[at].lyrics = [note.Lyric(text=text, number=1, applyRaw=True)]
    line, = _build(tmp_path, song).sung
    assert line.verses[0][:3] == ((0, "Ой", True), (2, "cor", False), (4, "ве", False))


def test_words_outside_the_kept_bars_leave_nothing_to_sing(tmp_path):
    """Слова только в коротком вступлении на 3/4, а материал — длинный участок 4/4: петь нечего."""
    part = _part("Piano", ["C5/1/ла- D5/1/ду E5/1/ра", "C5/1/но D5/1/ве- E5/1/чер"], PIANO, ts="3/4")
    for number, bar in enumerate(_bare(TUNE), start=3):
        measure = stream.Measure(number=number)
        if number == 3:
            measure.append(meter.TimeSignature("4/4"))
        measure.append([_element(text) for text in bar.split()])
        part.append(measure)
    material = _build(tmp_path, part)
    assert material.meter == (4, 4) and material.sung == ()


# ── громкость ─────────────────────────────────────────────────────────────────────────────────────────────────

def test_letters_wedges_and_words_give_the_loudness_of_the_line(tmp_path):
    song = _part("Voice", TUNE)
    bars = list(song.getElementsByClass("Measure"))
    notes = list(song.recurse().notes)
    bars[0].insert(0, dynamics.Dynamic("p"))
    bars[2].insert(0, dynamics.Dynamic("ffff"))
    bars[3].insert(0, dynamics.Dynamic("sf"))  # акцент на одной ноте — не громкость партии
    bars[4].insert(2, expressions.TextExpression("dim. poco a poco"))
    song.insert(0, dynamics.Crescendo(notes[2], notes[3]))
    line, = _build(tmp_path, song).sung
    assert line.marks == ((0.0, "p"), (4.0, "<"), (8.0, "fff"), (8.0, "|"), (18.0, ">"))
