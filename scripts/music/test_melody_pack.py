"""Тесты сборщика библиотеки мелодий для колонки (``melody_pack``, #5027): имена и авторы, линии, куплет, сборка файла.

Каталоги здесь свои, маленькие: «Ода к радости» партитурами и рингтоном, рядом — чужая пьеса под тем же именем.
"""

from __future__ import annotations

import gzip
import json
import sqlite3
from contextlib import closing
from dataclasses import replace
from types import SimpleNamespace
from xml.etree import ElementTree

import pytest

from melody_pack import build, cast, catalogue, chords, cut, lines, names, people, pickups, versions
from melody_pack.catalogue import Source
from melody_pack.lines import Line, Place

#: «Ода к радости» и «Братец Якоб»: ``(MIDI, доли)``. Обеим больше ста лет.
ODE = [(64, 1), (64, 1), (65, 1), (67, 1), (67, 1), (65, 1), (64, 1), (62, 1), (60, 1), (60, 1), (62, 1), (64, 1)]
ODE = [*ODE, (64, 1.5), (62, 0.5), (62, 2), *ODE, (62, 1.5), (60, 0.5), (60, 2)]
JACOB = [(60, 1), (62, 1), (64, 1), (60, 1)] * 2 + [(64, 1), (65, 1), (67, 2)] * 2
JACOB += [(67, 0.5), (69, 0.5), (67, 0.5), (65, 0.5), (64, 1), (60, 1)] * 2 + [(60, 1), (55, 1), (60, 2)] * 2
#: Имена и авторы, как их пишут в ``known.txt`` и ``people.txt``.
KNOWN = "ode to joy; hymn of joy | Ода к радости; Гимн радости | Beethoven | классическая, весёлая\n"
PEOPLE = "beethoven : ludwig van | Бетховен; Ludwig van Beethoven\nbach : johann sebastian | Бах\n"


def _placed(tune, start=0.0):
    """Ноты мелодии с их местом: ``(MIDI, начало, длина)``."""
    out, now = [], start
    for midi, beats in tune:
        out.append((midi, now, float(beats)))
        now += beats
    return tuple(out)


def _line(source, tune, kind="lead", **fields):
    ring = kind == "ring"
    common = {"bpm": 120.0, "per_bar": 0.0 if ring else 4.0, "tonic": -1 if ring else 0, "views": 2000}
    return Line(source=source, kind=kind, notes=_placed(tune), **{**common, **fields})


def _score(path, title, tune, *hands):
    """Материал библиотеки робота: мелодия и партии ``hands`` в до мажоре на 4/4."""
    melody = [[midi, at, beats, 2] for midi, at, beats in _placed(tune)]
    bars = int(sum(beats for _midi, beats in tune) // 4)
    voices = [[[*note, 2] for note in hand] for hand in hands] or [melody]
    path.write_text(
        json.dumps(
            {
                "schema": 1, "material_id": "local:deadbeef", "title": title, "composer": "", "source": "test",
                "license": "PD", "meter": [4, 4], "bpm": 120, "key": {"root": 0, "mode": "major"}, "melody": melody,
                "bass": [], "chords": [[4.0 * bar, 4.0, 0, "maj", 1] for bar in range(bars)],
                "phrases": [[bar, 4, "new", 1] for bar in range(0, bars - 3, 4)], "sections": [],
                "stats": {"rating": 0.0, "n_views": 1, "complexity": 0, "key_fit": 1.0, "unique_bar_share": 0.9,
                          "textures": {}},
                "voices": [[f"part:{number}", notes] for number, notes in enumerate(voices, 1)],
            }
        ),
        encoding="utf-8",
    )  # fmt: skip
    return path


# ------------------------------------------------------------------ имена


@pytest.mark.parametrize(
    "title, author, name",
    [
        ("Rousseau: Billy Joel - Piano Man", "Billy Joel", ("piano man", "Piano Man")),
        ("Nirvana - Come As You Are (easy piano)", "Nirvana", ("come as you are", "Come As You Are")),
        ("Your Song (easy piano)", "Elton John", ("your song", "Your Song")),
        ("For Whom the Bell Tolls", "Metallica", ("whom bell tolls", "For Whom the Bell Tolls")),
        ("In Dreams", "", ("dreams", "In Dreams")),
    ],
)
def test_piece_is_asked_without_words_about_arrangement(title, author, name):
    assert name in names.names_of(title, author)


def test_piece_is_called_as_most_of_its_records_call_it():
    records = [("FLOWER DUET - Lakme", "Delibes"), ("Flower Duet", "Delibes"), ("The Flower Song", "Bizet")]
    assert names.called_in("flower", records) == "Flower Duet"


def test_word_with_lost_letters_is_not_a_name():
    assert [names.readable(text) for text in ("Äåª", "DvoÅák", "Für Elise", "Père Noël")] == [
        "", "Dvořák", "Für Elise", "Père Noël",
    ]  # fmt: skip


@pytest.mark.parametrize(
    "title, author, song",
    [
        ("Erika", "Herms Niel", False),
        ("Erika", "Buddy Holly", True),
        ("Panzerlied", "", False),
        ("Disney Medley", "", False),
        ("Major Scales", "", False),
        ("Lullaby", "Brahms", True),
    ],
)
def test_medleys_exercises_and_wehrmacht_marches_are_not_songs(title, author, song):
    assert names.is_song(title, author) is song


# ------------------------------------------------------------------ авторы и каталоги


def _people(tmp_path):
    path = tmp_path / "people.txt"
    path.write_text("# заметка\n" + PEOPLE, encoding="utf-8")
    return people.people_of(path)


def test_author_is_known_by_the_name_people_use(tmp_path):
    table = _people(tmp_path)
    assert people.called("J. S. Bach", table) == ["J. S. Bach", "Бах"]
    assert "Бах" in people.called("Bach/Gounod", table)
    assert people.called("C. P. E. Bach", table) == ["C. P. E. Bach"]
    assert people.same_person(("Beethoven",), "Ludwig van Beethoven", table)
    assert not people.same_person(("Beethoven",), "J. S. Bach", table)


@pytest.mark.parametrize(
    "credit, author",
    [
        ("Toby FoxArranged by Sam", "Toby Fox"),
        ("Music by Hans Zimmer, arr. John", "Hans Zimmer"),
        ("Composed by John Williams (1977)", "John Williams"),
        ("Traditional", ""),
        ("Christmas Carol", ""),
        ("Undertale Soundtrack", ""),
    ],
)
def test_author_is_the_one_who_wrote(credit, author):
    assert catalogue.author_of([Source("a.json", "x", credit, 100)]) == author


def _known(tmp_path, record="", line=KNOWN):
    path = tmp_path / "known.txt"
    path.write_text("# заметка\n" + line.replace("\n", f" | {record}\n"), encoding="utf-8")
    return catalogue.known_of(path)


def test_known_record_says_where_the_melody_is(tmp_path):
    (one,) = _known(tmp_path, "ring:Ode#2@32=120")
    assert (one.keys, one.title, one.names) == (("ode joy", "hymn joy"), "Ода к радости", ("Гимн радости",))
    assert (one.source, one.place) == ("ring:Ode", Place(2, 32.0, 120.0))
    assert _known(tmp_path)[0].place == Place()
    with pytest.raises(ValueError, match="known.txt"):
        _known(tmp_path, "pdmx_abc@начало")


def test_our_own_tables_are_in_order():
    known, keys = catalogue.known_of(), []
    for one in known:
        assert one.title and one.mood, one
        assert not one.source or one.source.startswith(("pdmx_", "ring:")), one
        keys += dict.fromkeys(one.keys)
    assert len(known) > 400 and sorted(set(keys)) == sorted(keys), "одно имя — у двух пьес"
    assert all(person.names and all(person.spelled) for person in people.people_of())


def _index(tmp_path, *rows):
    path = tmp_path / "index.db"
    with closing(sqlite3.connect(path)) as db, db:
        db.execute("CREATE TABLE score_index (file, title, composer, n_views, genres)")
        db.executemany("INSERT INTO score_index VALUES (?, ?, ?, ?, ?)", rows)
    return path


def _rings(tmp_path, *records):
    path = tmp_path / "rings.jsonl.gz"
    with gzip.open(path, "wt", encoding="utf-8") as stream:
        for name, title, artist, rtttl in records:
            stream.write(json.dumps({"name": name, "title": title, "artist": artist, "rtttl": rtttl}) + "\n")
    return path


def test_catalogues_give_only_what_people_opened_and_can_read(tmp_path):
    index = _index(
        tmp_path,
        ("a.json", "Ode to Joy", "Beethoven", 5000, "classical-folk"),
        ("b.json", "Ode to Joy (draft)", "", 10, None),
        ("c.json", "Disney Medley", "", 90000, None),
    )
    (score,) = catalogue.scores_of(index)
    assert (score.key, score.views, score.tags) == ("a.json", 5000, ("classical", "folk"))
    rings = _rings(tmp_path, ("Ode", "Ode to Joy", "Beethoven", "x:d=4,b=120:e"), ("Dos", "GrÅ\x90n", "", "x:d=4:e"))
    assert [ring.key for ring in catalogue.rings_of(rings)] == ["ring:Ode"]


def _russian(tmp_path, *songs):
    """``rtttl_ru.jsonl`` робота: песни — ``(имена, размер)``, у всех мелодия «Оды к радости»."""
    path, notes = tmp_path / "russian.jsonl", RTTTL.partition(":")[2]
    rows = [{"names": called, "artist": "", "tags": [], "meter": meter, "notes": notes} for called, meter in songs]
    path.write_text("\n".join(json.dumps(row, ensure_ascii=False) for row in rows), encoding="utf-8")
    return path


def test_russian_songs_of_the_robot_are_written_in_bars(tmp_path):
    songs = catalogue.russian_of(_russian(tmp_path, (["Ода", "Радость"], "4/4"), (["Вальс"], "6/8")))
    assert (songs[0].key, songs[0].title, songs[0].names) == ("ring:ru/Ода", "Ода", ("Радость",))
    for song, per_bar in zip(songs, (4.0, 3.0), strict=True):
        (piece,) = versions.pieces_of([lines.line_of_ring(song.title, song.rtttl, song.per_bar)])
        verse = cut.best_verse(piece)[1]
        assert (verse.per_bar, verse.sure) == (per_bar, True), "такты — из файла, а не на слух"


def test_names_of_one_known_piece_are_one_entry(tmp_path):
    listed = [
        Source("a.json", "Ode to Joy", "Beethoven", 500),
        Source("b.json", "Hymn of Joy", "", 900),
        Source("c.json", "Nirvana", "Nirvana", 900),
        Source("d.json", "Lullaby", "Brahms", 90),
    ]
    entries = catalogue.entries_of(listed, _known(tmp_path, "b.json"))
    assert [(one.spelling, [source.key for source in one.sources]) for one in entries] == [
        ("Ода к радости", ["b.json", "a.json"]), ("Lullaby", ["d.json"]),
    ]  # fmt: skip


# ------------------------------------------------------------------ линии и затакт


def test_melody_passed_between_hands_is_one_line(tmp_path):
    right = [note for note in _placed(ODE) if note[1] % 8 < 4]
    left = [note for note in _placed(ODE) if note[1] % 8 >= 4]
    path = _score(tmp_path / "a.json", "Ode to Joy", ODE, right, left)
    assert lines.lines_of_score(path, 100)[0].notes == _placed(ODE)
    assert lines.lines_of_score(path, 100, part=1)[0].notes == tuple(left)


def test_bass_does_not_join_the_melody(tmp_path):
    bass = [(36, 4.0 * bar, 4.0) for bar in range(8)]
    path = _score(tmp_path / "a.json", "Ode to Joy", ODE, _placed(ODE), bass)
    assert lines.lines_of_score(path, 100)[0].notes == _placed(ODE)


def test_one_voice_is_the_highest_and_never_overlaps():
    notes = [(48, 0, 4), (64, 0, 3), (65, 1, 1), (50, 1, 1), (67, 2, 1)]
    assert lines.one_voice(notes) == ((64, 0, 1), (65, 1, 1), (67, 2, 1))


def test_pickup_is_taken_from_the_part_that_leads():
    bass = [[[48, -1.0, 1.0]], [[36, 0.0, 4.0], [36, 4.0, 4.0]]]
    tune = [[[60, -1.0, 0.5], [62, -0.5, 0.5]], [list(note) for note in _placed(ODE)[:8]]]
    (line,) = lines.with_pickup([_line("a.json", ODE)], {"beats": 1.0, "parts": [bass, tune]})
    assert line.notes[:3] == ((60, -1.0, 0.5), (62, -0.5, 0.5), (64, 0.0, 1.0))
    (alien,) = lines.with_pickup([_line("a.json", ODE)], {"beats": 1.0, "parts": [bass]})
    assert alien.notes == _placed(ODE)


def _musicxml(*bars):
    """Партия из тактов на 3/4; нота — ``(ступень, доли, лига)``."""
    text = ""
    for number, notes in enumerate(bars):
        text += "<measure>"
        if not number:
            text += "<attributes><divisions>2</divisions>"
            text += "<time><beats>3</beats><beat-type>4</beat-type></time></attributes>"
        for step, beats, *tie in notes:
            ties = "".join(f'<tie type="{kind}"/>' for kind in tie)
            text += f"<note><pitch><step>{step}</step><octave>4</octave></pitch>"
            text += f"<duration>{int(beats * 2)}</duration>{ties}</note>"
        text += "</measure>"
    return ElementTree.fromstring(f"<score-partwise><part>{text}</part></score-partwise>")


FULL = [("C", 1), ("D", 1), ("E", 1)]


def test_pickup_is_the_short_bar_before_the_full_ones():
    found = pickups.pickup_of(_musicxml([("G", 0.5), ("A", 0.5, "start")], [("A", 1, "stop"), ("C", 2)], FULL, FULL))
    assert found["beats"] == 1.0
    ((before, after),) = found["parts"]
    assert before == [[67, -1.0, 0.5], [69, -0.5, 1.5]]
    assert after[:2] == [[60, 1.0, 2.0], [60, 3.0, 1.0]]


def test_whole_bars_and_a_bar_cut_by_a_repeat_have_no_pickup():
    assert pickups.pickup_of(_musicxml(FULL, FULL, FULL)) == {}
    assert pickups.pickup_of(_musicxml(FULL, FULL[:2], FULL[2:], FULL, FULL, FULL)) == {}


# ------------------------------------------------------------------ версии, куплет, аккорды


def test_ring_and_score_of_one_piece_find_each_other():
    slow = _line("b.json", [(midi + 5, beats) for midi, beats in ODE], bpm=80.0, marked=False, views=300)
    ring = _line("ring:Ode", [(midi, beats / 2) for midi, beats in ODE], "ring", bpm=60.0)
    ode, jacob = versions.pieces_of([_line("a.json", ODE), slow, ring, _line("c.json", JACOB)])
    assert set(ode.sources) == {"a.json", "b.json", "ring:Ode"} and jacob.sources == ("c.json",)
    assert {theme.line.source: theme.bpm for theme in ode.themes}["b.json"] == 120, "темп — от тех, где он указан"


def test_lonely_score_is_taken_only_if_people_opened_it():
    assert versions.pieces_of([_line("a.json", ODE, views=300)]) == []
    assert len(versions.pieces_of([_line("a.json", ODE, views=versions.KNOWN_VIEWS)])) == 1


def test_our_choice_is_first_and_starts_where_we_said():
    both = [_line("a.json", ODE), _line("c.json", JACOB, views=100)]
    first, _second = versions.pieces_of(both, {"c.json": Place(start=8.0)})
    assert first.sources == ("c.json",) and first.themes[0].start == 8


def test_theme_starts_where_it_sounds_first_even_if_the_repeat_is_cleaner(monkeypatch):
    theme = [midi for midi, _beats in ODE][:18]
    intro, first = [48, 55, 60, 55, 50, 57, 62, 57, 48, 55, 60, 55], [*theme[:8], 72, 72, 72, *theme[11:]]
    fit, place = versions._heard([*intro, *first, *theme], theme)
    assert place == len(intro) and versions.HEARD < fit < 1.0
    monkeypatch.setattr(versions.theme_align, "best_match", lambda voices, windows: (0.9, "", 40))
    assert versions._heard(theme * 9, theme) == (0.9, 40), "то же место второй раз — не повод искать вечно"


@pytest.mark.parametrize("kind", ["lead", "ring"])
def test_verse_is_whole_bars_in_phrases_one_can_breathe(kind):
    (piece,) = versions.pieces_of([_line("a.json", ODE, kind)])
    _theme, verse = cut.best_verse(piece)
    assert (verse.beats, verse.per_bar, verse.pickup, verse.tonic, verse.minor) == (32.0, 4.0, 0.0, 0, False)
    phrases = cut.phrases_of(verse)
    lengths = [sum(beats for _midi, beats in phrase) * verse.second for phrase in phrases]
    assert sum(lengths) == 16.0 and all(1.5 <= length <= 7 for length in lengths)
    assert [midi for phrase in phrases for midi, _beats in phrase] == [midi for midi, _beats in ODE]


def test_verse_is_counted_as_people_clap():
    halves = [(midi, beats / 2) for midi, beats in ODE]
    verse = cut.best_verse(versions.pieces_of([_line("a.json", halves, bpm=60.0)])[0])[1]
    assert (verse.bpm, verse.beats) == (120.0, 32.0)


def test_three_silent_bars_in_the_middle_become_one():
    line = _line("a.json", ODE)
    late = tuple((midi, at + 12.0 * (at >= 16), beats) for midi, at, beats in line.notes)
    verse = cut.best_verse(versions.pieces_of([replace(line, notes=late)])[0])[1]
    assert verse.beats == 36.0
    assert [midi for midi, _at, _beats in verse.notes] == [midi for midi, _beats in ODE]


def test_chords_come_from_the_score_and_from_the_melody():
    assert [chords.triad_of(tones) for tones in ((7, 11, 2), (9, 0, 4), (11, 2, 5), (0, 7))] == [
        (7, False), (9, True), (7, False), (0, None),
    ]  # fmt: skip
    all_f = tuple((4.0 * bar, 4.0, (5, 9, 0)) for bar in range(8))
    (written,) = versions.pieces_of([_line("a.json", ODE, chords=all_f)])
    assert set(chords.chords_of(cut.best_verse(written)[1], 4.0)[1:-1]) == {"F"}
    (ring,) = versions.pieces_of([_line("ring:Ode", ODE, "ring")])
    heard = chords.chords_of(cut.best_verse(ring)[1], 4.0)
    assert len(heard) == 8 and heard[0] == heard[-1] == "A" and set(heard) <= set("AFH")


def test_song_is_sung_as_it_is_called():
    (piece,) = versions.pieces_of([_line("a.json", ODE)])
    verse = cut.best_verse(piece)[1]
    score = Source("a.json", "Jingle Bells", "", 100, ("christmas",))
    assert cast.words_about([score], {}) == ("новогодняя",)
    assert cast.words_about([score], {}, "рок, мужской голос") == ("рок", "мужской голос")
    assert cast.told(("рок", "мужской голос")) == ("рок",)
    voices = [cast.voice_of(verse, words) for words in (("рок",), ("детская",), ("поп",), ("поп", "мужской голос"))]
    assert voices == ["male", "child", "female", "male"]
    assert [cast.style_of(verse, words)[0] for words in (("поп",), ("колыбельная",), ("народная", "весёлая"))] == [
        "b", "c", "b",
    ]  # fmt: skip
    slow = replace(verse, bpm=78.0)
    assert [cast.style_of(slow, words)[0] for words in (("поп",), ("танец",))] == ["c", "b"]


@pytest.mark.parametrize("words, style", [(("военная",), "c"), (("военная", "вальс"), "w"), (("лирическая",), "w")])
def test_nobody_waltzes_to_a_solemn_song(words, style):
    in_three = SimpleNamespace(second=0.7, per_bar=3.0, sure=True)
    assert cast.style_of(in_three, words) == (style, 3.0)


# ------------------------------------------------------------------ сборка


@pytest.mark.parametrize(
    "spelling, said",
    [
        ("FLOWER DUET", "Flower Duet"),
        ("fur elise", "Fur elise"),
        ("Nocturne - E♭ major", "Nocturne"),
        ("Song [live", "Song"),
        ("ABBA", "ABBA"),
    ],
)
def test_title_is_written_as_people_say_it(spelling, said):
    assert build._nice(spelling) == said


def _found(source, tune, spelling, author="", weight=5.0, known=None):
    """Пьеса из одной записи и её строка каталога."""
    listed = Source(source, spelling, author, 2000)
    (piece,) = versions.pieces_of([_line(source, tune)])
    verse = cut.best_verse(piece)[1]
    key = names.names_of(spelling, author)[0][0]
    return build.Found(key, spelling, weight, source, (source,), verse, known=known), listed


def test_known_line_goes_to_its_own_author_and_others_keep_their_names(tmp_path):
    (known,) = _known(tmp_path)
    alien, alien_row = _found("c.json", JACOB, "Ode to Joy (Brother Jacob)", "Someone", weight=9.0)
    ours, our_row = _found("a.json", ODE, "Ode to Joy", "Ludwig van Beethoven")
    alien.key, alien.spelling = ours.key, ours.spelling = "ode joy", known.title
    entry = catalogue.Entry("ode joy", known.title, (alien_row, our_row), known)
    first, second = build.claimed(entry, [alien, ours], _people(tmp_path))
    assert (first.known, first.weight, first.spelling) == (None, 9.0, "Ode to Joy (Brother Jacob)")
    assert (second.known, second.weight) == (known, 5.0 + build.KNOWN_WEIGHT)


def test_same_tune_under_another_name_gives_the_name_to_the_first(tmp_path):
    (known,) = _known(tmp_path)
    ode, hymn = _found("a.json", ODE, "Ode to Joy")[0], _found("b.json", ODE, "Freude")[0]
    jacob = _found("c.json", JACOB, "Brother Jacob")[0]
    hymn.weight = 4.0
    kept = build.united([hymn, jacob, ode])
    assert [one.spelling for one in kept] == ["Brother Jacob", "Ode to Joy"]
    assert kept[1].names == ["Ode to Joy", "ode joy", "Freude", "freude"]
    ode.known = hymn.known = known
    assert len(build.united([hymn, jacob, ode])) == 3, "свой список разводим сами"


@pytest.mark.parametrize("step", [7, -14, 19])
def test_song_is_written_the_same_in_any_key(step):
    found, _listed = _found("a.json", ODE, "Ode to Joy")
    notes = tuple((midi + step, at, beats) for midi, at, beats in found.verse.notes)
    moved = replace(found, verse=replace(found.verse, notes=notes, tonic=step % 12))
    words = ("поп", "мужской голос")
    assert build.song_of(moved, [], words) == build.song_of(found, [], words)


RTTTL = "Ode:d=4,o=5,b=120:e,e,f,g,g,f,e,d,c,c,d,e,e.,8d,2d,e,e,f,g,g,f,e,d,c,c,d,e,d.,8c,2c"
SCRAP = "Scrap:d=8,o=5,b=160:c,d,e,f,g,f,e,d,c,d,e,c"


def _build(tmp_path, monkeypatch, name, **more):
    """Сборка из каталога в ``tmp_path`` → записи, которые получила колонка."""
    written = {"songs": None}
    fake = SimpleNamespace(
        pack_song=lambda song: song["title"],
        write_library=lambda path, songs, dictionary: written.update(songs=songs, size=path.write_bytes(dictionary)),
    )
    monkeypatch.setitem(build.sys.modules, "station_library", fake)
    known = _known(tmp_path)
    monkeypatch.setattr(build, "known_of", lambda: known)
    monkeypatch.setattr(build, "people_of", lambda table=_people(tmp_path): table)
    options = {
        "station": tmp_path, "index": tmp_path / "index.db", "scores": tmp_path, "rings": tmp_path / "rings.jsonl.gz",
        "out": tmp_path / name, "parsed": tmp_path / "parsed.pkl", "report": tmp_path / "report.jsonl", "jobs": 1,
        "pickups": tmp_path / "pickups.jsonl", **more,
    }  # fmt: skip
    assert build.main([str(part) for key, value in options.items() for part in (f"--{key}", value)]) == 0
    return written["songs"]


def test_library_is_built_from_catalogues_and_the_second_time_nothing_is_parsed_again(tmp_path, monkeypatch, capsys):
    _score(tmp_path / "a.json", "Ode to Joy", ODE)
    _score(tmp_path / "b.json", "Freude", ODE)
    _score(tmp_path / "c.json", "Brother Jacob", JACOB)
    (tmp_path / "broken.json").write_text("{}", encoding="utf-8")
    _index(
        tmp_path,
        ("a.json", "Ode to Joy (easy piano)", "Beethoven", 5000, "classical"),
        ("b.json", "Freude", "Beethoven", 3000, "classical"),
        ("c.json", "Brother Jacob", "Traditional", 4000, "folk"),
        ("broken.json", "Lullaby", "Brahms", 9000, None),
    )
    _rings(tmp_path, ("Ode", "Ode to Joy", "Beethoven", RTTTL), ("Scrap", "Scrap of a Song", "Somebody", SCRAP))
    part = [[[55, -1.0, 1.0]], [list(note) for note in _placed(JACOB)[:9]]]
    pickup = json.dumps({"file": "c.json", "beats": 1.0, "parts": [part]})
    (tmp_path / "pickups.jsonl").write_text(pickup + "\n", encoding="utf-8")

    need = tmp_path / "need.txt"
    assert _build(tmp_path, monkeypatch, "none.db", need=need) is None, "сначала — что скачать"
    assert need.read_text(encoding="utf-8").split() == ["a.json", "b.json", "broken.json", "c.json"]

    ode, jacob = songs = _build(tmp_path, monkeypatch, "first.db")
    assert "не прочлось 1" in capsys.readouterr().out
    assert (ode["title"], ode["author"], ode["mood"]) == ("Ода к радости", "Beethoven", "классическая, весёлая")
    assert {"Гимн радости", "ode joy", "Freude"} <= set(ode["names"]) and "Бетховен" in ode["people"]
    assert (ode["bpm"], ode["style"], ode["pickup"], len(ode["chords"]) * ode["slot"]) == (120.0, "b", 0.0, 32.0)
    assert [note for phrase in ode["phrases"] for note in phrase] == [(midi, float(beats)) for midi, beats in ODE]
    assert (jacob["title"], jacob["pickup"], jacob["phrases"][0][0]) == ("Brother Jacob", 1.0, (55, 1.0))

    assert _build(tmp_path, monkeypatch, "second.db") == songs
    assert "из них новых 1" in capsys.readouterr().out, "нечитаемую запись пробуем каждый раз"
    report = [json.loads(line) for line in (tmp_path / "report.jsonl").read_text(encoding="utf-8").splitlines()]
    assert [row["title"] for row in report] == ["Ода к радости", "Brother Jacob"]


def test_russian_song_brings_its_names_and_is_read_again_when_we_correct_it(tmp_path, monkeypatch, capsys):
    _index(tmp_path)
    _rings(tmp_path)
    (tmp_path / "pickups.jsonl").touch()
    russian = _russian(tmp_path, (["Песня о радости", "Радость"], "4/4"))
    (song,) = _build(tmp_path, monkeypatch, "first.db", russian=russian)
    assert song["title"] == "Песня о радости" and "Радость" in song["names"]
    assert _build(tmp_path, monkeypatch, "second.db", russian=russian) == [song]
    assert "из них новых 0" in capsys.readouterr().out
    russian.write_text(russian.read_text(encoding="utf-8").replace("8c,2c", "8c,2e"), encoding="utf-8")
    (corrected,) = _build(tmp_path, monkeypatch, "third.db", russian=russian)
    assert corrected["phrases"] != song["phrases"], "ноты исправили — старый разбор не годится"
