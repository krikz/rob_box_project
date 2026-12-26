"""Тесты импортёра партитур ``score_import.py`` (ADR-0154 PR-2) на синтетических MusicXML, написанных здесь же.

``python -m pytest scripts/music/test_score_import.py -v`` — нужны ``music21`` (иначе тесты пропускаются) и
пакет ``rob_box_music`` из пина или чекаута ядра на ``PYTHONPATH`` (``scripts/music/core_music.py``, #4932). Партитуры PDMX и чужие аранжировки сюда не кладутся.
"""

from __future__ import annotations

import csv
import re
import sqlite3
import sys
import zipfile
from pathlib import Path

import pytest

pytest.importorskip("music21")
sys.path.insert(0, str(Path(__file__).resolve().parent))

from music21 import key, meter, note, stream, tempo, tie  # noqa: E402

import score_import as si  # noqa: E402
from rob_box_music import material as mt  # noqa: E402
from rob_box_music import works  # noqa: E402

C_MAJOR_TUNE = ["C5", "D5", "E5", "G5", "E5", "D5", "C5", "G4"]


def _bars(pitches, per_bar, beats_per_note, ts):
    """Мелодия: ``per_bar`` нот в такте, по кругу ``pitches``, ``bars`` определяется длиной ``pitches``."""
    part = stream.Part()
    first = True
    for b in range(0, len(pitches), per_bar):
        m = stream.Measure(number=b // per_bar + 1)
        if first:
            m.append(key.KeySignature(0))
            m.append(meter.TimeSignature(ts))
            m.append(tempo.MetronomeMark(number=100))
            first = False
        for p in pitches[b:b + per_bar]:
            m.append(note.Note(p, quarterLength=beats_per_note))
        part.append(m)
    return part


def _bass(roots, bar_len, ts, with_signature=True):
    part = stream.Part()
    for i, r in enumerate(roots):
        m = stream.Measure(number=i + 1)
        if i == 0 and with_signature:
            m.append(meter.TimeSignature(ts))
        m.append(note.Note(r, quarterLength=bar_len))
        part.append(m)
    return part


def _write(tmp_path, name, parts):
    s = stream.Score()
    for p in parts:
        s.insert(0, p)
    path = tmp_path / name
    s.write("musicxml", fp=str(path))
    return path


def c_major_44(tmp_path):
    """8 тактов 4/4, до мажор: четыре четверти мелодии в такте над целыми нотами баса C2 C2 F2 G2 ..."""
    tune = (C_MAJOR_TUNE * 4)[:32]
    return _write(tmp_path, "c_major_44.musicxml",
                  [_bars(tune, 4, 1.0, "4/4"), _bass(["C2", "C2", "F2", "G2", "C2", "C2", "G2", "C2"], 4.0, "4/4")])


def a_minor_34_with_pickup(tmp_path):
    """Затакт в одну четверть и 8 тактов 3/4, ля минор."""
    melody = stream.Part()
    pick = stream.Measure(number=0)
    pick.append(meter.TimeSignature("3/4"))
    pick.append(note.Note("E4", quarterLength=1.0))
    pick.padAsAnacrusis()
    melody.append(pick)
    tune = ["A4", "C5", "E5", "A4", "B4", "E5", "A4", "C5", "A4"] * 3
    for i in range(8):
        m = stream.Measure(number=i + 1)
        for p in tune[i * 3:i * 3 + 3]:
            m.append(note.Note(p, quarterLength=1.0))
        melody.append(m)
    bass = stream.Part()
    pick_b = stream.Measure(number=0)
    pick_b.append(meter.TimeSignature("3/4"))
    pick_b.append(note.Rest(quarterLength=1.0))
    pick_b.padAsAnacrusis()
    bass.append(pick_b)
    for i in range(8):
        m = stream.Measure(number=i + 1)
        m.append(note.Note("A2" if i % 2 == 0 else "E2", quarterLength=3.0))
        bass.append(m)
    return _write(tmp_path, "a_minor_34.musicxml", [melody, bass])


def mixed_meters(tmp_path):
    """2 такта 3/4, затем 8 тактов 4/4: берётся самый длинный участок — 4/4."""
    part = stream.Part()
    for i in range(10):
        m = stream.Measure(number=i + 1)
        if i == 0:
            m.append(meter.TimeSignature("3/4"))
        if i == 2:
            m.append(meter.TimeSignature("4/4"))
        n = 3 if i < 2 else 4
        for p in (C_MAJOR_TUNE * 2)[:n]:
            m.append(note.Note(p, quarterLength=1.0))
        part.append(m)
    return _write(tmp_path, "mixed.musicxml", [part])


def inner_theme(tmp_path):
    """Три партии (#3526): верх — половинки E5, внутренняя — свой мотив четвертями, низ — бас целыми нотами."""
    top = _bars(["E5"] * 16, 2, 2.0, "4/4")
    inner = _bars(["G4", "A4", "B4", "C5", "D5", "C5", "B4", "A4"] * 4, 4, 1.0, "4/4")
    bass = _bass(["C2", "C2", "F2", "G2", "C2", "C2", "G2", "C2"], 4.0, "4/4")
    return _write(tmp_path, "inner.musicxml", [top, inner, bass])


def too_short(tmp_path):
    return _write(tmp_path, "short.musicxml", [_bars(C_MAJOR_TUNE[:3] * 1 + ["C5"], 4, 1.0, "4/4")])


META = {"material_id": "local:deadbeef", "license": "PD", "composer": "test", "source": "synthetic"}


def _build(path, **over):
    from music21 import converter
    return si.build_material(converter.parse(str(path)), {**META, "title": path.stem, **over})


# ── материал из партитуры ──────────────────────────────────────────────────────────────────────────────────────

def test_c_major_44_gives_valid_material_with_authors_chords_bass_and_key(tmp_path):
    material, info = _build(c_major_44(tmp_path))
    mt.validate_material(material)
    assert (material.meter, material.bpm, material.key.mode) == ((4, 4), 100, "major")
    assert material.key.root == 0 and len(material.melody) == 32 and info["bars_used"] == 8
    assert material.melody[0].accent == 3 and material.melody[1].accent == 2  # первая доля такта, другая доля
    degrees = [c.degree for c in material.chords]
    assert degrees[0] == 0 and 3 in degrees and 4 in degrees  # I, IV, V из басов C F G
    assert {e.midi for e in material.bass} >= {36, 41, 43}  # C2 F2 G2 — басовый голос, не мелодия
    assert material.phrases and material.phrases[0].relation == "new" and material.stats.key_fit == 1.0


def test_pickup_goes_before_the_bars_and_bars_start_on_the_first_full_bar(tmp_path):
    material, info = _build(a_minor_34_with_pickup(tmp_path))
    assert material.meter == (3, 4) and info["bars_used"] == 8 and info["bars_total"] == 9
    assert material.melody[0].beat == 0.0 and material.melody[0].midi == 69  # A4, не затакт E4
    assert _pickup(material) == {"melody": [(64, -1.0, 1.0)]}  # #5542: он — отдельно
    assert material.key.mode == "minor" and material.key.root == 9
    assert mt.from_json(mt.to_json(material)) == material


def _pickup(material):
    return {voice.name: [(e.midi, e.beat, e.dur_beats) for e in voice.events] for voice in material.pickup}


def _opening(tmp_path, *before, middle=("E4", "D4")):
    """8 тактов 4/4 в три партии с затактом в две четверти: ``before`` — его ноты у каждой, сверху вниз, ``middle`` —
    первый такт средней."""
    parts = []
    for pick, names in zip(before, (("C5", "G4"), ("E4", "D4"), ("C3", "G3"))):
        part = stream.Part()
        for number, row in enumerate([pick, middle if names[0] == "E4" else names, *[names] * 7]):
            bar = stream.Measure(number=number)
            if not number:
                bar.append(meter.TimeSignature("4/4"))
                bar.paddingLeft = 2.0
            length = (4.0 if number else 2.0) / len(row)
            bar.append([note.Rest(quarterLength=length) if name is None else note.Note(name, quarterLength=length)
                        for name in row])
            part.append(bar)
        parts.append(part)
    return _build(_write(tmp_path, "opening.musicxml", parts))[0]


REST, TOP, MIDDLE = [None], [(64, -2.0, 1.0), (67, -1.0, 1.0)], [(60, -2.0, 1.0), (62, -1.0, 1.0)]


@pytest.mark.parametrize("before, middle, heard", [
    ((["E4", "G4"], REST, REST), ("E4", "D4"), {"melody": TOP}),
    ((["E4", "G4"], REST, ["C3", "E3"]), ("E4", "D4"), {"melody": TOP}),  # бас затакту мелодии не мешает
    (([None, "G4"], REST, REST), ("E4", "D4"), {"melody": TOP[1:]}),
    ((["E4", "G4"], ["C4", "D4"], REST), ("E4", "D4"), {"melody": TOP, "part:1": MIDDLE}),  # у каждого голоса свой
    ((["E4", "G4"], ["C4", "D4"], REST), REST, {"melody": TOP}),  # партия дальше молчит: это не её затакт
    ((REST, REST, ["C3", "G3"]), ("E4", "D4"), {}),  # затакт играет бас: мелодия вступает с такта
    ((REST, REST, REST), ("E4", "D4"), {}),
])
def test_every_voice_that_sings_the_first_bar_has_its_own_pickup(tmp_path, before, middle, heard):
    material = _opening(tmp_path, *before, middle=middle)
    assert [voice.name for voice in material.voices] == ["part:1"]
    assert _pickup(material) == heard


def test_a_score_without_a_pickup_keeps_its_json(tmp_path):
    material, _info = _build(c_major_44(tmp_path))
    assert material.pickup == () and "pickup" not in mt.to_dict(material)


def test_mixed_meters_keep_the_longest_run(tmp_path):
    material, info = _build(mixed_meters(tmp_path))
    assert material.meter == (4, 4) and info["bars_used"] == 8 and info["bars_total"] == 10


def test_too_short_score_is_refused_with_a_reason(tmp_path):
    with pytest.raises(si.Refusal) as exc:
        _build(too_short(tmp_path))
    assert exc.value.code == "too_short" and "< 4" in exc.value.reason


def test_unpitched_percussion_part_is_skipped_not_a_parse_error(tmp_path):
    """Барабанная партия PDMX (``Unpitched``) раньше роняла файл в ``parse_error`` — теперь это просто не мелодия."""
    drums = stream.Part()
    for i in range(8):
        m = stream.Measure(number=i + 1)
        for _ in range(4):
            m.append(note.Unpitched(quarterLength=1.0))
        drums.append(m)
    tune = (C_MAJOR_TUNE * 4)[:32]
    path = _write(tmp_path, "with_drums.musicxml", [_bars(tune, 4, 1.0, "4/4"), drums])
    material, _info = _build(path)
    assert len(material.melody) == 32


def test_material_survives_json_round_trip(tmp_path):
    material, _info = _build(c_major_44(tmp_path))
    assert mt.from_json(mt.to_json(material)) == material


def test_chord_degrees_come_from_the_score_not_a_template(tmp_path):
    material, _ = _build(c_major_44(tmp_path))
    roots = [(c.beat, c.root_pc) for c in material.chords]
    assert roots[0] == (0.0, 0) and (8.0, 5) in roots and (12.0, 7) in roots  # F на 3-м такте, G на 4-м


def _roll(rows, ts="4/4"):
    """Партия из тактов «C5/4 …» (высота/длина в четвертях); «C5~» — лига дальше, «~C5» — её конец."""
    part = stream.Part()
    for number, row in enumerate(rows, start=1):
        measure = stream.Measure(number=number)
        if number == 1:
            measure.append(meter.TimeSignature(ts))
        for pitch, length in (one.split("/") for one in row.split()):
            tone = note.Note(pitch.strip("~"), quarterLength=float(length))
            if "~" in pitch:
                tone.tie = tie.Tie("start" if pitch.endswith("~") else "stop")
            measure.append(tone)
        part.append(measure)
    return part


def test_tied_note_is_one_note_in_the_melody_and_in_the_bass(tmp_path):
    """Лига через тактовую черту: нота берётся один раз, а не на каждой доле заново."""
    tune = _roll(["C5/2 E5~/2", "~E5/2 D5/2", "C5/2 G5/2", "E5/2 D5/2"] * 2)
    bass = _roll(["C2~/4", "~C2/4", "F2/4", "G2/4"] * 2)
    material, _info = _build(_write(tmp_path, "tied.musicxml", [tune, bass]))
    assert [(e.beat, e.midi, e.dur_beats) for e in material.melody[:3]] == [
        (0.0, 72, 2.0), (2.0, 76, 4.0), (6.0, 74, 2.0)]
    assert [(e.beat, e.midi, e.dur_beats) for e in material.bass[:2]] == [(0.0, 36, 8.0), (8.0, 41, 4.0)]


def test_long_melody_note_is_not_cut_by_the_accompaniment_below_it(tmp_path):
    """Пока верхняя нота тянется, то, что вступает ниже, — сопровождение; нота выше — уже мелодия."""
    tune = _roll(["E5/3 F5/1", "G5/2 E5/2", "D5/3 E5/1", "C5/4"] * 2)
    under = _roll(["C4/1 G4/1 C4/1 G4/1"] * 8)
    material, _info = _build(_write(tmp_path, "held.musicxml", [tune, under]))
    assert [e.midi for e in material.melody] == [76, 77, 79, 76, 74, 76, 72] * 2


def test_melody_goes_on_under_a_pedal_note_longer_than_a_bar(tmp_path):
    pedal = _roll(["C6~/4", "~C6/4"] * 4)
    tune = _roll(["C5/1 D5/1 E5/1 G5/1"] * 8)
    material, _info = _build(_write(tmp_path, "pedal.musicxml", [pedal, tune]))
    assert [(e.beat, e.midi) for e in material.melody[:6]] == [
        (0.0, 84), (4.0, 72), (5.0, 74), (6.0, 76), (7.0, 79), (8.0, 84)]


def test_fifth_without_a_third_takes_the_third_of_the_key(tmp_path):
    """Квинты гитары в роке: ля минор — это Am, F, C, G, а не A, F, C, G: терция ничьей — из лада пьесы."""
    tune = _roll(["A4/1 C5/1 B4/1 A4/1", "E5/2 A4/2", "C5/1 B4/1 A4/1 G4/1", "A4/4"] * 2)
    low, high = _roll(["A2/4"] * 8), _roll(["E3/4"] * 8)
    material, _info = _build(_write(tmp_path, "fifths.musicxml", [tune, high, low]))
    assert (material.key.root, material.key.mode) == (9, "minor")
    assert {(c.root_pc, c.quality) for c in material.chords if c.root_pc == 9} == {(9, "min")}
    assert si.best_triad({9: 4.0, 4: 4.0}, None, [9, 11, 0, 2, 4, 5, 7]) == (9, 0, 4)
    assert si.best_triad({9: 4.0, 4: 4.0}, None) == (9, 1, 4)  # лад неизвестен — мажор, как раньше


def test_bar_split_by_a_repeat_sign_is_one_bar(tmp_path):
    """Реприза с затактом делит такт 4/4 на 3 + 1 доли: участок на нём не рвётся, такты идут подряд."""
    rows = ["C5/1 D5/1 E5/1 G5/1"] * 3 + ["E5/1 D5/1 C5/1", "G4/1"] + ["C5/1 E5/1 G5/1 E5/1"] * 3
    tune = _roll(rows)
    before, after = list(tune.getElementsByClass("Measure"))[3:5]
    before.paddingRight, after.paddingLeft = 1.0, 3.0  # иначе music21 при записи дольёт такты паузами
    material, info = _build(_write(tmp_path, "split.musicxml", [tune]))
    assert (info["bars_used"], len(material.melody)) == (7, 28)
    assert [(e.beat, e.midi) for e in material.melody[12:17]] == [
        (12.0, 76), (13.0, 74), (14.0, 72), (15.0, 67), (16.0, 72)]


# ── пакет, лицензии, индекс ────────────────────────────────────────────────────────────────────────────────────

def test_local_file_without_license_is_refused_not_accepted_as_is(tmp_path):
    f = c_major_44(tmp_path)
    res = si.process_file((str(f), None, "", ""))
    assert res["status"] == "refused" and res["code"] == "license"
    ok = si.process_file((str(f), None, "PD", "synthetic"))
    assert ok["status"] == "ok" and ok["material_id"].startswith("local:")


def test_pdmx_row_with_license_conflict_is_refused_before_parsing(tmp_path):
    f = c_major_44(tmp_path)
    csv_rows = {"c_major_44": {"license": "cc-zero", "license_conflict": True, "rating": 4.5}}
    res = si.process_file((str(f), csv_rows, "", ""))
    assert (res["status"], res["code"]) == ("refused", "license_conflict")


def test_file_missing_from_pdmx_csv_is_refused(tmp_path):
    res = si.process_file((str(c_major_44(tmp_path)), {"other": {"license": "cc-zero", "license_conflict": False}}, "", ""))
    assert res["code"] == "not_in_csv"


def test_garbage_file_is_a_parse_error_in_the_report_not_a_crash(tmp_path):
    bad = tmp_path / "bad.musicxml"
    bad.write_text("это не MusicXML", encoding="utf-8")
    res = si.process_file((str(bad), None, "PD", ""))
    assert res["status"] == "refused" and res["code"] == "parse_error"


def test_pdmx_import_goes_to_json_library_and_score_index_with_license_rating_and_keysig(tmp_path):
    f = c_major_44(tmp_path)
    csv_rows = {"c_major_44": {"license": "publicdomain", "license_conflict": False, "rating": 4.8, "n_ratings": 12,
                               "n_views": 300, "complexity": 1, "genres": "classical", "title": "Тестовая тема",
                               "composer": "Некто"}}
    results = si.run_batch([f], csv_rows, "", "", 1)
    assert results[0]["status"] == "ok" and results[0]["material_id"] == "pdmx:c_major_44"
    db = tmp_path / "voice_memory.db"
    out = si.store(results, tmp_path / "lib", str(db))
    assert out["index_written"] == 1 and not out["index_rejected"]
    assert mt.from_json((tmp_path / "lib" / "pdmx_c_major_44.json").read_text(encoding="utf-8")).title == "Тестовая тема"
    row = sqlite3.connect(db).execute("SELECT license, rating, n_ratings, keysig, meter, key, genres, file "
                                      "FROM score_index WHERE material_id='pdmx:c_major_44'").fetchone()
    assert row == ("publicdomain", 4.8, 12, "C major", "4/4", "C major", "classical", "pdmx_c_major_44.json")


def test_report_counts_reasons_and_speed(tmp_path):
    files = [c_major_44(tmp_path), too_short(tmp_path), mixed_meters(tmp_path)]
    results = si.run_batch(files, None, "PD", "synthetic", 1)
    text = si.report(results, 1.5, 1)
    assert "файлов 3; принято 2 (66.7%" in text and "too_short ×1" in text and "файл/с" in text


def test_score_source_is_linked_to_the_work_as_a_proposal_only(tmp_path):
    db = sqlite3.connect(tmp_path / "m.db")
    works.write_registry(db, works.build_works([{"name": "ode", "title": "Тестовая тема", "artist": "", "tags": [],
                                                 "rtttl": "t:d=4,o=5,b=120:c,d,e,f,g,a,b,c6,d6"}]))
    f = c_major_44(tmp_path)
    results = si.run_batch([f], {"c_major_44": {"license": "publicdomain", "license_conflict": False,
                                                "title": "Тестовая тема", "composer": "Некто"}}, "", "", 1)
    si.store(results, None, str(tmp_path / "m.db"))
    rows = sqlite3.connect(tmp_path / "m.db").execute(
        "SELECT material_id, kind, link_level, confirmed FROM work_sources ORDER BY rank").fetchall()
    assert rows == [("rtttl:ode", "rtttl", "exact", 1), ("pdmx:c_major_44", "pdmx", "exact", 0)]


# ── голоса партий (#3526) ──────────────────────────────────────────────────────────────────────────────────────

def test_inner_part_voice_is_kept_and_a_part_repeating_the_bass_is_not(tmp_path):
    """Мотив внутренней партии в мелодии не слышен: над ним тянется верхняя — он идёт в материал голосом партии. Верхняя
    партия — сама мелодия, нижняя повторяет бас: их среди голосов нет."""
    material, _info = _build(inner_theme(tmp_path))
    assert [v.name for v in material.voices] == ["part:1"]
    assert [e.midi for e in material.voices[0].events][:8] == [67, 69, 71, 72, 74, 72, 71, 69]
    assert {(e.midi, e.dur_beats) for e in material.melody} == {(76, 2.0)}
    assert mt.from_json(mt.to_json(material)) == material


def test_melody_and_bass_only_score_has_no_part_voices(tmp_path):
    """Мелодия и бас — голосов партий нет, JSON материала прежний (без поля ``voices``)."""
    material, _info = _build(c_major_44(tmp_path))
    assert material.voices == ()
    assert '"voices"' not in mt.to_json(material)


# ── названия с кракозябрами в PDMX.csv (rob_box_project#6855) ─────────────────────────────────────────────────

#: Настоящее название из ``PDMX.csv`` (``QmbGmSArjVP9…``): UTF-8 «Щедрик», прочитанный как Latin-1, без небуквенных знаков.
SHCHEDRYK_CSV_TITLE = "ÐÐµÐÑÐÐº (Shchedryk) / (Carol of the bells)"
CSV_COLUMNS = ["mxl", "title", "song_name", "composer_name", "artist_name", "license", "license_conflict"]
CONTAINER_XML = ('<?xml version="1.0" encoding="UTF-8"?><container><rootfiles>'
                 '<rootfile full-path="score.xml" media-type="application/vnd.recordare.musicxml+xml"/>'
                 '</rootfiles></container>')


def _mojibake(text):
    """Как испорчено в PDMX.csv: UTF-8, прочитанный как Latin-1, остались только ASCII и буквы («©», «´», «¸», 0x80
    потеряны, «µ», «º» — нет). Сверено с настоящим «Щедриком» ниже."""
    return "".join(c for c in text.encode("utf-8").decode("latin-1") if c.isascii() or c.isalpha())


def _pdmx_csv(tmp_path, rows):
    path = tmp_path / "PDMX.csv"
    with open(path, "w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, CSV_COLUMNS)
        writer.writeheader()
        for row in rows:
            writer.writerow({"license": "publicdomain", "license_conflict": "False", **row})
    return si.load_pdmx_csv(str(path))


def _pdmx_mxl(tmp_path, name, credits):
    """``.mxl`` как у PDMX из MuseScore: ни ``work-title``, ни ``movement-title``, ни ``creator`` — название и автор
    только надписями титула с ``credit-type``."""
    xml = c_major_44(tmp_path).read_text(encoding="utf-8")
    xml = re.sub(r"<work>.*?</work>|<movement-title>.*?</movement-title>|<creator[^>]*>.*?</creator>"
                 r"|<credit[ >].*?</credit>", "", xml, flags=re.S)
    titles = "".join(f'<credit page="1"><credit-type>{kind}</credit-type><credit-words font-size="24">{words}'
                     f"</credit-words></credit>" for kind, words in credits)
    path = tmp_path / name
    with zipfile.ZipFile(path, "w") as archive:
        archive.writestr("META-INF/container.xml", CONTAINER_XML)
        archive.writestr("score.xml", xml.replace("<part-list>", titles + "<part-list>", 1))
    return path


def test_mojibake_check_matches_the_real_pdmx_damage():
    assert _mojibake("Щедрик") == "ÐÐµÐÑÐÐº" and works.readable_title(SHCHEDRYK_CSV_TITLE) != SHCHEDRYK_CSV_TITLE


def test_pdmx_csv_drops_mojibake_fields_and_keeps_clean_spares(tmp_path):
    rows = _pdmx_csv(tmp_path, [
        {"mxl": "./mxl/1/22/shchedryk.mxl", "title": SHCHEDRYK_CSV_TITLE, "song_name": "Carol of the Bells",
         "composer_name": "Mykola Leontovych", "artist_name": "Mykola Leontovych"},
        {"mxl": "./mxl/2/34/sonata.mxl", "title": _mojibake("Соната"), "song_name": "NA",
         "composer_name": _mojibake("Д. Чимароза"), "artist_name": "Domenico Cimarosa"},
        {"mxl": "./mxl/7/23/katyusha.mxl", "title": "Katyusha", "song_name": "Katyusha", "composer_name": "NA",
         "artist_name": "Matvey Blanter"},
        {"mxl": "./mxl/9/9/espana.mxl", "title": "ESPAÑA CAÑÍ", "song_name": "", "composer_name": "Pascual Marquina",
         "artist_name": ""},
    ])
    shchedryk, sonata, katyusha, espana = (rows[k] for k in ("shchedryk", "sonata", "katyusha", "espana"))
    assert (shchedryk["title"], shchedryk["title_spare"], shchedryk["composer"]) == ("", "Carol of the Bells",
                                                                                     "Mykola Leontovych")
    assert (sonata["title"], sonata["title_spare"]) == ("", "")  # от «Соната» читаемого не осталось, «NA» — не песня
    assert (sonata["composer"], sonata["composer_spare"]) == ("", "Domenico Cimarosa")
    # «NA» — поля нет, не испорчено: вторая колонка, как до #6855
    assert (katyusha["title"], katyusha["composer"], katyusha["composer_spare"]) == ("Katyusha", "Matvey Blanter", "")
    assert espana["title"] == "ESPAÑA CAÑÍ"  # испанское Ñ перед латиницей — не кракозябры


def test_spoiled_csv_title_is_replaced_by_the_same_title_from_the_score_not_by_the_song_name(tmp_path):
    """Название в CSV — это название партитуры, испорченное при выгрузке: его неиспорченный оригинал — надпись
    титула в самом файле, он раньше «песни» MuseScore."""
    rows = _pdmx_csv(tmp_path, [
        {"mxl": "./mxl/1/22/shchedryk.mxl", "title": SHCHEDRYK_CSV_TITLE, "song_name": "Carol of the Bells",
         "composer_name": _mojibake("Леонтович"), "artist_name": "NA"},
        {"mxl": "./mxl/1/22/untitled.mxl", "title": SHCHEDRYK_CSV_TITLE, "song_name": "Carol of the Bells",
         "composer_name": "NA", "artist_name": "Mykola Leontovych"},
    ])
    credits = [("title", "Щедрик (Shchedryk)"), ("composer", "Mykola Leontovych")]
    from_score = si.process_file((str(_pdmx_mxl(tmp_path, "shchedryk.mxl", credits)), rows, "", ""))
    from_spare = si.process_file((str(_pdmx_mxl(tmp_path, "untitled.mxl", [])), rows, "", ""))
    assert from_score["status"] == from_spare["status"] == "ok", (from_score, from_spare)
    material = mt.from_json(from_score["json"])
    assert (material.title, material.composer) == ("Щедрик (Shchedryk)", "Mykola Leontovych")
    material = mt.from_json(from_spare["json"])
    assert (material.title, material.composer) == ("Carol of the Bells", "Mykola Leontovych")


def test_no_clean_title_anywhere_gives_the_readable_part_then_the_file_name_not_mojibake(tmp_path):
    """music21 кладёт имя файла в ``movementName``, когда в файле его нет, — это не название; надписи без типа
    ``title`` (автор) — тоже."""
    rows = _pdmx_csv(tmp_path, [
        {"mxl": "./a/partly.mxl", "title": SHCHEDRYK_CSV_TITLE, "song_name": "NA", "composer_name": "NA"},
        {"mxl": "./a/spoiled.mxl", "title": _mojibake("Щедрик"), "song_name": "", "composer_name": ""},
    ])
    partly = si.process_file((str(_pdmx_mxl(tmp_path, "partly.mxl", [("composer", "Mykola Leontovych")])), rows, "", ""))
    spoiled = si.process_file((str(_pdmx_mxl(tmp_path, "spoiled.mxl", [])), rows, "", ""))
    partly_material = mt.from_json(partly["json"])
    assert partly_material.title.startswith("Shchedryk — ") and partly_material.title.endswith("Carol of the bells")
    assert works.readable_title(partly_material.title) == partly_material.title  # без кракозябр
    assert partly_material.composer == "Mykola Leontovych"
    assert mt.from_json(spoiled["json"]).title == "spoiled"


def test_score_names_prefer_work_title_and_creator_over_credits(tmp_path):
    from music21 import metadata

    s = stream.Score()
    s.insert(0, _bars((C_MAJOR_TUNE * 4)[:32], 4, 1.0, "4/4"))
    s.metadata = metadata.Metadata(title="Полюшко-поле", composer="Л. Книппер")
    path = tmp_path / "named.musicxml"
    s.write("musicxml", fp=str(path))
    assert si.score_names(path) == ("Полюшко-поле", "Л. Книппер")
    assert si.score_names(tmp_path / "нет такого.mxl") == ("", "")


def test_selection_written_before_6855_with_mojibake_in_title_still_gets_the_score_title(tmp_path):
    """``pdmx_batch run`` продолжает старый ``selection.jsonl``: там кракозябры в самом ``title``, «NA» — в авторе."""
    path = _pdmx_mxl(tmp_path, "old.mxl", [("title", "Щедрик (Shchedryk)"), ("composer", "Mykola Leontovych")])
    old_row = {"license": "publicdomain", "license_conflict": False, "title": SHCHEDRYK_CSV_TITLE, "composer": "NA"}
    material = mt.from_json(si.process_file((str(path), {"old": old_row}, "", ""))["json"])
    assert (material.title, material.composer) == ("Щедрик (Shchedryk)", "Mykola Leontovych")
    keep = {"license": "publicdomain", "license_conflict": False, "title": "  Ода  к радости ", "composer": "Бетховен"}
    assert si.final_names(path, dict(keep)) == ("Ода  к радости", "Бетховен")  # целое поле — как есть


def test_musescore_placeholder_credits_are_not_names(tmp_path):
    """Новый файл MuseScore несёт «Title»/«Composer» в титуле, пока их не заменят: это не название и не автор."""
    path = _pdmx_mxl(tmp_path, "draft.mxl", [("title", "Title"), ("composer", "Composer"), ("title", "Тёмная ночь")])
    assert si.score_names(path) == ("Тёмная ночь", "")
    rows = _pdmx_csv(tmp_path, [{"mxl": "./a/draft.mxl", "title": _mojibake("Тёмная ночь (Два бойца)"),
                                 "song_name": "Dark Night", "composer_name": _mojibake("Богословский"),
                                 "artist_name": "Nikita Bogoslovsky"}])
    blank = _pdmx_mxl(tmp_path, "draft.mxl", [("title", "Title"), ("composer", "Composer")])
    assert si.final_names(blank, dict(rows["draft"])) == ("Dark Night", "Nikita Bogoslovsky")
