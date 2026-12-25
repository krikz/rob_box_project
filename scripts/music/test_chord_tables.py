"""``chord_tables.py`` (#5542): библиотека партитур → таблицы, по которым робот подбирает аккорды под мелодию.

``python -m pytest scripts/music/test_chord_tables.py -v`` — пакет ``rob_box_music`` из пина или чекаута ядра на
``PYTHONPATH`` (``scripts/music/core_music.py``, #4932). Партитуры — синтетические.
"""

from __future__ import annotations

import io
import json
import sys
import tarfile
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

import chord_tables as ct  # noqa: E402

from rob_box_music import material as mt  # noqa: E402
from rob_box_music.model import Key, PitchEvent  # noqa: E402

C, F, G = (0, 4, 7), (5, 9, 0), (7, 11, 2)
AM, DM, E, EM = (9, 0, 4), (2, 5, 9), (4, 8, 11), (4, 7, 11)


def _score(name, tonic, mode, chords, views=10, meter=(4, 4), title="Song"):
    """Партитура: аккорд на окно (полтакта или такт вальса), мелодия — его звуки, сопровождение — трезвучие с примой в
    басу."""
    window = 3.0 if meter == (3, 4) else 2.0
    melody, under, bass = [], [], []
    for place, triad in enumerate(chords):
        at = place * window
        melody += [PitchEvent(72 + triad[(place + step) % 3], at + step, 1.0, 2) for step in range(int(window))]
        under += [PitchEvent(48 + pitch, at, window, 2) for pitch in triad[1:]]
        bass.append(PitchEvent(36 + triad[0], at, window, 2))
    spans = tuple(mt.ChordSpan(place * window, window, root, "maj" if (third - root) % 12 == 4 else "min", None)
                  for place, (root, third, _fifth) in enumerate(chords))
    voices = tuple(mt.PartVoice(f"part:{number}", tuple(under[number::2])) for number in range(2))
    material = mt.ScoreMaterial(f"pdmx:{name}", title, "", "synthetic", "PD", meter, 100, Key(tonic, mode),
                                tuple(melody), spans, tuple(bass), stats=mt.MaterialStats(n_views=views), voices=voices)
    return f"pdmx_{name}.json", mt.to_json(material).encode("utf-8")


def _archive(path, scores):
    with tarfile.open(path, "w:gz") as archive:
        for name, body in [("LIBRARY.json", b"{}"), *scores]:
            info = tarfile.TarInfo(name)
            info.size = len(body)
            archive.addfile(info, io.BytesIO(body))
    return path


MAJOR_SONG = [C, F, G, C] * 3
MINOR_SONG = [AM, DM, E, AM] * 3


def _tune(*args, window=2.0, **kwargs):
    name, body = _score(*args, **kwargs)
    return ct.tune_of((window, body, name))


def test_the_most_viewed_scores_of_each_mode_and_meter_are_taken(tmp_path):
    archive = _archive(tmp_path / "scores.tar.gz", [
        _score("few", 0, "major", MAJOR_SONG, views=1), _score("many", 0, "major", MAJOR_SONG, views=900),
        _score("some", 0, "major", MAJOR_SONG, views=30), _score("minor", 9, "minor", MINOR_SONG),
        _score("waltz", 0, "major", MAJOR_SONG, meter=(3, 4)), _score("jig", 0, "major", MAJOR_SONG, meter=(6, 8))])
    assert [(window, name) for window, _body, name in ct.picked(archive, 2)] == [
        (2.0, "pdmx_many.json"), (2.0, "pdmx_some.json"), (2.0, "pdmx_minor.json"), (3.0, "pdmx_waltz.json")]


def test_the_right_chord_is_read_from_the_accompaniment():
    tune = _tune("a", 0, "major", MAJOR_SONG)
    assert tune.key == "2:major" and tune.lowest[:4] == [0, 5, 7, 0]
    assert [ct.TRIADS[chord] for chord in ct.answers(tune)] == MAJOR_SONG
    moved = _tune("b", 2, "major", [tuple((pitch + 2) % 12 for pitch in triad) for triad in MAJOR_SONG])
    assert [ct.TRIADS[chord] for chord in ct.answers(moved)] == MAJOR_SONG  # всё — от тоники


def test_a_window_without_a_clear_chord_neither_teaches_nor_judges():
    assert ct.fits([0.0] * 12) is None
    assert ct.fits([2.0] + [0.0] * 11) is None  # один звук аккорда не называет
    assert ct.fits([1.0] * 12) is None
    assert max(ct.fits([1.0, 0, 0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0])) == 1.0


@pytest.mark.parametrize("chords, clear", [
    (MINOR_SONG, True),
    ([AM, DM, EM, AM] * 3, False),  # ладовый минор: доминанта минорная
    ([AM, DM, E, DM] * 3, False)])  # бас кончается не тоникой
def test_only_songs_in_a_clear_key_teach(chords, clear):
    assert ct.settled(_tune("a", 9, "minor", chords)) is clear


def test_a_few_bars_are_not_a_song():
    assert _tune("a", 0, "major", [C, G, C]) is None
    assert ct.tune_of((2.0, b'{"schema": 1}', "broken.json")) is None


def test_the_tables_give_the_chords_back(tmp_path, capsys):
    """Сборка из архива: файл читается, а аккорды под такой же мелодией — те же. Проверка судит песни по названию."""
    songs = [_score(f"m{number}", 0, "major", MAJOR_SONG, title=("Other", "Wanted")[number % 2])
             for number in range(10)]
    songs += [_score(f"n{number}", 9, "minor", MINOR_SONG) for number in range(10)]
    archive, out = _archive(tmp_path / "scores.tar.gz", songs), tmp_path / "tables.json"
    assert ct.main(["build", str(archive), "--out", str(out), "--per-group", "10"]) == 0
    text = out.read_text(encoding="utf-8")
    data = json.loads(text)
    assert data["provenance"]["songs"] == {"2:major": 10, "2:minor": 10}
    assert text.count("\n    [") == 2 * (24 + 24)  # строка таблицы — строка файла
    windows = [{0: 1.0, 4: 1.0}, {5: 1.0, 9: 1.0}, {11: 1.0, 2: 1.0}, {0: 1.0, 7: 1.0}]
    assert ct.cc.held(windows, 0, False, ct.cc.tables_of(data["tables"]["2:major"])) == [C, F, G, C]

    capsys.readouterr()
    assert ct.main(["check", str(archive), "--per-group", "10", "--titles", "wanted"]) == 0
    printed = capsys.readouterr().out
    assert "2:major" in printed and "окон 60" in printed and "верных 100.0%" in printed and "2:minor" not in printed
