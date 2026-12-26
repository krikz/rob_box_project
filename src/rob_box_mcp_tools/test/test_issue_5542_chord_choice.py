"""#5542: аккорды под мелодию без сопровождения подбирают таблицы, посчитанные на партитурах.

Правила, которые были раньше, ставили под «Коробейников» A# и Gm там, где в песеннике тоника и доминанта. Таблицы
(``data/chord_tables.json``, ``scripts/music/chord_tables.py``) выбирают ряд аккордов сразу на всю песню.
"""

from __future__ import annotations

import gzip
import itertools
import json
import math
from importlib.resources import files

import pytest

from rob_box_mcp_tools.core import chord_choice as cc
from rob_box_mcp_tools.core import harmonize as hz
from rob_box_mcp_tools.core.rtttl_compose import melody_to_compose_params, rtttl_to_melody
from rob_box_mcp_tools.core.rtttl_ru import records
from rob_box_mcp_tools.engine.classic import song_material
from rob_box_music.arrange.song import song_track

pytestmark = pytest.mark.unit

#: Песня → её аккорды по тактам в ля миноре или до мажоре, как в песеннике.
SONGBOOK = {
    "korobeyniki": "E | Am | E | Am | Dm | E Am | E | Am",
    "v_trave_sidel_kuznechik": "Am | Am E | E Am | Am E | E Am | E Am | Am | E Am | Am",
    "goluboy_vagon": "Am | Dm | G | C | Am Dm | E Am | Am E | Am | Am Dm | E Am | Am Dm | Am | Am Dm | E Am | Am Dm "
                     "| Am",
    "vo_pole_beryoza_stoyala": "Am | Am C | Dm E | E Am | Am E | Am | Am | Am C | Dm E | E Am | Am E | Am",
    "serenkiy_kozlik": "C | C | G | C | C | C | G | C | G | C | G | C | G | C | G | C",
    "iz_za_ostrova_na_strezhen": "C | C | C | G | C | F | C | C | C | F | C | C | C",
}


def _harmony(record):
    per_bar = 3.0 if record.get("meter") == "3/4" else 4.0
    return melody_to_compose_params(rtttl_to_melody(record["rtttl"]), per_bar=per_bar)["harmony"], per_bar


def _by_bars(harmony, per_bar):
    """Аккорды по тактам, перенесённые в ля минор или до мажор."""
    shift = (0 if harmony.scale == "major" else 9) - hz.VALID_ROOTS.index(harmony.root)
    window = 3.0 if per_bar == 3.0 else 2.0
    names = []
    for chord in harmony.chords:
        root, third, _fifth = chord.pitch_classes
        name = hz.VALID_ROOTS[(root + shift) % 12] + ("m" if (third - root) % 12 == 3 else "")
        names += [name] * round(chord.beats / window)
    step = round(per_bar / window)
    bars = [names[at:at + step] for at in range(0, len(names), step)]
    return " | ".join(bar[0] if len(set(bar)) == 1 else " ".join(bar) for bar in bars)


# ── песни ──

@pytest.mark.parametrize("name", sorted(SONGBOOK))
def test_a_known_song_gets_the_chords_of_the_songbook(name):
    assert _by_bars(*_harmony(records()[name])) == SONGBOOK[name]


@pytest.mark.parametrize("name", ["pacman", "berivan", "svensven", "freeku", "hond", "flatbeat"])
def test_a_tune_whose_key_was_guessed_wrong_still_makes_a_song(name):
    """Хроматическая мелодия тянет аккорды из лада, а трек с басом вне лада отвергается: пока таблицы предлагали и
    редкие аккорды, эти рингтоны не собирались."""
    with gzip.open(str(files("rob_box_mcp_tools.data") / "rtttl_melodies.jsonl.gz"), "rt", encoding="utf-8") as lines:
        record = next(row for row in map(json.loads, lines) if row["name"] == name)
    assert song_track(song_material(record, record["title"]), seed=7).bpm > 0


# ── выбор ряда ──

def _rows(seed, *shape):
    """Псевдослучайные числа таблиц: у каждого ряда аккордов — свой счёт, ничьих нет."""
    size = math.prod(shape)
    values = [math.sin(seed + 12.9898 * place) * 100 for place in range(size)]
    for width in reversed(shape[1:]):
        values = [values[at:at + width] for at in range(0, len(values), width)]
    return values


def test_the_row_of_chords_is_the_likeliest_of_all():
    """Счёт сходится с полным перебором рядов."""
    rows = {"notes": _rows(1, 24, 12), "moves": _rows(2, 24, 24), "first": _rows(3, 24), "last": _rows(4, 24)}
    windows = [{0: 1.0, 7: 1.0}, {5: 2.0}, {2: 0.5, 11: 1.5}]

    def score(row):
        heard = sum(rows["notes"][chord][step] * beats for chord, window in zip(row, windows)
                    for step, beats in window.items())
        moved = sum(rows["moves"][before][after] for before, after in zip(row, row[1:]))
        return rows["first"][row[0]] + heard + moved + rows["last"][row[-1]]

    best = max(itertools.product(range(24), repeat=3), key=score)
    assert cc.likeliest(windows, 0, cc.tables_of(rows)) == [cc.triads()[chord] for chord in best]


def test_a_song_moved_to_another_key_moves_its_chords():
    windows = [{0: 2.0}, {4: 1.0, 7: 1.0}, {2: 1.0, 11: 1.0}, {0: 2.0}]
    moved = [{(pitch + 5) % 12: beats for pitch, beats in window.items()} for window in windows]
    at_home = cc.chords_under(windows, 0, False, 2.0)
    assert at_home[0] == at_home[-1] == (0, 4, 7) and at_home[2] == (7, 11, 2)
    assert cc.chords_under(moved, 5, False, 2.0) == [tuple((pitch + 5) % 12 for pitch in chord) for chord in at_home]


@pytest.mark.parametrize("minor, tonic", [(False, (9, 1, 4)), (True, (9, 0, 4))])
def test_silence_keeps_the_chord(minor, tonic):
    """До первой ноты — тоника, под паузой — прежний аккорд, и тишина ряд не меняет."""
    third = tonic[1]
    sounding = [{9: 1.0, third: 1.0}, {11: 1.0, 8: 1.0}, {9: 2.0}]
    chords = cc.chords_under([{}, sounding[0], sounding[1], {}, {}, sounding[2], {}], 9, minor, 2.0)
    assert chords == [tonic, tonic, (4, 8, 11), (4, 8, 11), (4, 8, 11), tonic, tonic]
    assert cc.chords_under([{}, {}], 9, minor, 2.0) == [tonic, tonic]


# ── файл таблиц ──

def test_the_file_has_a_table_for_each_mode_and_meter():
    data = json.loads((files("rob_box_mcp_tools.data") / cc.TABLES_FILE).read_text(encoding="utf-8"))
    assert set(data["tables"]) == {cc.table_key(beats, minor) for beats in (2.0, 3.0) for minor in (False, True)}
    for rows in data["tables"].values():
        assert [len(row) for row in rows["notes"]] == [12] * 24 and [len(row) for row in rows["moves"]] == [24] * 24
        assert len(rows["first"]) == len(rows["last"]) == 24
        assert all(isinstance(value, int) for value in itertools.chain(*rows["notes"], *rows["moves"], rows["first"]))
    assert min(data["provenance"]["songs"].values()) >= 300


@pytest.mark.parametrize("minor", [False, True])
@pytest.mark.parametrize("beats", [2.0, 3.0])
def test_the_tables_know_what_a_dominant_is_for(beats, minor):
    """После мажорной доминанты чаще всего идёт она же или тоника; вводный тон звучит под ней, а не под тоникой и
    субдоминантой. Аккордов, которых в партитурах почти нет, таблицы не предлагают."""
    tables = cc._tables()[cc.table_key(beats, minor)]
    dominant, tonic = cc.triads().index((7, 11, 2)), int(minor)
    after = [row[dominant] for row in tables.moves]
    assert set(sorted(range(24), key=after.__getitem__)[-2:]) == {dominant, tonic}
    subdominant = cc.triads().index((5, 8, 0) if minor else (5, 9, 0))
    assert tables.notes[dominant][11] > max(tables.notes[tonic][11], tables.notes[subdominant][11])
    assert 8 <= sum(value > -5000 for value in tables.first) <= 18
