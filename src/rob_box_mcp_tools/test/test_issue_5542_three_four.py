"""Песни на три четверти хором (#5542): «Синий платочек» и «Школьный вальс» поются вальсом.

25.12.2026: одиннадцать из 77 русских песен (#3609) записаны на 3/4, а гармонизатор резал любую мелодию на такты по
четыре доли: аккорд менялся поперёк такта, бас и пэд сбивали вальс. Размер лежит в записи песни (``meter``); хор берёт
его из заказа, а рингтон архива размера не знает и остаётся на 4/4. Там же проверено второе: песня, которая влезает в
75 секунд, поётся целиком, — «День Победы» обрывался на полуслове.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from rob_box_mcp_tools.core import harmonize as hz
from rob_box_mcp_tools.core.rtttl_compose import melody_to_compose_params, rtttl_to_melody
from rob_box_mcp_tools.core.rtttl_ru import records
from rob_box_mcp_tools.engine.gen import choir_notes as cn
from rob_box_mcp_tools.engine.gen.choir import ChoirPiece
from rob_box_music.arrange.choir_parts import LONGEST_SECONDS, arrange_choir
from rob_box_music.rtttl import parse_rtttl

from .test_issue_5542_choir_notes import SCALE

pytestmark = pytest.mark.unit

RECORDS = records()
WALTZES = sorted(name for name, record in RECORDS.items() if record["meter"] == "3/4")
#: Четыре такта ля минора по три доли: Am, Dm, E, Am. Редкая тема — две ноты в такте.
SPARSE = ((69, 2), (72, 1), (74, 2), (77, 1), (76, 2), (80, 1), (69, 2), (72, 1))
#: Та же гармония восьмыми: шесть нот в такте.
DENSE = tuple((midi, 0.5) for midi in (69, 71, 72, 71, 69, 64, 74, 76, 77, 76, 74, 69,
                                       76, 77, 80, 77, 76, 71, 69, 71, 72, 71, 69, 69))
AM = (9, 0, 4)
DM = (2, 5, 9)
E = (4, 8, 11)
#: Аккорды обеих тем по тактам вальса: начало, доли, звуки.
BY_BAR = [(0.0, 3.0, AM), (3.0, 3.0, DM), (6.0, 3.0, E), (9.0, 3.0, AM)]


def _piece(name):
    return ChoirPiece(title=RECORDS[name]["title"], source_id=name, record=RECORDS[name])


def _song(name):
    """Песня так, как её получает счёт голосов: заказ прошёл через файл."""
    return cn.order_song(json.loads(json.dumps(_piece(name).order(Path("song.mp3")))))


def _waltz(notes, **options):
    return hz.harmonize(notes, 120, "A", "minor", options=hz.HarmonizeOptions(**options), per_bar=3.0)


def _chords(harmony):
    return [(chord.start, chord.beats, chord.pitch_classes) for chord in harmony.chords]


# ── песня из каталога ──

def test_the_catalogue_has_waltzes():
    assert {"siniy_platochek", "shkolnyy_vals"} <= set(WALTZES)


@pytest.mark.parametrize("name", WALTZES)
def test_a_waltz_is_sung_in_its_own_bars(name):
    """Такт — три доли, аккорд меняется на первой, темп — как записан, слова на мелодию ложатся."""
    song = _song(name)
    beats = song.bars * 3
    assert (song.per_bar, song.bpm) == (3.0, parse_rtttl(RECORDS[name]["rtttl"])[1])
    assert all(start % 3 == 0 for start, _length, _tones in song.chords)
    assert sum(length for _start, length, _tones in song.chords) == beats
    assert sum(length for _midi, _start, length in song.bass) == beats
    assert cn.carries_words(_piece(name))


def test_a_ringtone_without_a_meter_is_in_four():
    assert cn.order_song({"title": "Scale", "record": SCALE}).per_bar == 4.0


@pytest.mark.parametrize("name", sorted(RECORDS))
def test_a_song_that_fits_is_sung_to_the_end(name):
    """До 75 секунд — целиком, короткая — ещё и несколько раз; длиннее — только тогда с обрывом."""
    song = _song(name)
    whole = arrange_choir(song).bars % song.bars == 0
    assert whole or song.seconds(song.bars) > LONGEST_SECONDS


# ── гармония в такте на три доли ──

@pytest.mark.parametrize("rhythm", ["auto", "half", "bar"])
def test_a_sparse_waltz_has_one_step_a_bar(rhythm):
    """Половины у такта в три доли нет: и «полтакта» здесь — целый такт."""
    harmony = _waltz(SPARSE, harmonic_rhythm=rhythm)
    assert _chords(harmony) == BY_BAR
    assert harmony.bass == ((45, 3.0), (38, 3.0), (40, 3.0), (45, 3.0))
    assert [length for _tones, length in harmony.pad] == [3.0] * 4
    assert (harmony.bars, harmony.decisions["bass_step"]) == (4, 3.0)


def test_a_dense_waltz_steps_on_every_beat():
    """Бас: корень, корень, квинта; последняя восьмая такта подводит к следующему аккорду."""
    harmony = _waltz(DENSE)
    assert _chords(harmony) == BY_BAR
    assert harmony.bass == (
        (45, 1.0), (45, 1.0), (52, 0.5), (40, 0.5),
        (38, 1.0), (38, 1.0), (45, 0.5), (41, 0.5),
        (40, 1.0), (40, 1.0), (47, 0.5), (43, 0.5),
        (45, 1.0), (45, 1.0), (52, 1.0))
    assert [length for _tones, length in harmony.pad] == [1.0] * 12
    assert harmony.decisions["bass_step"] == 1.0


@pytest.mark.parametrize("notes, bass", [
    (SPARSE, ((45, 3.0), (52, 2.5), (40, 0.5))),
    (DENSE, ((45, 1.0), (45, 1.0), (52, 1.0), (45, 1.0), (45, 1.0), (52, 0.5), (40, 0.5)))])
def test_a_chord_of_two_bars_is_walked_by_the_bars_of_a_waltz(notes, bass):
    """Редкий бас берёт корень и квинту по такту на каждую, плотный начинает корнем оба такта."""
    harmony = _waltz(notes, chords=("Am", "Am", "Dm", "E"))
    assert _chords(harmony)[0] == (0.0, 6.0, AM)
    assert harmony.bass[:len(bass)] == bass


def test_a_waltz_has_no_drums_of_four():
    """Рисунки ударных — 16 шагов такта 4/4: в вальсе они разъехались бы с мелодией."""
    assert (_waltz(DENSE).drums, _waltz(DENSE).hats) == ("", "")
    assert _waltz(DENSE, drums="X..x", hats="-").drums == "X..x"


def test_named_chords_go_by_the_bars_of_a_waltz():
    assert _chords(_waltz(SPARSE, chords=("Am", "Dm", "E", "Am"))) == BY_BAR
    with pytest.raises(ValueError, match="5 аккордов на тему из 4 тактов"):
        _waltz(SPARSE, chords=("Am", "Dm", "E", "Am", "Dm"))


@pytest.mark.parametrize("per_bar, before, after, bars", [(4, 3.0, 0.0, 3), (3.0, 2.0, 1.0, 4)])
def test_the_pickup_falls_before_the_first_bar(per_bar, before, after, bars):
    """Затакт — последняя доля вступительного такта: пауза перед ним — две доли вальса, а не три."""
    pickup = rtttl_to_melody("up:d=4,o=5,b=120:c,2e,e,2g,g,2c6")
    lead = melody_to_compose_params(pickup, per_bar=per_bar)["harmony"].lead
    assert lead[0] == (None, before) and lead[1][1] == 1.0
    assert sum(length for midi, length in lead[-1:] if midi is None) == after
    assert sum(length for _midi, length in lead) == bars * per_bar


@pytest.mark.parametrize("per_bar, after, bars", [(4, 0.0, 2), (3.0, 1.0, 3)])
def test_the_tail_fills_the_last_bar(per_bar, after, bars):
    tune = rtttl_to_melody("up:d=4,o=5,b=120:2c,e,2g,e,2c")
    lead = melody_to_compose_params(tune, per_bar=per_bar)["harmony"].lead
    assert sum(length for midi, length in lead[-1:] if midi is None) == after
    assert sum(length for _midi, length in lead) == bars * per_bar
