"""#5542: под паузой темы держится аккорд песни, а не до мажор.

Раскладка русских песен на хор, 25.12.2026: хвост «Подмосковных вечеров» (ля минор) лёг на до мажор. В окне без единой
ноты счёт у всех аккордов нулевой, и побеждал первый по списку — до мажор, в любой тональности; так звучала почти
половина рингтонов архива. Пустое окно держит прежний аккорд, а до первой ноты — тонику.

В миноре своим стал и мажорный аккорд пятой ступени: под вводным тоном он штрафовался как чужой.
"""

from __future__ import annotations

import gzip
import json
from importlib.resources import files

import pytest

from rob_box_mcp_tools.core import harmonize as hz
from rob_box_mcp_tools.core import rtttl_ru
from rob_box_mcp_tools.core.rtttl_compose import melody_to_compose_params, rtttl_to_melody

pytestmark = pytest.mark.unit

HALF_BAR = 2.0
C_MAJOR = (0, 4, 7)
E_MAJOR = (4, 8, 11)
A_MINOR = (9, 0, 4)


def _by_half_bars(harmony):
    """Аккорд каждого полутакта и звучит ли в нём тема."""
    chords = [chord.pitch_classes for chord in harmony.chords for _ in range(round(chord.beats / HALF_BAR))]
    sounds = [False] * len(chords)
    at = 0.0
    for midi, beats in harmony.lead:
        for index in range(len(sounds)):
            begin = index * HALF_BAR
            if midi is not None and min(at + beats, begin + HALF_BAR) > max(at, begin):
                sounds[index] = True
        at += beats
    return chords, sounds


def _of_rtttl(rtttl):
    return melody_to_compose_params(rtttl_to_melody(rtttl))["harmony"]


def test_a_rest_keeps_the_chord_and_silence_before_the_tune_takes_the_tonic():
    notes = [(None, 2), (69, 1), (72, 1), (68, 1), (71, 1), (None, 6), (69, 1), (76, 1), (None, 2)]
    chords, _ = _by_half_bars(hz.harmonize(notes, 120, "A", "minor"))
    assert chords == [A_MINOR, A_MINOR, E_MAJOR, E_MAJOR, E_MAJOR, E_MAJOR, A_MINOR, A_MINOR]


def test_no_archive_tune_changes_the_chord_in_silence():
    archive = files("rob_box_mcp_tools.data") / "rtttl_melodies.jsonl.gz"
    with gzip.open(str(archive), "rt", encoding="utf-8") as lines:
        tunes = [json.loads(line) for line in lines][::50]
    silent = 0
    wrong = []
    for tune in tunes:
        try:
            harmony = _of_rtttl(tune["rtttl"])
        except ValueError:  # пустая запись архива
            continue
        root = hz.VALID_ROOTS.index(harmony.root)
        before = (root, (root + (4 if harmony.scale == "major" else 3)) % 12, (root + 7) % 12)
        for chord, sounds in zip(*_by_half_bars(harmony)):
            if not sounds:
                silent += 1
                wrong += [tune["name"]] if chord != before else []
            before = chord
    assert wrong == []
    assert silent > 50


@pytest.mark.parametrize("scale, dominant", [("minor", True), ("dorian", True), ("phrygian", False)])
def test_the_leading_tone_of_a_minor_tune_takes_the_major_dominant(scale, dominant):
    chords, _ = _by_half_bars(hz.harmonize([(69, 4), (68, 2), (None, 2), (69, 4)], 120, "A", scale))
    assert (chords[2] == E_MAJOR) is dominant


def test_katyusha_leans_on_the_major_dominant():
    harmony = _of_rtttl(rtttl_ru.records()["katyusha"]["rtttl"])
    assert (harmony.root, harmony.scale) == ("F", "minor")
    chords, sounds = _by_half_bars(harmony)
    assert sounds[3] and chords[3] == C_MAJOR


@pytest.mark.parametrize("root, scale, tonic", [("C", "majorPentatonic", C_MAJOR), ("A", "minorPentatonic", A_MINOR)])
def test_the_tonic_of_a_pentatonic_is_a_triad(root, scale, tonic):
    chords, _ = _by_half_bars(hz.harmonize([(None, 4), (69, 2), (67, 2)], 120, root, scale))
    assert chords[0] == tonic
