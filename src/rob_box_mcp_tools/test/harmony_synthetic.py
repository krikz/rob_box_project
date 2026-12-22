"""Синтетический материал партитуры для тестов движка музыки робота (ADR-0154 PR-3).

Копия ``synthetic`` и таблиц тактов из ``src/rob_box_music/test/test_harmony_material.py`` ядра
(krikz/rob_box_dialog_core, тег v0.7.201): тест #4012 брал её из копии ядра в монорепо, а копии нет с #4932.
Материал наш, не чужая партитура: прогрессия известна по построению.
"""

from __future__ import annotations

from typing import Sequence, Tuple

from rob_box_music import knowledge as kn
from rob_box_music import material as mt
from rob_box_music.model import Key, PitchEvent

#: Ноты такта (четверти) на трезвучии ступени до мажора / ля минора, в коридоре лида 62..84.
MAJOR_BAR = {0: (72, 76, 79, 76), 1: (74, 77, 81, 77), 3: (77, 81, 84, 81), 4: (71, 74, 79, 74), 5: (69, 72, 76, 72)}
MINOR_BAR = {0: (69, 72, 76, 72), 3: (74, 77, 81, 77), 4: (71, 76, 80, 76), 5: (65, 69, 72, 69)}


def synthetic(degrees_per_bar: Sequence[int], *, meter: Tuple[int, int] = (4, 4), key: Key = Key(0, "major"),
              chords=None, bpm=None, lead_in: float = 0.0) -> mt.ScoreMaterial:
    """Материал: такт на ступень ``degrees_per_bar``; аккорд такта — трезвучие ступени (диатоническое)."""
    bar = mt.bar_beats(meter)
    table, home = (MAJOR_BAR, 0) if key.mode == "major" else (MINOR_BAR, 9)
    scale = kn.SCALES[key.mode]
    melody, spans = [], []
    for i, d in enumerate(degrees_per_bar):
        for k, midi in enumerate(table[d][:meter[0]]):
            beat = i * bar + k * bar / meter[0]
            if beat >= lead_in:
                melody.append(PitchEvent(midi + key.root - home, beat, bar / meter[0], 3 if k == 0 else 2))
        quality = "maj" if (scale[(d + 2) % 7] - scale[d]) % 12 == 4 else "min"
        spans.append(mt.ChordSpan(i * bar, bar, (key.root + scale[d]) % 12, quality, d))
    return mt.ScoreMaterial(material_id="local:synth01", title="Синтетика PR-3", composer="test", source="synthetic",
                            license="PD", meter=meter, bpm=bpm, key=key, melody=tuple(melody),
                            chords=tuple(spans) if chords is None else chords)
