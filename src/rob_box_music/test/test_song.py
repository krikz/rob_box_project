"""PR-11 ADR-0149: песня (``Form.kind == song``) в модели v2 — валидатор и рендер на событиях нот.

Материал здесь собран руками (без ``harmonize``: пакет чистый); песня по настоящему ``harmonize`` —
``rob_box_mcp_tools/test/test_engine_classic.py``.
"""

from __future__ import annotations

from dataclasses import replace

import pytest

from rob_box_music import knowledge as kn
from rob_box_music.arrange.song import SongMaterial, song_track, verse_count
from rob_box_music.model import TrackError, validate
from rob_box_music.render.events import program_events
from rob_box_music.render.renardo import render

#: Ля минор, 2 такта, ритм не по сетке 16-х (пунктирная 16-я + 32-я), пауза внутри.
LEAD = ((69, 0.75), (72, 0.375), (71, 0.125), (None, 0.75), (76, 2.0), (74, 1.0), (72, 1.0), (69, 2.0))
BASS = ((45, 2.0), (45, 2.0), (40, 2.0), (45, 2.0))
PAD = (((57, 60, 64), 2.0), ((57, 60, 64), 2.0), ((56, 59, 64), 2.0), ((57, 60, 64), 2.0))


def material(**kw):
    base = dict(melody_id="am", title="Ля", bpm=96, root=9, mode="harmonicMinor", lead=LEAD, bass=BASS, pad=PAD,
                pad_sus=0.4, drums="X...o...X...o...", hats="-.-.-.-.-.-.-.-.")
    return SongMaterial(**{**base, **kw})


def test_song_form_is_verses_of_the_whole_melody():
    track = song_track(material(), seed=1)
    assert track.form.song and track.bpm == 96 and len(track.form.sections) == verse_count(2) == 3
    assert [s.bars for s in track.form.sections] == [2, 2, 2] and track.hook.bars == 2


def test_song_has_no_club_look_no_sidechain_and_no_sweep():
    """PR-7 × PR-11: у песни нет клубного вида секции — ни сайдчейна (``amplify`` по огибающей), ни LPF-свипа;
    уровень по куплетам меняет только состав ролей. ``trim`` — дефолт: песня вне сета (``Program.master`` пуст)."""
    track = song_track(material(), seed=1)
    assert track.mix.duck == () and track.mix.duck_roles == frozenset() and track.mix.lpf == {}
    program = render(track, "A")
    _p, events = program_events(program.code, program.form_beats)
    assert events and all("lpf" not in e.fx for e in events)
    assert "lpf=" not in program.code and program.master == {}
    for role in ("bass", "pad"):
        assert {round(e.amp / e.gate, 3) for e in events if e.slot == program.slots[role]} <= {1.0} | set(
            kn.ACCENT_AMPLIFY), role


def test_off_grid_melody_is_heard_note_for_note():
    track = song_track(material(), seed=1)
    program = render(track, "B")
    _p, events = program_events(program.code, program.form_beats)
    lead = sorted((e.beat, int(e.midi), e.sus_beats) for e in events if e.slot == program.slots["lead"])
    assert lead == sorted((p.beat, p.midi, p.dur_beats) for p in track.parts["lead"].pitches)
    assert program.form_beats == 24.0


def test_song_bass_sounds_at_its_written_pitch():
    """#3526: SynthDef ``bass`` сам берёт ``freq / 4`` — песня поднимает его на ``SYNTH_OCTAVE_DROP`` октав, и бас
    звучит на высоте нот (без подъёма ноты 38..47 звучали 18–31 Гц — хлопками вместо тона). Лид не поднимается."""
    track = song_track(material(), seed=1)
    assert track.parts["bass"].synth_or_sample == "bass" and kn.SYNTH_OCTAVE_DROP["bass"] == 2
    assert track.parts["bass"].level_db == kn.SONG_ROLE_LEVEL_DB["bass"]
    assert track.parts["lead"].synth_or_sample == "pluck", "маримбу на её потолке amp (−59.3) в песне не слышно"
    assert track.parts["lead"].level_db == kn.SONG_ROLE_LEVEL_DB["lead"] == -44.0, "тема впереди - у потолка pluck"
    program = render(track, "A")
    _p, events = program_events(program.code, program.form_beats)
    bass = sorted((e.beat, int(e.midi)) for e in events if e.slot == program.slots["bass"])
    assert bass == sorted((p.beat, p.midi + 24) for p in track.parts["bass"].pitches)
    assert kn.SYNTH_OCTAVE_DROP.get(track.parts["lead"].synth_or_sample, 0) == 0
    lead = sorted(int(e.midi) for e in events if e.slot == program.slots["lead"])
    assert lead == sorted(p.midi for p in track.parts["lead"].pitches)


def test_song_bass_keeps_the_amp_the_owner_heard():
    """rob_box_project#6593: уровень баса песни выведен из замера ``bass``, а не записан числом. ``amp`` баса песни —
    тот, что владелец слушал 20.12 (−38 по модели того дня, −24.4 при 0.4); перемер ``bass`` его не сдвигает."""
    from rob_box_music.arrange import mix

    heard_level, heard_model_db = kn.SONG_BASS_HEARD
    assert (heard_level, heard_model_db) == (-38.0, -24.4)
    heard_amp = 0.4 * 10.0 ** ((heard_level - heard_model_db) / 20.0)
    track = song_track(material(), seed=1)
    assert track.parts["bass"].synth_or_sample == "bass" and kn.AMP_EXPONENT.get("bass", 1.0) == 1.0
    assert mix.level_amp("bass", track.parts["bass"]) == pytest.approx(heard_amp, rel=1e-3)
    measured = kn.LAYER_MEASURED_DB["bass"][1]["bass"]
    assert kn.SONG_ROLE_LEVEL_DB["bass"] == round(heard_level + measured - heard_model_db, 2)
    assert (measured, kn.SONG_ROLE_LEVEL_DB["bass"]) == (-20.81, -34.41), "замер 20.12 на высоте нот — уровень прежний"


def test_octave_drop_table_matches_the_synthdefs():
    """Таблица ``SYNTH_OCTAVE_DROP`` — то, что делает SynthDef renardo: ``freq / 4`` — две октавы вниз."""
    renardo_lib = pytest.importorskip("renardo_lib")
    from pathlib import Path

    defs = Path(renardo_lib.__file__).parent / "SynthDefManagement" / "sclang_code" / "scsynth"
    for synth, octaves in kn.SYNTH_OCTAVE_DROP.items():
        code = (defs / f"{synth}.scd").read_text(encoding="utf-8").replace(" ", "")
        assert f"freq=(freq/{2 ** octaves})" in code or f"freq=freq/{2 ** octaves}" in code, synth
    # rob_box_project#6593: subbass — freq / 3; подъём ступени +7 оставляет ту же ступень октавой ниже
    for synth in kn.SYNTH_ROOT_LIFT:
        code = (defs / f"{synth}.scd").read_text(encoding="utf-8").replace(" ", "")
        assert "freq=freq/3;" in code, synth


def test_long_melody_is_one_full_verse():
    long_lead = LEAD * 20  # 40 тактов
    track = song_track(material(lead=long_lead, bass=BASS * 20, pad=PAD * 20), seed=2)
    assert len(track.form.sections) == 1 and track.form.sections[0].roles >= {"kick", "lead", "bass"}


def test_no_drums_means_no_drum_roles():
    track = song_track(material(drums="", hats=""), seed=1)
    assert set(track.parts) == set(kn.TONAL_ROLES)


def test_accompaniment_in_a_foreign_key_is_rejected():
    foreign = tuple(((61, 63, 66), d) for _c, d in PAD)  # C# F# — чужой лад
    with pytest.raises(TrackError) as err:
        song_track(material(pad=foreign, bass=tuple((42, d) for _m, d in BASS)), seed=1)
    assert err.value.path.startswith("parts.") and "в ладу" in err.value.reason


def test_parts_of_different_length_are_refused():
    with pytest.raises(ValueError, match="bass"):
        song_track(material(bass=BASS[:-1]), seed=1)


def test_club_rules_still_hold_for_club_form():
    track = song_track(material(), seed=1)
    with pytest.raises(TrackError) as err:
        validate(replace(track, form=replace(track.form, kind=kn.FORM_CLUB)))
    assert err.value.path == "form.bars_total"
