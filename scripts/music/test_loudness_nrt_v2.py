"""Юнит-тесты харнесса ``loudness_nrt_v2.py`` без SuperCollider (issue #3422, ADR-0152 §7 PR-2).

``python -m pytest scripts/music/test_loudness_nrt_v2.py -v`` (нужны numpy и пакет ``rob_box_music`` из пина или чекаута ядра на ``PYTHONPATH`` (``scripts/music/core_music.py``, #4932) —
харнесс добавляет его сам).
"""

from __future__ import annotations

import argparse
import random
import struct
import sys
from pathlib import Path
from typing import Tuple

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

import loudness_nrt_v2 as nrt  # noqa: E402

SR = nrt.SAMPLE_RATE


def _events(role: str = "pad", root: str = "A#"):
    return nrt.program_events(nrt.load_frame()["programs"][role][root])


def test_score_is_deterministic_and_independent_of_event_order():
    program, events = _events("lead")
    shuffled = list(events)
    random.Random(3).shuffle(shuffled)
    a = nrt.score(events, program.bpm, "defs", {}, {}, 70.0)
    b = nrt.score(shuffled, program.bpm, "defs", {}, {}, 70.0)
    assert a == b
    assert nrt.encode_score(a) == nrt.encode_score(b)


def test_score_timestamps_and_note_parameters_follow_program_events():
    program, events = _events("pad")
    bundles = nrt.score(events, program.bpm, "defs", {}, {}, 70.0)
    notes = bundles[3:-1]
    assert len(notes) == len(events) == 48  # аккорд из 3 нот каждые 8 долей, форма 128 долей
    beat_dur = 60.0 / 124.0
    first = sorted(events, key=lambda e: (e.beat, e.midi))[0]
    time, msgs = notes[0]
    assert time == pytest.approx(first.beat * beat_dur + nrt.NOTE_OFFSET_S)
    synth = msgs[2]
    assert synth[:2] == ("/s_new", "sinepad")
    args = dict(zip(synth[5::2], synth[6::2]))
    assert args["amp"] == pytest.approx(0.11)
    assert args["sus"] == pytest.approx(8 * beat_dur)  # ``sus`` не задан → ``dur`` (Players.py)
    assert args["freq"] == pytest.approx(nrt.midi_hz(first.midi))
    names = [m[1] for m in msgs[1:]]
    assert names == ["startSound", "sinepad", "reverb", "makeSound"]
    assert notes[-1][0] == pytest.approx(max(e.beat for e in events) * beat_dur + nrt.NOTE_OFFSET_S)


def _note_args(ev, buffers=None):
    """Имя синта и его аргументы из ``/s_new`` ноты."""
    message = nrt.note_messages(ev, 0, 2000, 0.5, buffers or {})[2]
    keys = message[5::2]
    assert len(keys) == len(set(keys)), "аргумент послан дважды"
    return message[1], dict(zip(keys, message[6::2]))


def test_synth_note_carries_the_arguments_renardo_sends():
    """#6884: Renardo кладёт в ``/s_new`` синта свои умолчания. Без них SynthDef играет своей огибающей и своим
    ``rate``, и замер расходится с роботом (``ambi`` — на 5.5 дБ)."""
    _program, events = _events("pad")
    ev = next(e for e in events if not e.fx.get("lpf"))
    _name, args = _note_args(ev)
    unset = {key: value for key, value in nrt.NOTE_ARGS.items() if key not in ev.fx}
    assert {key: args[key] for key in unset} == unset
    assert args["rate"] == 1.0
    assert args["atk"] == args["decay"] == args["rel"] == 0.01
    assert args["dur"] == ev.sus_beats
    assert all(isinstance(value, float) for value in nrt.NOTE_ARGS.values()), "целое уйдёт в OSC другим типом"


def test_effect_of_the_note_overrides_the_renardo_default_on_the_synth():
    _program, events = _events("lead")
    ev = next(e for e in events if e.fx.get("hpf") and e.fx.get("lpf"))
    _name, args = _note_args(ev)
    assert (args["hpf"], args["lpf"]) == (ev.fx["hpf"], ev.fx["lpf"])
    assert nrt.NOTE_ARGS["hpf"] == nrt.NOTE_ARGS["lpf"] == 0.0


def test_sample_note_keeps_its_own_short_argument_list():
    _program, events = _events("kick")
    name, args = _note_args(events[0], {events[0].sample: (7, 2)})
    assert name == "play2"
    assert set(args) == {"buf", "bus", "amp", "sus", "pan", "fmod", "blur", "beat_dur"}
    assert args["buf"] == 7


def test_score_head_loads_defs_buffers_and_master_without_dynamics():
    program, events = _events("kick")
    bundles = nrt.score(events, program.bpm, "/d", {"X0": (1, 1)}, {"X0": "/s/x.wav"}, 66.0)
    assert bundles[0] == (0.0, [("/d_loadDir", "/d"), ("/b_allocRead", 1, "/s/x.wav")])
    master = bundles[2][1][0]
    assert master[:3] == ("/s_new", "masterfilter", nrt.MASTER_NODE)
    assert dict(zip(master[5::2], master[6::2])) == {"dyn": 0.0, "gain": 0.5}
    hit = bundles[3][1]
    assert hit[2][1] == "play1" and dict(zip(hit[2][5::2], hit[2][6::2]))["buf"] == 1
    assert bundles[-1] == (66.0, [("/c_set", 0, 0.0)])


def test_effects_follow_renardo_order_and_skip_zero():
    program, events = _events("lead")
    ev = next(e for e in events if e.fx.get("hpf"))
    names = [name for name, _args in nrt._effects(ev, 0.5)]
    assert names == ["highPassFilter", "lowPassFilter", "reverb"]
    quiet = next(e for e in events if not e.fx.get("hpf"))
    assert "highPassFilter" not in [name for name, _args in nrt._effects(quiet, 0.5)]


def test_encode_score_frames_bundles_with_length_and_ntp_time():
    raw = nrt.encode_score([(1.5, [("/c_set", 0, 0.0)])])
    size = struct.unpack(">i", raw[:4])[0]
    assert size == len(raw) - 4
    assert raw[4:12] == b"#bundle\0"
    assert struct.unpack(">II", raw[12:20]) == (1, 1 << 31)


def test_frame_code_swaps_synth_and_constant_amp():
    code = nrt.load_frame()["programs"]["pad"]["D"]
    out = nrt.frame_code(code, "ambi", 0.055)
    assert "p3 >> ambi(" in out and "sinepad" not in out
    assert "amp=0.055" in out and "amp=0.11" not in out
    program, events = nrt.program_events(out)
    assert {e.synth for e in events} == {"ambi"}


@pytest.mark.parametrize(
    ("synth", "octaves", "step"),
    [("bass", 2, 0), ("jbass", 2, 0), ("wsawbass", 1, 0), ("subbass", 0, 7), ("wobblebass", 0, 0)],
)
def test_frame_code_lifts_a_note_dropping_synth_like_the_render(synth, octaves, step):
    """rob_box_project#6593: ``bass``/``jbass`` (``freq / 4``) рендер поднимает на две октавы, ``subbass``
    (``freq / 3``) — на ступень +7; замер рамки — так же."""
    code = nrt.load_frame()["programs"]["bass"]["D"]
    out = nrt.frame_code(code, synth)
    assert f"root={step}, oct={octaves}," in out
    _program, events = nrt.program_events(out)
    _program, plain = nrt.program_events(code)
    assert sorted(e.midi for e in events) == sorted(e.midi + 12 * octaves + step for e in plain)


def _tone(*freqs: float, seconds: float = 2.0):
    t = np.arange(int(seconds * SR)) / SR
    return sum(np.sin(2 * np.pi * f * t) for f in freqs)


@pytest.mark.parametrize("freq,band", [(80.0, 0), (1000.0, 1), (4000.0, 2)])
def test_band_shares_put_a_sine_into_its_band(freq, band):
    shares = nrt.band_shares(_tone(freq))
    assert shares[band] > 0.99
    assert sum(shares) == pytest.approx(1.0, abs=1e-9)


def test_band_shares_split_equal_tones_evenly():
    low, mid, high = nrt.band_shares(_tone(100.0, 1000.0, 3000.0))
    assert (low, mid, high) == pytest.approx((1 / 3, 1 / 3, 1 / 3), abs=0.01)


def test_band_shares_reject_silence_and_rms_of_full_scale_sine():
    with pytest.raises(ValueError):
        nrt.band_shares(np.zeros(SR))
    assert nrt.rms_db(_tone(440.0)) == pytest.approx(-3.01, abs=0.01)
    assert nrt.rms_db(np.zeros(10)) == -200.0


# ── Читаемость темы (#тема-лид) ──────────────────────────────────────────────────────────────────────────────


def _chorus_tone(f0: float, seconds: float, detune_cents: Tuple[float, ...] = (0.0,)) -> np.ndarray:
    t = np.arange(int(seconds * SR)) / SR
    return sum(np.sin(2 * np.pi * f0 * 2 ** (c / 1200) * t) for c in detune_cents) / len(detune_cents)


def test_pitch_purity_drops_with_chorus_detune():
    clean = nrt.pitch_purity(_chorus_tone(440.0, 0.8), 440.0)
    chorus = nrt.pitch_purity(_chorus_tone(440.0, 0.8, (-60.0, -26.0, 0.0, 26.0, 60.0)), 440.0)
    assert clean > 0.95
    assert chorus < 0.5


def test_note_shape_measures_tail_after_sus():
    t = np.arange(int(1.5 * SR)) / SR
    sus = 0.2
    env = np.where(t < sus, 1.0, np.exp(-(t - sus) / 0.1))  # −30 дБ через 0.1·ln(10^1.5) ≈ 345 мс
    shape = nrt.note_shape(np.sin(2 * np.pi * 440 * t) * env, 0.0, sus, 1.5)
    assert shape["attack_ms"] <= 10.0
    assert 300.0 <= shape["tail_ms"] <= 400.0


def test_brightness_band_share():
    lo, hi = _chorus_tone(300.0, 0.5), _chorus_tone(2000.0, 0.5)
    assert nrt.brightness(lo)["bright_share"] < 0.01
    assert nrt.brightness(hi)["bright_share"] > 0.99
    assert nrt.brightness(lo + hi)["centroid_hz"] == pytest.approx(1150, abs=30)


# ── Каталог renardo_lib (#6302: путь зависит от Python образа) ───────────────────────────────────────────────


def _rig_args(tmp_path: Path, renardo=None) -> argparse.Namespace:
    return argparse.Namespace(renardo=renardo, samples=str(tmp_path / "samples"), out=str(tmp_path / "out"),
                              sclang="sclang", scsynth="scsynth", timeout=1.0)


def test_renardo_directory_defaults_to_the_package_installed_in_this_python(tmp_path, monkeypatch):
    """Каталог пакета зависит от Python образа (в образе Lyrical — окружение), поэтому в скрипт не зашит."""
    package = tmp_path / "site-packages" / "renardo_lib"
    package.mkdir(parents=True)
    (package / "__init__.py").write_text("raise RuntimeError('импорт поднимает Renardo')\n", encoding="utf-8")
    monkeypatch.syspath_prepend(str(package.parent))
    monkeypatch.delitem(sys.modules, "renardo_lib", raising=False)

    assert nrt.installed_renardo() == package
    assert nrt._rig(_rig_args(tmp_path)).renardo == package
    assert "renardo_lib" not in sys.modules, "пакет найден без импорта"


def test_explicit_renardo_directory_wins_over_the_installed_package(tmp_path, monkeypatch):
    monkeypatch.setattr(nrt, "installed_renardo", lambda: tmp_path / "installed")
    assert nrt._rig(_rig_args(tmp_path, renardo=str(tmp_path / "wheel" / "renardo_lib"))).renardo == (
        tmp_path / "wheel" / "renardo_lib"
    )


def test_missing_renardo_package_is_reported_before_anything_is_written(tmp_path, monkeypatch):
    monkeypatch.setattr(nrt, "installed_renardo", lambda: None)
    with pytest.raises(SystemExit, match="--renardo"):
        nrt._rig(_rig_args(tmp_path))
    assert not (tmp_path / "out").exists()


# ── Файлы стилей (--files, #3550) ────────────────────────────────────────────────────────────────────────────


def _file_events(role: str, name: str):
    code, beats = nrt.file_code(role, name, 0.85)
    program, events = nrt.program_events(code, beats, loops=True)
    return program, sorted(events, key=lambda e: e.beat), beats


def test_loop_note_reads_its_slice_of_the_file_at_the_speed_of_the_file():
    program, events, beats = _file_events("loop", "sonicpi_loop_amen")
    info = nrt.kn.SAMPLE_CATALOG["sonicpi_loop_amen"]
    assert program.bpm == pytest.approx(info.bpm) and beats == info.beats
    assert len(events) == round(beats / nrt.FILE_SLICE_BEATS)
    name, args = _note_args(events[3], {events[3].sample: (5, 2)})
    assert name == "loop" and args["buf"] == 5 and args["rate"] == 1.0
    assert args["pos"] == pytest.approx(3 * nrt.FILE_SLICE_BEATS * 0.5)  # секунды: доля в ``_note_args`` — 0.5 с
    assert (args["atk"], args["rel"]) == nrt.kn.SAMPLE_EDGE_S


@pytest.mark.parametrize("role", sorted(nrt.kn.PACK_DRUM_FRAME))
def test_hits_of_a_file_follow_the_frame_of_its_role(role):
    name = next(n for r, n in nrt.style_files() if r == role and (role != "kick" or nrt.kn.KICK_SOUNDS[n].pack))
    program, events, beats = _file_events(role, name)
    hits, gap = nrt.kn.PACK_DRUM_FRAME[role]
    assert program.bpm == nrt.kn.LOUDNESS_FRAME_BPM and beats == nrt.FILE_BARS * 4.0
    assert [e.beat for e in events] == [bar * 4.0 + k * gap for bar in range(nrt.FILE_BARS) for k in range(hits)]
    assert {e.synth for e in events} == {"loop"}


def test_kick_of_the_default_pack_plays_its_own_symbol():
    _program, events, _beats = _file_events("kick", "hardtechno")
    kick = nrt.kn.KICK_SOUNDS["hardtechno"]
    assert [e.beat for e in events] == [float(k) for k in range(nrt.FILE_BARS * 4)]
    assert {(e.synth, e.sample) for e in events} == {(nrt.kn.PLAY_SYNTH, f"{kick.symbol}{kick.sample}")}


def test_loop_file_is_resolved_from_the_default_pack_like_renardo_does():
    argument = nrt.kn.SAMPLE_CATALOG["sonicpi_loop_amen"].loop_arg
    found = nrt.loop_file(Path("samples") / "0_foxdot_default", argument)
    assert found == Path("samples") / nrt.kn.SAMPLE_CATALOG["sonicpi_loop_amen"].path


def test_core_table_has_every_file_the_styles_play_except_the_club_kicks():
    """Новый файл в пуле стиля без замера — громкость наугад: ядро на таком падает, а строку для него даёт ``--files``."""
    table = {(role, name) for role, rows in nrt.kn.FILE_LOUDNESS_DB.items() for name in rows}
    club = {("kick", name) for name in nrt.kn.STYLES["club"].kick_pool}
    assert set(nrt.style_files()) - table == club
    assert not table - set(nrt.style_files()), "замер файла, который никто не играет"


def test_kick_from_an_incomplete_folder_is_refused(tmp_path):
    """Renardo берёт файл по остатку номера от числа файлов: в неполной папке играл бы другой удар."""
    folder = tmp_path / "samples" / "a" / "upper"
    folder.mkdir(parents=True)
    for number in range(3):
        (folder / f"{number:03d}_other.wav").write_bytes(b"")
    rig = nrt.Rig(tmp_path, tmp_path / "samples", tmp_path / "out", "sclang", "scsynth", 1.0)
    with pytest.raises(SystemExit, match="неполная"):
        nrt.file_level(rig, "kick", "hardtechno")


def test_unknown_name_in_files_mode_is_reported(tmp_path):
    rig = nrt.Rig(tmp_path, tmp_path, tmp_path, "sclang", "scsynth", 1.0)
    with pytest.raises(SystemExit, match="нет: no_such_file"):
        nrt.files(rig, ["no_such_file"])
