"""Звук хора и битбокса (#5542): сведение записей движка (``choir_mix``) и процесс заказа (``choir_render``).

Движок голосов и ffmpeg подставные, сигналы простые — тоны и щелчки: видно, где партия легла, какой она высоты и
громкости. В образе ``rob-box-ci`` нет scipy, там тесты пропускаются; гоняет их «G-Lint Code», шаг «scripts/music».
"""

from __future__ import annotations

import importlib.util
import json
import re
import subprocess
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from rob_box_mcp_tools.engine.gen import choir as gc
from rob_box_mcp_tools.engine.gen.beatbox import BeatPiece
from rob_box_mcp_tools.engine.gen.choir_lips import kept_vowels
from rob_box_music.arrange.beatbox import rap_loop
from rob_box_music.arrange.choir import NA, Beat, ChoirPlan, ChoirSong, Clip, Voice
from rob_box_music.material import SungPart, from_json, to_json
from rob_box_music.render.chimera import BEAT_LEAD_S, VOICE_LEAD_S

from .test_issue_5542_choir_notes import SCALE, VOWELS, WORDS, score_file, spoken

HAS_SCIPY = importlib.util.find_spec("scipy") is not None
if HAS_SCIPY:
    from scipy.io import wavfile

    from rob_box_mcp_tools.engine.gen import choir_mix as cm
    from rob_box_mcp_tools.engine.gen import choir_render as cr

pytestmark = [pytest.mark.unit, pytest.mark.skipif(not HAS_SCIPY, reason="нет scipy")]

BEAT_S = 0.5  # 120 ударов в минуту
SONG = ChoirSong(120.0, 4.0, 0, "major", ((60, 0.0, 8.0),))


def _tone(pitch, seconds, at=0.0, gain=0.5):
    """Тон с тишиной ``at`` секунд впереди."""
    axis = np.arange(int(seconds * cm.RATE)) / cm.RATE
    return np.concatenate([np.zeros(int(round(at * cm.RATE))), gain * np.sin(2 * np.pi * pitch * axis)])


def _voice(group="voices", at=0.0, body="female"):
    return Voice(group, Clip(body, ((60, 0.0, 0.5, NA),)), at, group, 0.0)


def _plan(*voices, beats=(), levels=(), bars=2, under=()):
    return ChoirPlan(SONG, bars, voices, beats, levels, under)


def _sung(job):
    """Запись движка: до первой доли тишина, затем полсекунды тона; у битбокса тишина короче."""
    return _tone(440, 0.5, VOICE_LEAD_S if job.kind == "notes" else BEAT_LEAD_S)


def _onset(sound):
    """Секунда, с которой звук слышен."""
    level = np.abs(sound).max(axis=1)
    return int(np.argmax(level > level.max() * 0.2)) / cm.RATE


def _power(sound, first_s, last_s):
    return float((sound[int(first_s * cm.RATE): int(last_s * cm.RATE)] ** 2).mean())


def _louder_db(sound, one, other):
    """На сколько дБ отрезок ``one`` громче отрезка ``other``."""
    return 10 * np.log10(_power(sound, *one) / _power(sound, *other))


# ── сведение ──

@pytest.mark.parametrize("group", ["voices", "lead", "bass", "amp"])
@pytest.mark.parametrize("at", [0.0, 3.0])
def test_a_part_sounds_on_its_beat(group, at):
    """Тишина записи до первой доли в счёт не идёт; ``NUDGE_S`` — насколько раньше доли начинается слог."""
    sound = cm.mix_choir(_plan(_voice(group, at)), _sung)
    assert _onset(sound) == pytest.approx(cm.START_S + at * BEAT_S + cm.NUDGE_S[group], abs=0.004)


def test_the_beatbox_bar_sounds_on_the_bar_line():
    sound = cm.mix_choir(_plan(beats=(Beat("kit", 1, "B . . .", 4),), levels=((0, 0.0, 0.0),)), _sung)
    assert _onset(sound) == pytest.approx(cm.START_S + 4 * BEAT_S, abs=0.004)


def test_the_pickup_opens_the_recording_and_everything_else_waits_for_the_first_bar():
    """Затакт в полторы доли: солист начинает запись, а битбокс, его громкость и конец песни сдвинуты на столько же."""
    beats = tuple(Beat("kit", bar, "B . . .", 4) for bar in (0, 1))
    levels = ((0, 0.0, 0.0), (1, -20.0, -20.0))
    plan = replace(_plan(_voice("lead", -1.5)), lead_in=1.5)
    assert _onset(cm.mix_choir(plan, _sung)) == pytest.approx(cm.START_S + cm.NUDGE_S["lead"], abs=0.004)
    assert cm.seconds_of(plan) == cm.seconds_of(_plan(_voice("lead"))) + 1.5 * BEAT_S

    beatbox = cm.mix_choir(replace(_plan(beats=beats, levels=levels), lead_in=1.5), _sung)
    first = cm.START_S + 1.5 * BEAT_S
    assert _onset(beatbox) == pytest.approx(first, abs=0.004)
    assert _louder_db(beatbox, (first, first + 0.4), (first + 2.0, first + 2.4)) == pytest.approx(20, abs=3)


@pytest.mark.parametrize("tint", [3.0, -4.0])
def test_the_other_singer_returns_to_the_pitch_and_the_length_of_the_song(tint):
    """Движок поёт на ``tint`` полутонов выше и во столько же раз быстрее; в песне — та же нота той же длины."""
    size = 2 ** (tint / 12)
    sound = cm.untint(_tone(440 * size, 1.0 / size), tint)
    spectrum = np.abs(np.fft.rfft(sound[: cm.RATE]))
    assert np.argmax(spectrum) == pytest.approx(440, abs=1)
    heard = np.flatnonzero(np.abs(sound) > 0.05)
    assert (heard[-1] - heard[0]) / cm.RATE == pytest.approx(1.0, abs=0.01)


def test_how_loud_the_engine_recorded_a_part_does_not_matter():
    """Тела движка поют с разной силой: громкость партии — из плана, а не из записи."""
    plan = _plan(_voice(), _voice("lead", 2.0, body="male"))
    quiet_man = cm.mix_choir(plan, lambda job: _sung(job) * (0.01 if job.args == ("male",) else 1.0))
    assert np.allclose(quiet_man, cm.mix_choir(plan, _sung), atol=1e-6)


def test_the_track_is_whole_stereo_without_clipping_and_fades_out():
    plan = _plan(*(_voice(group) for group in ("voices", "lead", "bass", "amp_left", "amp_right")))
    sound = cm.mix_choir(plan, lambda job: _tone(440, 20.0))  # партии тянутся и после конца песни
    assert sound.shape == (int(cm.seconds_of(plan) * cm.RATE), 2) and np.isfinite(sound).all()
    assert np.abs(sound).max() == pytest.approx(cm.PEAK) and np.abs(sound[-100:]).max() < 1e-4


@pytest.mark.parametrize("group, louder, quieter", [("amp_left", 0, 1), ("amp_right", 1, 0)])
def test_two_guitars_stand_on_their_sides(group, louder, quieter):
    """Сторона слышна в прямом звуке: зал отвечает через 29 мс и уже с обеих сторон."""
    sound = cm.mix_choir(_plan(_voice(group)), _sung)
    first = int(_onset(sound) * cm.RATE)
    power = (sound[first: first + cm.RATE // 40] ** 2).mean(axis=0)
    assert power[louder] > 3 * power[quieter]


def test_the_beatbox_steps_down_where_the_section_is_quiet():
    beats = tuple(Beat("kit", bar, "B . . .", 4) for bar in (0, 1))
    sound = cm.mix_choir(_plan(beats=beats, levels=((0, 0.0, 0.0), (1, -20.0, -20.0))), _sung)
    loud, quiet = (_power(sound, cm.START_S + bar * 2.0, cm.START_S + bar * 2.0 + 0.4) for bar in (0, 1))
    assert 10 * np.log10(loud / quiet) == pytest.approx(20, abs=3)


def test_the_choir_without_a_beatbox_stands_in_a_hall():
    """Классика поётся в зале: через секунду после ноты он ещё звучит, комната — уже нет."""
    silent_hats = (Beat("hats", 0, ". . . .", 4),)
    hall = cm.mix_choir(_plan(_voice()), _sung)
    room = cm.mix_choir(_plan(_voice(), beats=silent_hats, levels=((0, 0.0, 0.0),)),
                        lambda job: _sung(job) * (job.kind == "notes"))
    after = cm.START_S + 0.5 + 1.0
    assert _power(hall, after, after + 0.5) > 100 * _power(room, after, after + 0.5)


def test_under_the_words_the_choir_is_quieter_and_between_them_it_is_not():
    """Пока поёт солист, хор тише; в паузе и после последнего такта — в полный голос. Низ не тише никогда: слов там
    нет, а песню он держит."""
    desk = cm.Desk(4.0)
    for bus, tone in {"lead": _tone(440, 1.0), "voices": _tone(2000, 4.0), "bass": _tone(60, 4.0)}.items():
        desk.add(bus, tone, 0.0, 0.0, 0.1)
    desk.add("lead", _tone(440, 1.0), 3.0, 0.0, 0.1)
    desk.under_lead({"voices": 12.0, "bass": 12.0, "hats": 12.0}, until_s=3.0)
    sings, silent, after = (0.2, 0.8), (1.5, 2.5), (3.2, 3.8)
    for lane in desk.buses["voices"]:
        assert _louder_db(lane, silent, sings) == pytest.approx(12, abs=0.3)
        assert _louder_db(lane, silent, after) == pytest.approx(0, abs=0.1)
    assert _louder_db(desk.buses["bass"][0], silent, sings) == pytest.approx(0, abs=0.6)


def test_the_last_chord_is_sung_by_everyone_in_full_voice():
    """Слова кончаются с последним тактом: под последней нотой солиста хор уже не тише."""
    parts = [_voice(group, at, body) for group, body in (("voices", "female"), ("lead", "male")) for at in (0.0, 4.0)]
    levels = []
    for under in ((), (("voices", 12.0),)):
        sound = cm.mix_choir(_plan(*parts, bars=1, under=under),
                             lambda job: _tone(2000 if job.args == ("female",) else 300, 0.5, VOICE_LEAD_S))
        choir = cm.band_pass(sound, 1700, 2300)
        first, last = ((cm.START_S + at_s + 0.1, cm.START_S + at_s + 0.4) for at_s in (0.0, 2.0))
        levels.append(_louder_db(choir, last, first))
    assert levels[1] - levels[0] == pytest.approx(12, abs=2)


# ── процесс заказа ──

class Studio:
    """Подставной ``subprocess`` модуля: движок пишет записи, ffmpeg — то, что ему прислали."""

    DEVNULL, SubprocessError = subprocess.DEVNULL, subprocess.SubprocessError

    def __init__(self, rate=48000, fault="", read=spoken):
        self.rate, self.fault, self.sung, self.encoded, self.words, self.read = rate, fault, [], None, [], read

    def run(self, command, cwd=None, input=None, **_options):  # noqa: A002 — имя параметра subprocess.run
        heard = b""
        if command[1] == "syllables":
            heard = json.dumps(self.read(command[2])).encode()
        elif command[0] == "ffmpeg":
            self.encoded = np.frombuffer(input, "<f4").reshape(-1, 2)
            Path(command[-1]).write_bytes(b"ID3")
        elif not self.fault:
            self._sing(command, Path(cwd))
        return SimpleNamespace(returncode=int(bool(self.fault)), stdout=heard, stderr=self.fault.encode())

    def _sing(self, command, folder):
        assert command[-1] == cr.FAST, "полный рендер на Sound Pi вчетверо дольше"
        kind = command[2]
        key = command[4] if kind == "notes" else command[3]
        if kind == "notes":
            spec = json.loads((folder / command[3]).read_text(encoding="utf-8"))
            assert spec["notes"]
            self.words.append("".join(syllable["text"] for syllable in spec["syllables"]))
        out = folder / (f"{key}.wav" if kind == "notes" else f"{key}/pattern.wav")
        out.parent.mkdir(exist_ok=True)
        wavfile.write(out, self.rate, _tone(220, 1.0, VOICE_LEAD_S).astype(np.float32))
        self.sung.append(key)


@pytest.fixture
def studio(monkeypatch):
    def made(**options):
        ready = Studio(**options)
        monkeypatch.setattr(cr, "subprocess", ready)
        return ready
    return made


def test_a_ringtone_order_is_sung_mixed_and_encoded(studio, tmp_path):
    engine, out = studio(), tmp_path / "choir.mp3"
    answer = cr.render_order({"title": "Scale", "record": SCALE, "out": str(out)}, engine="chimera")
    assert answer["ok"] and out.read_bytes() == b"ID3" and answer["bpm"] == 120
    assert len(engine.sung) == len(set(engine.sung)) == answer["jobs"] <= answer["voices"] + 2 * answer["bars"]
    assert len(engine.encoded) / cm.RATE == pytest.approx(answer["seconds"], abs=0.06) and engine.encoded.any()
    assert set(answer["spent"]) == {"plan", "sing", "mix", "encode"}
    lips = kept_vowels(str(out))  # губы под пение - окно на 40 мс, от первой доли
    assert len(lips) == pytest.approx(answer["seconds"] * 25, abs=2) and lips.index("1") in (8, 9)


def test_a_score_order_is_sung_in_its_own_meter(studio, tmp_path):
    studio()
    answer = cr.render_order({"title": "Waltz", "score": score_file(tmp_path), "out": str(tmp_path / "choir.mp3")},
                             engine="chimera")
    bar_s = 3 * 60.0 / answer["bpm"]
    assert answer["seconds"] == pytest.approx(cm.START_S + (answer["bars"] + 1) * bar_s + cm.TAIL_S, abs=0.06)
    assert answer["words"] is False


def _english(line):
    """Ответ движка на английские слова: слог — буквы до гласной вместе с ней, хвост слова — у последнего."""
    return [{"text": part, "onset": [], "nucleus": {"ipa": "a", "stress": 1}, "coda": [], "wordEnd": part is parts[-1],
             "phraseEnd": False}
            for parts in (re.findall(r"[^aeiouy]*[aeiouy](?:[^aeiouy]+$)?", word) for word in line.split())
            for part in parts]


def test_the_words_under_the_notes_are_sung(studio, tmp_path):
    """«Спой хором тихую ночь»: слова — под нотами партитуры, по слогу на ноту, а читает их движок — целым словом."""
    path = Path(score_file(tmp_path))
    score = from_json(path.read_text(encoding="utf-8"))
    text = "Si- lent night, ho- ly night! All is calm, all is bright.".split()
    verse = tuple((note, part.rstrip("-"), not part.endswith("-")) for note, part in enumerate(text))
    path.write_text(to_json(replace(score, sung=(SungPart("part:0", "Soprano", score.melody, verses=(verse,)),))),
                    encoding="utf-8")
    engine = studio(read=_english)
    answer = cr.render_order({"title": "Silent Night", "score": str(path), "out": str(tmp_path / "choir.mp3")},
                             engine="chimera")
    assert answer["words"] and any("silentnightholynight" in sung for sung in engine.words), engine.words


# ── битбокс ──

def _band(sound, low, high):
    """Громкость полосы, дБ."""
    spectrum = np.abs(np.fft.rfft(sound)) ** 2
    freqs = np.fft.rfftfreq(len(sound), 1 / cm.RATE)
    return 10 * np.log10(spectrum[(freqs >= low) & (freqs < high)].sum() + 1e-12)


def test_every_hit_gets_its_own_lows_and_highs():
    """Бочке прибавлен низ, малому убран: внутри одного такта, по шагам рисунка."""
    bar_s = 2.0
    record = np.random.default_rng(1).standard_normal(int((BEAT_LEAD_S + bar_s) * cm.RATE)) * 0.1
    beat = Beat("kit", 0, "B> . Pf> .", 4, ((12.0, 6.0), (12.0, 6.0), (-9.0, 0.0), (-9.0, 0.0)))
    done = cm.hit_by_hit(record, beat, bar_s)
    kick, snare = (tuple(int((BEAT_LEAD_S + at + edge) * cm.RATE) for edge in (0.05, 0.85)) for at in (0, 1))
    for (first, last), low_db, high_db in ((kick, 12.0, 6.0), (snare, -9.0, 0.0)):
        was, now = record[first:last], done[first:last]
        assert _band(now, 30, 90) - _band(was, 30, 90) == pytest.approx(low_db, abs=1.5)
        assert _band(now, 1000, 8000) - _band(was, 1000, 8000) == pytest.approx(high_db, abs=0.3)


def test_the_choir_keeps_the_beatbox_it_had():
    """Раскладку хора хозяин слушал и принял: без ``gains`` такт звучит, как спел движок, с подъёмом низа бочки."""
    plain, asked = (_plan(beats=(Beat("kit", 0, "B . . .", 4, gains),), levels=((0, 0.0, 0.0),))
                    for gains in ((), ((0.0, 0.0),) * 4))
    lows = [_band(cm.mix_choir(plan, _sung).mean(axis=1), 30, 100) for plan in (plain, asked)]
    assert lows[0] > lows[1]


@pytest.mark.parametrize("first", [0, 3, 4, 11])
def test_the_ring_loses_nothing(first):
    sound = np.arange(1.0, 24.0)
    ring = cm.ring(sound, first, 4)
    assert len(ring) == 4 and ring.sum() == sound.sum()
    assert ring[0] == sound[first % 4::4].sum()  # начало круга — отсчёт ``first`` и все через круг от него


def test_the_loop_is_whole_bars_and_its_end_leads_into_its_beginning():
    """Хвост последнего удара звучит в начале петли: на стыке повтора нет ни тишины, ни щелчка."""
    beats = tuple(Beat("kit", bar, "B . . B", 4, ((0.0, 0.0),) * 4) for bar in (0, 1))
    plan = _plan(beats=beats, levels=((0, 0.0, 0.0),))
    sound = cm.mix_loop(plan, lambda job: _tone(440, 2.6, BEAT_LEAD_S))  # такт звучит две секунды, запись — дольше
    assert len(sound) == 2 * 4 * BEAT_S * cm.RATE
    mono = sound.mean(axis=1)
    edge = np.abs(np.diff(np.concatenate([mono[-400:], mono[:400]])))
    assert edge[399] <= edge.max() and edge.max() < 0.12
    assert _louder_db(sound, (0.0, 0.1), (3.9, 4.0)) == pytest.approx(0, abs=6)


def test_a_beatbox_order_is_sung_without_notes(studio, tmp_path):
    engine, out = studio(), tmp_path / "beat.mp3"
    answer = cr.render_order(BeatPiece("fast", 7, 25.0).order(out), engine="chimera")
    assert answer["ok"] and answer["bpm"] == 170 and out.read_bytes() == b"ID3"
    assert answer["jobs"] == len(engine.sung) <= 30 and 15 < answer["seconds"] < 35
    assert not list(tmp_path.glob("*.wav"))


def test_the_rap_loop_comes_with_a_deck_file_of_whole_bars(studio, tmp_path):
    """mp3 прибавляет к краям доли секунды, и повтор хромал бы: деке — свой wav, такты в нём ровно."""
    studio()
    order = BeatPiece("groove", 1, loop=True).order(tmp_path / "loop.mp3")
    answer = cr.render_order(order, engine="chimera")
    rate, deck = wavfile.read(order["wav"])
    plan = rap_loop("groove", 1)
    assert (rate, deck.shape[1]) == (16000, 2) and answer["bars"] == plan.bars
    assert len(deck) / rate == pytest.approx(plan.bars * 4 * 60 / plan.song.bpm, abs=1e-3)
    assert np.abs(deck).max() > 10000


def test_unknown_style_fails_by_name(studio, tmp_path):
    studio()
    with pytest.raises(cr.ChoirFailed, match="польку"):
        cr.render_order({"title": "x", "out": str(tmp_path / "x.mp3"), "beatbox": {"style": "польку"}}, engine="c")


def _vowels(part):
    """Куплет или припев, каким он уходит движку: слог — гласная."""
    return "".join(letter for line in WORDS[part] for letter in line.lower() if letter in VOWELS)


def test_a_new_song_is_sung_with_the_words_of_the_order(studio, tmp_path):
    """«Сочини и спой хором»: слова — из заказа, слоги и ударения — у движка, ноты код придумывает из зерна."""
    engine, out = studio(), tmp_path / "choir.mp3"
    answer = cr.render_order({"title": WORDS["title"], "words": WORDS, "seed": 4, "out": str(out)}, engine="chimera")
    assert answer["ok"] and out.read_bytes() == b"ID3" and len(engine.sung) == answer["jobs"]
    for part in ("verse", "chorus", "second"):
        assert _vowels(part) in engine.words, part


def test_the_seed_of_the_order_makes_the_melody(studio):
    """То же зерно — та же песня слово в слово, другое — другая мелодия на те же слова."""
    studio()
    first, again, other = (cr.order_plan({"words": WORDS, "seed": seed}, "chimera") for seed in (4, 4, 5))
    assert first == again != other
    assert first.under_lead, "под словами остальные тише"


def test_the_same_words_are_sung_on_a_known_melody_for_the_asked_time(studio, tmp_path):
    """«… под вальс на сто секунд»: слова песни целы, размер и ноты — чужие, длина — из заказа."""
    engine = studio()
    order = {"title": WORDS["title"], "words": WORDS, "seed": 4, "seconds": 100.0,
             "under": {"title": "Waltz", "score": score_file(tmp_path)}, "out": str(tmp_path / "choir.mp3")}
    answer = cr.render_order(order, engine="chimera")
    assert answer["ok"] and answer["seconds"] == pytest.approx(100.0, abs=3.0)
    assert cr.order_plan(order, "chimera").song.per_bar == 3.0
    for part in ("verse", "chorus", "second"):
        assert _vowels(part) in engine.words, part


@pytest.mark.parametrize("options, order, error", [
    ({"fault": "нет тела child"}, {"record": SCALE}, "движок не спел"),
    ({"fault": "нет ударений"}, {"words": WORDS}, "движок не разобрал строку: нет ударений"),
    ({"rate": 44100}, {"record": SCALE}, "44100 Гц вместо 48000"),
    ({}, {}, "нет ни рингтона, ни партитуры"),
    ({}, {"score": "/нет/такой.json"}, "FileNotFoundError"),
])
def test_what_went_wrong_is_the_last_line_of_the_answer(studio, tmp_path, capsys, monkeypatch, options, order, error):
    """``ChoirMaker`` читает последнюю строку stdout: причина доезжает до журнала робота, процесс выходит с кодом 1."""
    studio(**options)
    monkeypatch.setattr(cr.os, "nice", lambda _step: 0, raising=False)
    monkeypatch.setattr(cr, "ChimeraHost", lambda: SimpleNamespace(binary_path=lambda: "chimera"))
    request = tmp_path / "order.json"
    request.write_text(json.dumps({"title": "x", "out": str(tmp_path / "choir.mp3"), **order}), encoding="utf-8")
    assert cr.main([str(request)]) == 1
    answer = gc.render_answer(capsys.readouterr().out.encode(), b"")
    assert answer["ok"] is False and error in answer["error"]


def test_the_module_the_maker_starts_runs_as_a_process(tmp_path):
    """Настоящий дочерний процесс: модуль поднимается сам, без ноды, и отвечает строкой JSON."""
    request = tmp_path / "order.json"
    request.write_text(json.dumps({"title": "x", "out": str(tmp_path / "choir.mp3")}), encoding="utf-8")
    done = subprocess.run([sys.executable, "-m", gc.RENDER_MODULE, str(request)], capture_output=True, timeout=60,
                          check=False)
    assert done.returncode == 1, done.stderr.decode("utf-8", "replace")
    assert "нет ни рингтона, ни партитуры" in gc.render_answer(done.stdout, done.stderr)["error"]
