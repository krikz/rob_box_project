"""#3845: темп и тональность, названные человеком, решают звук сета — на всех его путях.

Было: «сыграй сет 130 BPM» становился сетом на тему «130 bpm», а темп и тональность из промта диджею робот вслух
объявлял неиспользованными. Слова разбирает ядро (``rob_box_music.sound_ask``), здесь — как названный звук доходит до
треков: кэш отдаёт только подходящие, генератор и кавер получают его в заказе, синтезатор в нём играет, а «продолжай
сет» его помнит. Как из длинного промта выделяется просьба — ``test_issue_3845_dj_long_prompt.py``.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.engine import engine_tools
from rob_box_mcp_tools.engine.engine_tools import GenerateMusicTool, restyle_set, set_style
from rob_box_mcp_tools.engine.gen import gen_session as gs
from rob_box_mcp_tools.engine.gen.cover import cover_job, melody_notes
from rob_box_mcp_tools.engine.gen.instrumental import instrumental_job
from rob_box_mcp_tools.engine.set_look import asked_set, asked_sound, look_plan, refinable, same_look, sound_look
from rob_box_mcp_tools.engine.theme_grounding import heard_theme, order_theme
from rob_box_music import knowledge as kn
from rob_box_music.set_image import IMAGE_TOOL, NAMES_TOOL
from rob_box_music.sound_ask import SoundAsk
from rob_box_music.source import CoverWork, SourceAsk

from .test_adr0158_pr8_gen_set import Kie, _dj, _fake_audio_track, _lib
from .test_dj_set_image import PERSONA, SAID, THEME, Model, _image, _names, _research, _tool
from .test_engine_request_music import _tools
from .test_engine_session import _rig
from .test_issue_4973_instrumental_drops_lyrics import _instrumental_request

pytestmark = pytest.mark.unit

C_MAJOR, E_PHRYGIAN, A_MINOR = (0, "major"), (4, "phrygian"), (9, "minor")
#: Промт диджею: просьба — первый абзац, звук — ниже.
PROMPT = f"""{SAID}

# SOUND
Прогрессив-транс, 80s analog horror. BPM: 83/4 = ~124.5 BPM, тональность C Major / E Phrygian.
bass_line:d=4,o=3,b=124:c,e,g,a
"""


@pytest.fixture(autouse=True)
def _gen_in_place(monkeypatch):
    """Заказы сета — в вызове, дорожки — без ffmpeg."""
    monkeypatch.setattr("rob_box_mcp_tools.engine.gen.gen_session.audio_track", _fake_audio_track)
    monkeypatch.setitem(gs.GenSet.__init__.__kwdefaults__, "spawn", lambda fn: fn())


def _cached(lib, style, *sounds):
    """Готовые треки стиля ``style``: у каждого в тегах заказа — свой звук."""
    for no, sound in enumerate(sounds):
        lib.save_track(b"MP3:150.0", prompt=f"{kn.GEN_STYLES[style].tags}, {sound}", title=f"{style} {sound}", theme="",
                       is_instrumental=True, kind="instrumental", style_key=style, genre=style, task_id=f"OLD{no}",
                       variant=0, duration_ms=150000)


def _start(dj, heard, **slots):
    out = dj.execute(action="start", heard_text=heard, **slots)
    assert out.success, out.error
    return out.data


# ── слова о звуке — не тема ────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize("heard, theme", [
    ("сыграй сет 130 BPM", ""),
    ("сыграй клубный сет в темпе сто тридцать ударов в минуту", ""),
    ("сет про космос 125 bpm в ля миноре", "космос"),
    ("включи сет в тональности ля минор", ""),
])
def test_tempo_and_key_are_not_the_theme(heard, theme):
    assert heard_theme(heard) == theme


def test_the_order_theme_goes_without_the_sound():
    assert order_theme("космос, 125 BPM", "сделай что-нибудь") == "космос"
    assert order_theme("130 BPM", "сделай что-нибудь") == ""


def test_the_theme_from_the_model_goes_without_the_sound():
    dj, _req = _tools(_rig())
    assert _start(dj, "сет про космос 125 bpm в ля миноре", theme="космос 125 bpm")["theme"] == "космос"


# ── сет из генерации ───────────────────────────────────────────────────────────────────────────────────────────────


def test_the_set_takes_ready_tracks_in_the_named_tempo_and_orders_the_rest_in_it(tmp_path):
    kie, lib = Kie(), _lib(tmp_path)
    _cached(lib, "club", "130 BPM", "131 BPM, A minor", "warm pads", "90 BPM")
    data = _start(_dj(lib, kie), "сыграй клубный сет 130 BPM на 3 трека")
    assert (data["theme"], data["style"], data["bpm"]) == ("", "club", 130)
    assert sorted(route.split(":")[0] for route in data["routes"]) == ["cache", "cache", "generate"]
    assert kie.jobs and all(job.style_tags == f"{kn.GEN_STYLES['club'].tags}, 130 BPM" for job in kie.jobs)


def test_a_continued_set_keeps_the_sound_until_another_is_named(tmp_path):
    kie, lib = Kie(), _lib(tmp_path)
    _cached(lib, "club", "130 BPM", "131 BPM", "129 BPM")
    dj = _dj(lib, kie)
    _start(dj, "сыграй клубный сет 130 BPM на 3 трека")
    assert _start(dj, "продолжай сет")["bpm"] == 130 and not kie.jobs
    data = _start(dj, "продолжай сет, только 140 BPM")
    assert (data["style"], data["bpm"]) == ("rave", 140)
    assert kie.jobs and all(job.style_tags.endswith(", 140 BPM") for job in kie.jobs)


def test_a_change_of_mood_lets_the_tempo_go_and_keeps_the_key(tmp_path):
    lib = _lib(tmp_path)
    _cached(lib, "club", "130 BPM, A minor", "131 BPM, A minor")
    dj = _dj(lib, Kie())
    _start(dj, "сыграй клубный сет 130 BPM в ля миноре на 2 трека")
    data = restyle_set(dj, "lofi")
    low, high = kn.STYLES["lofi"].bpm
    assert data["ok"] and data["style"] == "lofi" and data["bpm"] < 130 and low - 20 <= data["bpm"] <= high
    assert asked_sound(dj._last_look) == SoundAsk(keys=(A_MINOR,))  # noqa: SLF001


@pytest.mark.parametrize("heard, theme, style, sound", [
    ("сыграй сет 174 BPM", "", "dnb", "174 BPM"),
    ("сет про космос 125 bpm в ля миноре", "космос", "club", "125 BPM, A minor"),
])
def test_a_tempo_without_a_style_picks_the_style_that_plays_in_it(tmp_path, heard, theme, style, sound):
    kie = Kie()
    data = _start(_dj(_lib(tmp_path), kie), heard, tracks=2)
    assert (data["theme"], data["style"]) == (theme, style)
    assert kie.jobs and all(job.style_tags.startswith(f"{kn.GEN_STYLES[style].tags}, {sound}") for job in kie.jobs)


def test_the_style_named_by_the_person_or_by_the_theme_stays():
    look = sound_look(SoundAsk(125), "")
    assert set_style("auto", "", "сет дип-хаус", look) == "club"
    assert set_style("rock", "", None, look) == "rock"
    assert set_style("auto", "киберпанк", None, sound_look(SoundAsk(110), "киберпанк")) == "synthwave"
    assert set_style("auto", "киберпанк", None, sound_look(SoundAsk(174), "киберпанк")) == "dnb"


# ── образ диджея и промт ───────────────────────────────────────────────────────────────────────────────────────────


def test_the_sound_of_the_prompt_is_more_important_than_the_sound_of_the_dj(tmp_path):
    kie = Kie()
    data = _start(_tool(kie, _lib(tmp_path)), PROMPT, theme=THEME, persona=PERSONA, tracks=2)
    assert (data["theme"], data["bpm"]) == ("Paul Oakenfold — Swordfish", 125)
    assert kie.jobs and all("125 BPM, C major, big beat, acid bassline" in job.style_tags for job in kie.jobs)
    assert "132 BPM" not in " ".join(job.style_tags for job in kie.jobs)
    assert data["source_note"].endswith("Из промта беру темп 125 и тональность до мажор; ноты и MIDI не использую.")


def test_the_model_making_the_image_reads_the_description_of_the_prompt():
    model, dj = Model(_names(), _image()), _tool()
    dj.research = _research(model)[0]
    _start(dj, PROMPT, theme=THEME, persona=PERSONA)
    for question in (*model.questions(NAMES_TOOL), *model.questions(IMAGE_TOOL)):
        assert "80s analog horror" in question and "d=4,o=3" not in question


def test_a_set_without_a_dj_has_only_the_named_sound():
    slots, look = asked_set(_tool(), "космос", None, "сет про космос 125 BPM")
    assert slots.theme == "космос" and not look.named and asked_sound(look) == SoundAsk(125)
    assert refinable(look)  # мелодии темы выбирает модель, как в сете без образа
    assert asked_set(_tool(), "космос", None, "сет про космос")[1] is None and asked_sound(None) == SoundAsk()


def test_the_next_set_joins_the_new_sound_to_the_old():
    last = SimpleNamespace(_last_look=sound_look(SoundAsk(130, (A_MINOR,)), ""))
    assert same_look(last, SoundAsk(140)).ask == SoundAsk(140, (A_MINOR,))
    assert same_look(last, SoundAsk(keys=(C_MAJOR,))).ask == SoundAsk(130, (C_MAJOR,))
    assert same_look(last, tempo=False).ask == SoundAsk(None, (A_MINOR,))
    last._last_look = sound_look(SoundAsk(130), "")
    assert same_look(last, tempo=False) is None


# ── синтезатор ─────────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize("heard, style, bpm, key", [
    ("сыграй сет 130 BPM в ля миноре", "club", 130, A_MINOR),
    ("сыграй сет 90 BPM", "lofi", 90, None),
    ("сыграй сет в до мажоре", "club", None, C_MAJOR),
])
def test_the_synth_plays_in_the_named_tempo_and_key(monkeypatch, heard, style, bpm, key):
    plans = []
    monkeypatch.setattr(engine_tools, "look_plan", lambda *args: plans.append(look_plan(*args)) or plans[-1])
    dj, _req = _tools(_rig())
    data, (plan,) = _start(dj, heard), plans
    assert (data["style"], data["bpm"]) == (style, bpm or plan.bpm) and "source_note" not in data
    roots = {track.root_shift for track in plan.tracks}
    if key:  # названная тональность — у всех треков сета, без хода по квинтам
        assert (plan.profile.root, plan.profile.mode) == key and roots == {0}
    else:
        assert len(roots) > 1


def test_a_tempo_the_engine_cannot_play_is_said():
    dj, _req = _tools(_rig())
    data = _start(dj, "сыграй сет 200 BPM")
    low, high = kn.STYLES["club"].bpm
    assert data["source_note"] == "Темп 200 не умею — от 60 до 180." and low - 10 <= data["bpm"] <= high
    assert dj._last_look is None  # noqa: SLF001


# ── кавер и одиночный трек ─────────────────────────────────────────────────────────────────────────────────────────


def _melody(mode="minor", root=9, bpm=120.0):
    """Трек с мелодией ля — до — ми по доле в тональности ``root mode``."""
    pitches = [SimpleNamespace(beat=beat, dur_beats=1.0, midi=midi) for beat, midi in ((4.0, 69), (5.0, 72), (6.0, 76))]
    return SimpleNamespace(parts={"lead": SimpleNamespace(pitches=pitches)}, hook=None, bpm=bpm,
                           key=SimpleNamespace(root=root, mode=mode))


@pytest.mark.parametrize("sound, notes", [
    (SoundAsk(), [(0.0, 0.5, 69), (0.5, 0.5, 72), (1.0, 0.5, 76)]),
    (SoundAsk(60), [(0.0, 1.0, 69), (1.0, 1.0, 72), (2.0, 1.0, 76)]),
    (SoundAsk(keys=(C_MAJOR,)), [(0.0, 0.5, 69), (0.5, 0.5, 72), (1.0, 0.5, 76)]),  # те же ноты, что у ля минора
    (SoundAsk(keys=((4, "minor"),)), [(0.0, 0.5, 64), (0.5, 0.5, 67), (1.0, 0.5, 71)]),  # ближе вниз
    (SoundAsk(keys=((1, "minor"),)), [(0.0, 0.5, 73), (0.5, 0.5, 76), (1.0, 0.5, 80)]),  # ближе вверх
])
def test_the_melody_of_a_cover_is_rewritten_in_the_named_sound(sound, notes):
    assert melody_notes(_melody(), sound) == notes


def test_the_orders_of_a_cover_and_of_a_single_track_carry_the_sound():
    work, sound = CoverWork("X", "x"), SoundAsk(130, (E_PHRYGIAN,))
    plain, asked = (cover_job(work, SourceAsk(genre="club", sound=named), "/x.wav") for named in (SoundAsk(), sound))
    assert asked.style_tags == f"{plain.style_tags}, 130 BPM, E phrygian"
    single = instrumental_job("club", "V6", "река", sound=sound.tags)
    assert single.style_tags == f"{kn.GEN_STYLES['club'].tags}, 130 BPM, E phrygian, река"


def test_a_single_track_is_ordered_in_the_named_tempo(tmp_path):
    req, maker, _played = _instrumental_request(tmp_path)
    sounds, launch = [], maker.launch
    maker.launch = lambda *args, sound="", **kwargs: sounds.append(sound) or launch(*args, **kwargs)
    result = GenerateMusicTool(None, req).execute(kind="instrumental", theme="полёт", heard_text="сочини трек 130 BPM")
    assert result.success, result.error
    assert sounds == ["130 BPM"]
