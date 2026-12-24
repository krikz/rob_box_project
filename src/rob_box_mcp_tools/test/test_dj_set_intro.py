"""Начало сета в образе диджея (#3609, слово Шифу 23.12): первый трек открывают одни аккорды и мелодия, поверх них робот
говорит речь образа, с первого такта после неё вступают бас и ударные.

Настоящие ``DjSetTool`` + ``SetSession`` + ``PlayerOwner`` + ``RenardoAdapter`` + ``compose``/``render`` на симуляторе
клока (``test_engine_session``); модель и интернет — из ``test_dj_set_image``, колонка — :class:`Talk`.
"""

from __future__ import annotations

import itertools
import logging
import threading
from dataclasses import replace
from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.engine import engine_tools, live_set, set_intro
from rob_box_mcp_tools.engine.engine_tools import DjSetTool, RequestMusicTool
from rob_box_mcp_tools.engine.gen import gen_session as gs
from rob_box_mcp_tools.engine.live_set import phrase_starts
from rob_box_mcp_tools.engine.search import ThemeHits
from rob_box_mcp_tools.engine.session import SetSession
from rob_box_mcp_tools.engine.set_intro import INTRO_CUT, SPEECH_S, SetIntro, Spoken, begin_intro, bridge_source
from rob_box_mcp_tools.engine.set_look import BEAT_AT_S
from rob_box_music import knowledge as kn
from rob_box_music.choice import DeterministicChooser
from rob_box_music.layers import LayerCut
from rob_box_music.model import BEATS_PER_BAR, sounding
from rob_box_music.source import synth_key

from .test_adr0158_pr8_gen_set import Kie, _fake_audio_track, _lib
from .test_backing_deck import _confirm
from .test_dj_set_image import PERSONA, SAID, SPEECH, THEME, Model, _image, _look, _names, _research
from .test_edit_music_4029 import _clock_wait, _events, _live_rig
from .test_engine_session import _started
from .test_live_single_track_6949 import FASTER, _edit, _program
from .test_set_edit_6949 import _next, _quiet_log, _recipe, _sounding

pytestmark = pytest.mark.unit

MOTIF = frozenset(kn.LAYERS["chords"].roles + kn.LAYERS["melody"].roles)
DRUMS = frozenset(kn.LAYERS["drums"].roles)
NO_MELODY = "Робот, убери мелодию"
ONLY_DRUMS = "Робот, оставь одни барабаны"


class Talk:
    """Колонка: реплика звучит ``seconds`` по часам сета; ``during`` — что за это время сделал человек."""

    def __init__(self, clock, seconds):
        self.said, self.until, self.during, self.hushed = [], None, None, False
        self._clock, self._seconds = clock, seconds

    def __call__(self, text):
        self.said.append(text)
        self.until = self._clock.beat + self._seconds * self._clock.bpm / 60
        return Spoken(self._talking, self._hush)

    def _talking(self):
        if self.during is not None:
            action, self.during = self.during, None
            action()
        return self._clock.beat < self.until

    def _hush(self):
        self.hushed = True


@pytest.fixture
def make(monkeypatch):
    """Рига сета: треки собираются в вызове, а начало с речью не запущено, а записано (``begun``) — его ведёт тест."""
    monkeypatch.setattr(live_set, "_start_thread", lambda fn: fn())
    monkeypatch.setitem(SetSession.__init__.__kwdefaults__, "submit", lambda fn: fn())

    def made(seconds=25.0, names=None, image=None):
        rig = _live_rig()
        seeds, confirm, rig.begun = itertools.count(4242), _confirm(rig), []
        monkeypatch.setattr(engine_tools, "begin_intro", lambda dj, look, result: rig.begun.append((look, result)))
        rig.dj = DjSetTool(None, rig.owner, melodies=lambda ids: {}, finder=lambda theme: ThemeHits(),
                           seed=lambda: next(seeds), confirm=confirm)
        rig.dj.research, rig.queries, _log = _research(Model(names or _names(), image or _image()))
        rig.dj.say = rig.talk = Talk(rig.clock, seconds)
        rig.dj.adapter = rig.dj.editor.adapter = rig.adapter
        rig.dj.editor._wait = _clock_wait(rig)
        rig.req = RequestMusicTool(None, rig.owner, rig.dj, melodies=lambda ids: {}, seed=lambda: 777, confirm=confirm,
                                   records=lambda ids: {}, words=lambda word: ThemeHits())
        return rig

    return made


def _start(rig, theme=THEME, persona=PERSONA, heard_text=SAID, style=None):
    """Сет заиграл: событие ``started`` его первого трека."""
    out = rig.dj.execute(action="start", theme=theme, persona=persona, heard_text=heard_text, style=style, tracks=4)
    assert out.success, out
    return _started(rig)[-1]


def _intro(rig, caplog):
    """Начало сета от первого такта до бита; исход — словами журнала."""
    look, result = rig.begun[-1]

    def pause(seconds):
        rig.clock.run_until(rig.clock.beat + seconds * rig.clock.bpm / 60)

    with caplog.at_level(logging.INFO, logger=set_intro.__name__):
        SetIntro(rig.dj, look, str(result["track_id"]), rig.dj._session, pause=pause).run()
    return caplog.messages[-1].split(": ", 1)[1]


def _whole(recipe):
    """Тот же рецепт без вырезки вступления."""
    return replace(recipe, cut=LayerCut(), opens=False)


def _heard_at(track, bar):
    """Роли, которые слышно на такте ``bar`` формы."""
    start = 0
    for i, section in enumerate(track.form.sections):
        if start <= bar < start + section.bars:
            return sounding(track, i)
        start += section.bars
    raise AssertionError(f"такт {bar} вне формы")


# ── мотив без бита ─────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize("style", sorted(kn.STYLES))
def test_the_first_track_is_the_motif_alone_and_its_beat_is_ready_for_the_end_of_the_speech(make, style):
    rig = make(names=_names(styles=[style]), image=_image(styles=[style]))
    first = _start(rig)
    recipe = _recipe(rig, first)
    opening, whole, bar = recipe.model(), _whole(recipe).model(), int(BEAT_AT_S * recipe.plan.bpm / 60 / BEATS_PER_BAR)
    assert recipe.plan.style == synth_key(style) and recipe.cut == INTRO_CUT
    assert {_heard_at(opening, n) for n in range(bar + 1)} == {MOTIF}
    assert "kick" in _heard_at(whole, bar)
    assert _sounding(rig, first) == _program(rig.req, first["track_id"], 0)


def test_only_the_first_track_waits_for_the_speech(make, caplog):
    rig = make()
    first = _start(rig)
    _intro(rig, caplog)
    second = _recipe(rig, _next(rig, first))
    assert (second.track_no, second.cut, second.opens) == (2, LayerCut(), False)
    assert _quiet_log(rig) and not _events(rig, "rejected")


# ── речь и бит ─────────────────────────────────────────────────────────────────────────────────────────────────────


def test_the_dj_speaks_over_the_motif_and_the_beat_comes_in_on_the_next_bar(make, caplog):
    rig = make()
    first = _start(rig)
    whole = _whole(_recipe(rig, first))
    assert _intro(rig, caplog) == f"речь {len(SPEECH.split())} слов, бит вошёл"
    assert rig.talk.said == [SPEECH] and not rig.talk.hushed
    assert 0 <= rig.clock.beat - rig.talk.until < 2 * BEATS_PER_BAR
    recipe = _recipe(rig, first)
    assert recipe.model() == whole.model() and not recipe.opens
    assert _sounding(rig, first) == _program(rig.req, first["track_id"], 0)
    assert len(_started(rig)) == 1 and _quiet_log(rig)  # тот же трек, без перезапуска


def test_a_long_speech_outlives_a_variation_and_the_beat_joins_the_one_that_plays(make, caplog):
    rig = make(seconds=40.0)
    first = _start(rig)
    assert _intro(rig, caplog).endswith("бит вошёл")
    starts = phrase_starts(first["start_beat"], first["form_beats"])
    assert starts[0] < rig.talk.until < starts[1]
    assert _sounding(rig, first) == _program(rig.req, first["track_id"], 1)
    rig.clock.run_until(starts[1] + 1)
    assert _sounding(rig, first) == _program(rig.req, first["track_id"], 2)
    assert _recipe(rig, first).cut == LayerCut() and _quiet_log(rig)


def test_an_endless_speech_does_not_keep_the_beat_away(make, caplog):
    rig = make(seconds=600.0)
    first = _start(rig)
    assert _intro(rig, caplog) == f"речь {len(SPEECH.split())} слов, не договорена, бит вошёл"
    waited = (rig.clock.beat - first["start_beat"]) * 60 / rig.clock.bpm
    assert SPEECH_S <= waited < SPEECH_S + 5 and _recipe(rig, first).cut == LayerCut()


def _broken(_text):
    raise RuntimeError("нет голоса")


@pytest.mark.parametrize("say, told", [
    (lambda _text: None, "речь не сказана"),
    (_broken, "речь не сказана (RuntimeError: нет голоса)"),
])
def test_without_a_voice_the_beat_comes_in_at_once(make, caplog, say, told):
    rig = make()
    rig.dj.say = say
    first = _start(rig)
    assert _intro(rig, caplog) == f"{told}, бит вошёл"
    assert rig.clock.beat - first["start_beat"] < 2 * BEATS_PER_BAR


def test_an_image_without_a_speech_starts_the_beat(make, caplog):
    rig = make(image=_image(speech=""))
    first = _start(rig)
    assert _intro(rig, caplog) == "речи нет, бит вошёл"
    assert rig.talk.said == [] and _recipe(rig, first).cut == LayerCut()


# ── человек вмешался, пока диджей говорит ──────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize("instead", [
    {"action": "stop"},
    {"action": "start", "theme": "ночная дискотека", "heard_text": "включи клубный сет", "style": "club", "tracks": 4},
])
def test_a_set_that_is_gone_takes_its_speech_away(make, caplog, instead):
    rig = make()
    first = _start(rig)
    rig.talk.during = lambda: rig.dj.execute(**instead)
    assert _intro(rig, caplog) == "речь оборвана, бит не вошёл (первый трек уже не играет)"
    assert rig.talk.hushed and _recipe(rig, first).cut == INTRO_CUT


@pytest.mark.parametrize("words, heard", [
    (NO_MELODY, lambda roles: roles - {"lead"}),  # убрал мелодию — бит вступает без неё
    (ONLY_DRUMS, lambda roles: roles & DRUMS),  # барабаны уже играют: возвращать нечего
])
def test_what_the_person_did_with_the_layers_stays_done(make, caplog, words, heard):
    rig = make()
    first = _start(rig)
    whole = _whole(_recipe(rig, first)).model()
    rig.talk.during = lambda: _edit(rig.req, words)
    assert _intro(rig, caplog).endswith("бит вошёл")
    recipe = _recipe(rig, first)
    assert recipe.cut.audible(whole.parts) == heard(frozenset(whole.parts))
    assert _sounding(rig, first) == _program(rig.req, first["track_id"], 0)


# ── когда речи начала нет ──────────────────────────────────────────────────────────────────────────────────────────


def test_a_continued_set_goes_on_with_the_beat(make, caplog):
    rig = make()
    first = _start(rig)
    _intro(rig, caplog)
    again = _start(rig, theme=None, persona=None, heard_text="продолжай сет")
    look, _result = rig.begun[-1]
    recipe = _recipe(rig, again)
    assert again["track_id"] != first["track_id"] and not look.intro
    assert recipe.cut == LayerCut() and recipe.plan.bpm == 132  # темп образа: он уже уточнён


def _thread_of(monkeypatch, look, result):
    """Имя потока, в котором ``begin_intro`` ведёт начало; не ведёт — ``None``."""
    names = []
    dj = SimpleNamespace(_session=object())
    monkeypatch.setattr(SetIntro, "run", lambda self: names.append(threading.current_thread()))
    begin_intro(dj, look, result)
    for thread in list(threading.enumerate()):
        if thread.name == "rbx-set-intro":
            thread.join(5.0)
    return names[0].name if names else None


@pytest.mark.parametrize("speaks, ok, thread", [
    (True, True, "rbx-set-intro"),
    (False, True, None),
    (True, False, None),
])
def test_the_intro_runs_in_its_own_thread_and_only_for_a_set_that_plays(monkeypatch, speaks, ok, thread):
    result = {"ok": ok, "track_id": "set1:01:A:0"}
    assert _thread_of(monkeypatch, _look(image=_image(), intro=speaks), result) == thread
    assert _thread_of(monkeypatch, None, result) is None


# ── мост сета из генерации ─────────────────────────────────────────────────────────────────────────────────────────


def test_the_bridge_of_a_generated_set_opens_the_same_way(make, monkeypatch, tmp_path, caplog):
    monkeypatch.setattr(gs, "audio_track", _fake_audio_track)
    monkeypatch.setitem(gs.GenSet.__init__.__kwdefaults__, "spawn", lambda fn: fn())
    rig, lib = make(), _lib(tmp_path)
    rig.dj.gen_sets = gs.GenSetMaker(Kie(), lambda: lib, DeterministicChooser())
    first = _start(rig)
    recipe = _recipe(rig, first)
    assert recipe.cut == INTRO_CUT and recipe.plan.bpm == 130  # темп имён: образ узнаётся рядом
    assert rig.owner.now_playing()["source"] == "generated"
    assert _edit(rig.req, FASTER).data["refused"] == "set"  # сет из записей: правке словами не поддаётся
    assert _intro(rig, caplog) == f"речь {len(SPEECH.split())} слов, бит вошёл"
    assert _recipe(rig, first).model() == _whole(recipe).model() and not _events(rig, "rejected")


def test_a_bridge_without_a_speech_is_the_whole_track(make):
    rig = make()
    for look in (None, _look(image=_image())):
        track_one, bpm = bridge_source(rig.dj, "космос", "gen1", 7, look)("breaks")
        track = track_one("A")
        assert track.bpm == bpm and DRUMS & _heard_at(track, int(BEAT_AT_S * bpm / 60 / BEATS_PER_BAR))
        assert rig.dj.editor.recipes.get(track.track_id) is None
