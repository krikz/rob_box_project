"""Живой синт-сет правят словами (rob_box_project#6949): «добавь баса», «ускорь», «помрачнее» под сетом меняют играющий
трек на такте, как у одиночного заказа (``test_live_single_track_6949``), — до этого робот отвечал «сет так не
меняется». Что человек поправил, держится и дальше: в вариациях, в следующем треке (он уже собран — собирается
заново), после поправки плана от LLM; темп трека — темп сета.

Настоящие ``DjSetTool`` + ``EditMusicTool`` + ``SetSession`` + ``PlayerOwner`` + ``RenardoAdapter`` +
``compose``/``render`` на симуляторе клока (``test_engine_session``).
"""

import itertools
from dataclasses import replace

import pytest

from rob_box_mcp_tools.engine import live_set
from rob_box_mcp_tools.engine.engine_tools import DjSetTool, RequestMusicTool
from rob_box_mcp_tools.engine.live_set import phrase_starts
from rob_box_mcp_tools.engine.recipe import LiveRecipe
from rob_box_mcp_tools.engine.search import ThemeHits
from rob_box_mcp_tools.engine.session import NEARLY_LEAD_BEATS, SetSession
from rob_box_music import knowledge as kn
from rob_box_music import reasoner as rz
from rob_box_music.render.renardo import render

from .test_backing_deck import _confirm
from .test_edit_music_4029 import _clock_wait, _events, _live_rig
from .test_engine_session import BLEND, _started
from .test_live_single_track_6949 import FASTER, MORE_BASS, _edit, _program, _statements

pytestmark = pytest.mark.unit

DARKER = "Робот, сделай атмосферу помрачнее"
SOFTER = "Робот, сделай музыку помягче"


class Reasoner:
    """LLM поправляет план сета тогда, когда скажет тест: ``answer(rz.Refinement(...))``."""

    enabled = False  # раскраску реплик у неё не просят

    def request(self, _set_id, _theme, plan, on_ok):
        self.plan, self.answer = plan, on_ok
        return "started"


@pytest.fixture(autouse=True)
def _build_in_place(monkeypatch):
    """Вариация и следующий трек собираются сразу: на симуляторе клок не ждёт фонового потока."""
    monkeypatch.setattr(live_set, "_start_thread", lambda fn: fn())
    monkeypatch.setitem(SetSession.__init__.__kwdefaults__, "submit", lambda fn: fn())


def _set():
    """Идёт живой синт-сет из четырёх треков, трек 1 встал: рига и его ``started``."""
    rig = _live_rig()
    rig.sent_code, seeds, confirm, rig.reasoner = [], itertools.count(4242), _confirm(rig), Reasoner()
    rig.dj = DjSetTool(None, rig.owner, melodies=lambda ids: {}, finder=lambda theme: ThemeHits(),
                       seed=lambda: next(seeds), confirm=confirm, reasoner=rig.reasoner)
    rig.req = RequestMusicTool(None, rig.owner, rig.dj, melodies=lambda ids: {}, seed=lambda: 777, confirm=confirm,
                               records=lambda ids: {}, words=lambda word: ThemeHits())
    rig.dj.adapter = rig.dj.editor.adapter = rig.adapter
    rig.dj.editor._wait = _clock_wait(rig)
    rig.dj.publish_code = rig.sent_code.append
    out = rig.dj.execute(action="start", theme="ночная дискотека", persona="Робби", style="club", tracks=4)
    assert out.success, out
    return rig, _started(rig)[0]


def _next(rig, playing):
    """Клок — до следующего трека сета: он встаёт за блэнд до конца формы ``playing``; его ``started``."""
    entry = playing["start_beat"] + playing["form_beats"] - BLEND
    rig.clock.run_until(entry + 1)
    track = _started(rig)[-1]
    assert track["start_beat"] == entry, "сведения нет: следующий трек не готов или встал стык встык"
    return track


def _sounding(rig, track):
    """Что звучит: номер вариации и строки программы — по дирижёру сета."""
    with rig.dj.editor.live.hold(track["track_id"]) as (variation, lines):
        return variation, _statements(lines)


def _recipe(rig, track):
    return rig.dj.editor.recipes.get(track["track_id"])


def _without(rig, track, **unedited):
    """Программа трека, какой она была бы без правки."""
    recipe = replace(_recipe(rig, track), **unedited)
    return _statements(render(recipe.model(), recipe.deck).code.splitlines())


def _quiet_log(rig):
    return not [w for w in rig.log.warnings() if "[live]" in w or "[edit]" in w or "[set]" in w]


def test_an_edit_lands_in_the_playing_track_of_the_set_and_its_next_variations_keep_it():
    rig, first = _set()
    starts, title = phrase_starts(first["start_beat"], first["form_beats"]), rig.owner.now_playing()["title"]
    rig.clock.run_until(starts[0] + 6)  # звучит вариация 1

    result = _edit(rig.req, MORE_BASS)

    assert result.success and result.data["changes"] == ["more_bass"], result
    assert _recipe(rig, first).bass_db > 0
    assert _sounding(rig, first) == _program(rig.req, first["track_id"], 1)  # та же вариация, бас громче
    rig.clock.run_until(starts[1] + 1)
    assert _sounding(rig, first) == _program(rig.req, first["track_id"], 2)
    snap = rig.owner.now_playing()  # сет тот же: ни нового трека, ни нового названия
    assert [e["track_id"] for e in _started(rig)] == [first["track_id"]]
    assert (snap["title"], snap["track_no"], snap["enabled"]) == (title, 1, True) and "трек 1 из 4" in title
    assert _quiet_log(rig)


def test_the_next_track_is_built_again_and_plays_with_what_the_person_asked_for():
    rig, first = _set()
    assert _edit(rig.req, MORE_BASS).data["changes"] == ["more_bass"]
    assert _edit(rig.req, DARKER).data["changes"] == ["darker"]  # две правки складываются
    second = _next(rig, first)
    recipe = _recipe(rig, second)
    assert recipe.bass_db > 0 and recipe.plan.timbre == "dark"
    assert _sounding(rig, second) == _program(rig.req, second["track_id"], 0)
    assert _sounding(rig, second)[1] != _without(rig, second, bass_db=0.0)
    third = _next(rig, second)
    assert _recipe(rig, third).bass_db == recipe.bass_db and _recipe(rig, third).plan.timbre == "dark"
    assert _quiet_log(rig) and not _events(rig, "rejected")


def test_a_new_tempo_is_the_tempo_of_the_set_and_the_songs_stay_the_same():
    """Темп меняет часы, а не песни: формы, доли входа и сведения — те же, что у такого же сета без правки."""
    rig, first = _set()
    old, new = first["bpm"], round(first["bpm"] * kn.EDIT_TEMPO_STEP)
    assert _edit(rig.req, FASTER).data["bpm"] == new
    assert (rig.clock.bpm, rig.dj._session.bpm, rig.owner.now_playing()["bpm"]) == (new, new, new)
    second = _next(rig, first)
    third = _next(rig, second)
    assert [e["bpm"] for e in (second, third)] == [new, new] == [rig.owner.now_playing()["bpm"], rig.clock.bpm]
    assert [c for c in rig.clock.calls if c[0] == "tempo"] == [("tempo", old), ("tempo", new)]
    assert _quiet_log(rig) and not _events(rig, "rejected")

    plain, track = _set()
    songs = [track, _next(plain, track)]
    songs.append(_next(plain, songs[-1]))
    assert [(e["start_beat"], e["form_beats"]) for e in songs] == [
        (e["start_beat"], e["form_beats"]) for e in (first, second, third)]


def test_a_tempo_edit_on_the_very_doorstep_of_the_next_track():
    """Следующий трек уже ждёт своей доли и войдёт, как собран: его темп — по клоку, а вариации — уже с правкой."""
    rig, first = _set()
    new = round(first["bpm"] * kn.EDIT_TEMPO_STEP)
    rig.clock.run_until(first["start_beat"] + first["form_beats"] - NEARLY_LEAD_BEATS + 0.5)
    assert rig.owner.now_playing()["pending"]
    assert _edit(rig.req, FASTER).success
    second = _next(rig, first)
    assert second["track_id"] != first["track_id"] and rig.owner.now_playing()["bpm"] == new == rig.dj._session.bpm
    rig.clock.run_until(phrase_starts(second["start_beat"], second["form_beats"])[0] + 1)
    assert _recipe(rig, second).plan.bpm == new
    assert _sounding(rig, second) == _program(rig.req, second["track_id"], 1)
    assert _next(rig, second)["bpm"] == new and not _events(rig, "rejected")


def test_what_the_llm_thinks_of_the_set_later_does_not_undo_the_person():
    """Поправка плана приходит через ~5 с после старта: лад, хуки и тембры — её, а бас — человека; тембр, который он
    назвал сам («помрачнее»), она не перебивает."""
    rig, first = _set()
    assert _edit(rig.req, MORE_BASS).success
    plan = rig.reasoner.plan
    mode = next(m for m in kn.STYLES["club"].modes if m != plan.profile.mode)
    rig.reasoner.answer(rz.Refinement("kids", mode, plan.profile.hook_ids[:1], (3, 4, 5, 3)))
    second = _next(rig, first)
    recipe = _recipe(rig, second)
    assert (recipe.plan.profile.mode, recipe.plan.timbre) == (mode, kn.THEME_TIMBRE["kids"]) and recipe.bass_db > 0

    assert _edit(rig.req, DARKER).success
    third = _next(rig, second)
    assert (_recipe(rig, third).plan.profile.mode, _recipe(rig, third).plan.timbre) == (mode, "dark")
    assert _recipe(rig, third).bass_db == recipe.bass_db


def test_a_plan_that_came_too_late_for_the_next_track_waits_for_the_one_after_it():
    """Следующий трек уже ждёт своей доли: поправка плана не собирает его второй раз (история сета запомнила бы
    трек, которого никто не слышал) и не меняет его вариации — она начнётся со следующего за ним."""
    rig, first = _set()
    plan = rig.reasoner.plan
    mode = next(m for m in kn.STYLES["club"].modes if m != plan.profile.mode)
    rig.clock.run_until(first["start_beat"] + first["form_beats"] - NEARLY_LEAD_BEATS + 0.5)
    assert rig.owner.now_playing()["pending"]
    queued = _events(rig, "queued")
    rig.reasoner.answer(rz.Refinement("kids", mode, plan.profile.hook_ids[:1], (3, 4, 5, 3)))
    assert _events(rig, "queued") == queued
    second = _next(rig, first)
    rig.clock.run_until(phrase_starts(second["start_beat"], second["form_beats"])[0] + 1)
    assert _recipe(rig, second).plan.profile.mode == plan.profile.mode
    assert _sounding(rig, second) == _program(rig.req, second["track_id"], 1)
    assert _recipe(rig, _next(rig, second)).plan.profile.mode == mode
    assert _quiet_log(rig) and not _events(rig, "rejected")


@pytest.mark.parametrize("words", [FASTER, MORE_BASS])
def test_an_edit_that_lands_while_the_next_track_is_being_built_builds_it_once_more(monkeypatch, words):
    """Сборка следующего трека идёт секунды: правка, вставшая посреди неё, в этот трек не попала — собрать ещё раз.
    Трек прежнего темпа при этом не «чужой темп» (``rejected``), он просто не идёт в очередь."""
    jobs, building, real = [], [words], LiveRecipe.model
    monkeypatch.setitem(SetSession.__init__.__kwdefaults__, "submit", jobs.append)
    rig, first = _set()

    def model(recipe, variation=0):
        track = real(recipe, variation)
        if recipe.track_no == 2 and building:
            assert _edit(rig.req, building.pop()).success
        return track

    monkeypatch.setattr(LiveRecipe, "model", model)
    jobs.pop(0)()
    assert len(jobs) == 1 and not building
    waiting = [e for e in _events(rig, "queued") if e["expected_previous"] == first["track_id"]]
    assert len(waiting) == (0 if words == FASTER else 1)  # с прежним басом — в запас, пока не готова замена
    jobs.pop(0)()
    assert not jobs and not _events(rig, "rejected")
    second = _next(rig, first)
    assert _sounding(rig, second) == _program(rig.req, second["track_id"], 0)
    assert second["bpm"] == rig.clock.bpm == rig.dj._session.bpm
    assert _recipe(rig, second).bass_db == _recipe(rig, first).bass_db


def test_an_edit_that_missed_its_bar_changes_neither_the_set_nor_its_next_track():
    """Человеку сказано «не получилось — играет как было»: так и есть."""
    rig, first = _set()
    queued, bpm = len(_events(rig, "queued")), rig.dj._session.bpm
    rig.dj.editor._wait = lambda done, _seconds: False  # клок не дошёл до такта в срок
    for words in (FASTER, MORE_BASS):
        result = _edit(rig.req, words)
        assert not result.success and result.data["message"] == kn.EDIT_REFUSALS["failed"]
    second = _next(rig, first)
    assert (rig.clock.bpm, rig.dj._session.bpm, second["bpm"]) == (bpm, bpm, bpm)
    assert _recipe(rig, first).bass_db == _recipe(rig, second).bass_db == 0.0
    assert len([e for e in _events(rig, "queued") if e["expected_previous"] == first["track_id"]]) == queued


def test_keep_developing_the_theme_is_not_a_rebuild():
    rig, _first = _set()
    before = len(rig.events)
    result = rig.dj.editor.edit(("develop",), "Робот, играй дальше в том же духе")
    assert result["ok"] and result["kept"] == ["develop"] and result["changes"] == [], result
    assert len(rig.events) == before


def test_a_set_in_a_new_mood_starts_clean_and_is_edited_too():
    """«Помягче» — это другой стиль и новый сет (#4173): бас прежнего на него не переходит, а правится он так же."""
    rig, first = _set()
    assert _edit(rig.req, MORE_BASS).success
    assert _edit(rig.req, SOFTER).data["set_style"] == "lofi"
    calm = _started(rig)[-1]
    assert calm["track_id"] != first["track_id"] and _recipe(rig, calm).bass_db == 0.0
    rig.clock.run_until(calm["start_beat"] + 6)
    assert _edit(rig.req, MORE_BASS).data["changes"] == ["more_bass"]
    assert _recipe(rig, _next(rig, calm)).bass_db == _recipe(rig, calm).bass_db > 0
