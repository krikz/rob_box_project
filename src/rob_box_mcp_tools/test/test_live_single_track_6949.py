"""Свой синт-трек заказа живёт, как трек сета (rob_box_project#6949): «включи клубняк» — это ``request_music``
одиночного трека, а не сет, и его форма идёт по кругу. Дирижёр меняет вариации каждые 16 тактов каждого прохода (номера
подряд), трек не перезапускается. Правка человека словами («добавь баса», #4029) смен не выключает: правится та
вариация, что звучит, и следующие собираются уже по поправленному рецепту (Ж5).

Настоящие ``PlayerOwner`` + ``RenardoAdapter`` + ``compose``/``render`` на симуляторе клока (``test_engine_session``).
"""

import logging

import pytest

from rob_box_dialog_host.music_player_state import parse_music_code
from rob_box_mcp_tools.engine import live_set, renardo_adapter
from rob_box_mcp_tools.engine.live_set import phrase_starts
from rob_box_mcp_tools.engine.search import ThemeHits
from rob_box_mcp_tools.engine.engine_tools import DjSetTool, EditMusicTool, RequestMusicTool
from rob_box_music import knowledge as kn
from rob_box_music.model import BEATS_PER_BAR
from rob_box_music.render.renardo import render

from .test_backing_deck import _confirm
from .test_edit_music_4029 import _clock_wait, _live_rig
from .test_engine_session import _rig, _started

pytestmark = pytest.mark.unit

MORE_BASS = "Робот, добавь баса"
FASTER = "Робот, ускорь темп"
HEAVIER = "Робот, сделай бит потяжелее"


@pytest.fixture(autouse=True)
def _build_in_place(monkeypatch):
    """Сборка вариации — сразу (на симуляторе клок не ждёт фонового потока)."""
    monkeypatch.setattr(live_set, "_start_thread", lambda fn: fn())


def _tools(rig, adapter=True):
    confirm = _confirm(rig)
    dj = DjSetTool(None, rig.owner, melodies=lambda ids: {}, finder=lambda theme: ThemeHits(), seed=lambda: 4242,
                   confirm=confirm)
    req = RequestMusicTool(None, rig.owner, dj, melodies=lambda ids: {}, seed=lambda: 777, confirm=confirm,
                           records=lambda ids: {}, words=lambda word: ThemeHits())
    dj.adapter = req.editor.adapter = rig.adapter if adapter else None
    req.editor._wait = _clock_wait(rig)
    dj.publish_code = rig.sent_code.append
    return dj, req


def _order(rig, adapter=True):
    rig.sent_code = []
    _dj, req = _tools(rig, adapter)
    result = req.execute(intent="track", text="включи клубняк")
    assert result.success
    first = _started(rig)[0]
    return req, result.data["track_id"], float(first["start_beat"]), float(first["form_beats"])


def _edit(req, words):
    """Человек правит играющий трек словами (тул ``edit_music``); такта ждёт редактор — крутит клок симулятора."""
    return EditMusicTool(None, req).execute(heard_text=words)


def _statements(lines):
    return {line for line in lines if line.strip() and not line.startswith("#")}


def _sounding(req, track_id):
    """Что звучит: номер вариации и строки программы дирижёра."""
    with req.live.conductor.hold(track_id) as (variation, lines):
        return variation, _statements(lines)


def _program(req, track_id, variation):
    """Полная программа вариации по рецепту редактора: столько и должно звучать, частичные правки с ней не
    разошлись."""
    recipe = req.editor.recipes.get(track_id)
    return variation, _statements(render(recipe.model(variation), recipe.deck).code.splitlines())


def _bass_amp(raw):
    """``(громкость баса, номера изменённых строк, номер строки баса)`` карточки кода ``/voice/music/code``."""
    body = parse_music_code(raw)
    (at, line), = [(i, text) for i, text in enumerate(body["lines"]) if "amp=" in text]
    return float(line.split("amp=")[1].rstrip(")")), body["changed"], at


def test_own_club_track_changes_variations_on_every_phrase_round_the_form():
    rig = _rig()
    req, track_id, start, form = _order(rig)
    rig.clock.run_until(start + 2 * form + 8)  # два прохода формы
    expected = phrase_starts(start, form, 16, 0) + phrase_starts(start + form, form, 16, 0)
    assert len(expected) >= 4
    applied = list(req.live.conductor.applied)
    assert [a["at_beat"] for a in applied] == expected
    assert [a["variation"] for a in applied] == list(range(1, len(expected) + 1))  # номера идут подряд
    assert [e["track_id"] for e in _started(rig)] == [track_id]  # трек не перезапускался
    assert not [w for w in rig.log.warnings() if "[live]" in w]
    bodies = [parse_music_code(raw) for raw in rig.sent_code]
    assert bodies[0]["track"] == track_id and bodies[0]["changed"] == [] and len(bodies) == 1 + len(applied)


def test_an_edit_lands_in_the_sounding_variation_and_the_next_ones_keep_it(caplog):
    caplog.set_level(logging.INFO)
    rig = _rig()
    req, track_id, start, form = _order(rig)
    starts = phrase_starts(start, form, 16, 0)
    rig.clock.run_until(starts[0] + 6)  # звучит вариация 1
    assert _sounding(req, track_id) == _program(req, track_id, 1)
    quiet, _changed, _at = _bass_amp(rig.sent_code[-1])

    result = _edit(req, MORE_BASS)

    assert result.success and result.data["changes"] == ["more_bass"]
    assert req.editor.recipes.get(track_id).bass_db > 0
    assert _sounding(req, track_id) == _program(req, track_id, 1)  # та же вариация, бас громче
    loud, changed, bass = _bass_amp(rig.sent_code[-1])
    assert loud > quiet and changed == [bass]  # на мостике — переписанная строка баса, и только она
    assert f"{track_id} правка встала на долю" in caplog.text

    rig.clock.run_until(starts[1] + 1)
    assert _sounding(req, track_id) == _program(req, track_id, 2)  # следующая вариация — с правкой человека
    rig.clock.run_until(start + form + 1)
    applied = [a["variation"] for a in req.live.conductor.applied]
    assert applied == list(range(1, len(starts) + 1))  # ни одна смена не пропала
    assert [e["track_id"] for e in _started(rig)] == [track_id]
    assert not [w for w in rig.log.warnings() if "[live]" in w or "[edit]" in w]


@pytest.mark.parametrize("beats_left", [10, live_set.LIVE_AHEAD_BEATS / 2])
def test_a_variation_built_before_the_edit_yields_and_the_next_one_lands_with_it(caplog, beats_left):
    """Вариация 2 собрана (за 4 такта) и ждёт границы фразы; за полдоли она уже в очереди клока на тот же такт, что и
    правка: встали бы обе — вышла бы смесь двух рисунков."""
    caplog.set_level(logging.INFO)
    rig = _rig()
    req, track_id, start, form = _order(rig)
    starts = phrase_starts(start, form, 16, 0)
    rig.clock.run_until(starts[1] - beats_left)

    assert _edit(req, HEAVIER).data["changes"] == ["heavier"]
    rig.clock.run_until(starts[1] + 1)

    assert "вариация 2 уступила правке" in caplog.text
    assert _sounding(req, track_id) == _program(req, track_id, 1)  # прежний звук поверх правки не вернулся
    rig.clock.run_until(starts[2] + 1)
    assert _sounding(req, track_id) == _program(req, track_id, 3)
    assert req.editor.recipes.get(track_id).plan.timbre == "hard"


def test_edits_one_after_another_add_up_and_the_tempo_stays_in_the_variations():
    rig = _rig()
    req, track_id, start, form = _order(rig)
    old = req.editor.recipes.get(track_id).plan.bpm
    starts = phrase_starts(start, form, 16, 0)
    rig.clock.run_until(starts[0] + 6)
    assert _edit(req, FASTER).data["changes"] == ["faster"]
    assert _edit(req, MORE_BASS).data["changes"] == ["more_bass"]

    new = round(old * kn.EDIT_TEMPO_STEP)
    recipe = req.editor.recipes.get(track_id)
    assert (recipe.plan.bpm, rig.clock.bpm) == (new, new) and recipe.bass_db > 0
    assert _sounding(req, track_id) == _program(req, track_id, 1)
    rig.clock.run_until(starts[1] + 1)
    assert _sounding(req, track_id) == _program(req, track_id, 2)
    assert rig.clock.bpm == new and parse_music_code(rig.sent_code[-1])["lines"][0] == f"Clock.bpm = {new}"


def test_an_edit_that_missed_its_time_leaves_the_track_and_its_variations_as_they_were():
    """Человеку сказано «не получилось — играет как было»: правка не встаёт позже, рецепт прежний, смены идут."""
    rig = _rig()
    req, track_id, start, form = _order(rig)
    starts = phrase_starts(start, form, 16, 0)
    rig.clock.run_until(starts[0] + 6)
    before = req.editor.recipes.get(track_id)
    req.editor._wait = lambda done, _seconds: False  # клок не дошёл до такта в срок

    result = _edit(req, HEAVIER)

    assert not result.success and result.data["message"] == kn.EDIT_REFUSALS["failed"]
    rig.clock.run_until(starts[0] + 6 + 2 * BEATS_PER_BAR)
    assert req.editor.recipes.get(track_id) is before and _sounding(req, track_id) == _program(req, track_id, 1)
    rig.clock.run_until(starts[1] + 1)
    assert _sounding(req, track_id) == _program(req, track_id, 2)


def test_the_edit_rewrites_only_what_changed_and_compiles_before_the_bar(monkeypatch):
    """В потоке клока — только ``exec`` переписанных плееров: ``compile`` программы и плееры с той же строкой там —
    задержка нот на весь такт."""
    rig = _live_rig()
    req, track_id, start, _form = _order(rig)
    rig.clock.run_until(start + 6.3)
    compiled_at, real = [], renardo_adapter.compiled
    monkeypatch.setattr(renardo_adapter, "compiled", lambda code: compiled_at.append(rig.clock.beat) or real(code))
    asked = rig.clock.beat

    assert _edit(req, MORE_BASS).success

    recipe = req.editor.recipes.get(track_id)
    bass = render(recipe.model(), recipe.deck).slots["bass"]
    assert compiled_at == [asked]
    assert {slot for slot, beat, _synth in rig.journal if beat > start} == {bass}


def test_a_new_order_stops_the_variations_of_the_old_track(caplog):
    caplog.set_level(logging.INFO)
    rig = _rig()
    req, track_id, start, form = _order(rig)
    rig.clock.run_until(phrase_starts(start, form, 16, 0)[0] + 4)
    live = req.live.conductor
    assert len(live.applied) == 1
    req.live.stop()
    rig.clock.run_until(start + form)
    assert len(live.applied) == 1 and req.live.conductor is None
    with live.hold(track_id) as sounding:
        assert sounding is None  # правку прошлого трека дирижёр не ведёт
    assert "смены вариаций остановлены" in caplog.text


def test_without_the_renardo_deck_the_track_plays_as_composed():
    rig = _rig()
    req, _track_id, start, form = _order(rig, adapter=False)
    rig.clock.run_until(start + form)
    assert req.live.conductor is None and rig.sent_code == []
