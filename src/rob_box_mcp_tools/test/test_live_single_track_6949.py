"""Свой синт-трек заказа живёт, как трек сета (rob_box_project#6949): «включи клубняк» — это ``request_music``
одиночного трека, а не сет, и его форма идёт по кругу. Дирижёр меняет вариации каждые 16 тактов каждого прохода (номера
подряд), трек не перезапускается; правка человека («бас громче») смены останавливает.

Настоящие ``PlayerOwner`` + ``RenardoAdapter`` + ``compose``/``render`` на симуляторе клока (``test_engine_session``).
"""

import logging

import pytest

from rob_box_dialog_host.music_player_state import parse_music_code
from rob_box_mcp_tools.engine import live_set
from rob_box_mcp_tools.engine.live_set import phrase_starts
from rob_box_mcp_tools.engine.search import ThemeHits
from rob_box_mcp_tools.engine.engine_tools import DjSetTool, RequestMusicTool

from .test_backing_deck import _confirm
from .test_engine_session import _rig, _started

pytestmark = pytest.mark.unit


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
    dj.adapter = rig.adapter if adapter else None
    dj.publish_code = rig.sent_code.append
    return dj, req


def _order(rig, adapter=True):
    rig.sent_code = []
    _dj, req = _tools(rig, adapter)
    result = req.execute(intent="track", text="включи клубняк")
    assert result.success
    first = _started(rig)[0]
    return req, result.data["track_id"], float(first["start_beat"]), float(first["form_beats"])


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


def test_an_edit_by_a_person_stops_the_variations(caplog):
    caplog.set_level(logging.INFO)
    rig = _rig()
    req, track_id, start, form = _order(rig)
    first = phrase_starts(start, form, 16, 0)[0]
    rig.clock.run_until(first + 4)
    assert len(req.live.conductor.applied) == 1
    live = req.live.conductor
    req.editor.on_applied(track_id)  # правка встала на такт (``TrackEditor._retune``)
    rig.clock.run_until(start + form)
    assert len(live.applied) == 1 and req.live.conductor is None
    assert "смены вариаций остановлены" in caplog.text


def test_without_the_renardo_deck_the_track_plays_as_composed():
    rig = _rig()
    req, _track_id, start, form = _order(rig, adapter=False)
    rig.clock.run_until(start + form)
    assert req.live.conductor is None and rig.sent_code == []
