"""«Спой хором … на пять минут» (#5542): запись звучит подряд столько раз, сколько ближе к названному сроку.

Живая просьба 24.12.2026 13:14:37Z: «робот спой … на пять минут хором» — хор прозвучал один раз, 24 с. Файл деки
повторяет рендер ядра (``AudioTrack.passes``); здесь — сколько проходов, сколько это секунд и что рот робота поёт все.
"""

from __future__ import annotations

import json
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from rob_box_mcp_tools.engine.gen.audio import pass_seconds, play_seconds, repeated
from rob_box_mcp_tools.engine.gen.choir_levels import LEVELS_HZ, MAX_SECONDS, repeated_levels
from rob_box_mcp_tools.engine.gen.library_play import play_library_track
from rob_box_mcp_tools.engine.source_route import cache_tracks
from rob_box_music.model import AudioTrack
from rob_box_music.render.audio import render_audio

from .test_adr0158_song_bridge_hold import BAR, _events, _synth_hold, _wait
from .test_choir_levels import _library
from .test_engine_audio_track import WAV, _deck, _fire, _names
from .test_engine_player_owner import FakeAdapter, _owner

pytestmark = pytest.mark.unit

SONG = AudioTrack("t", WAV, 24.1, bpm_nominal=120)  # такт — 2 с: проход кончается на 26-й секунде


@pytest.mark.parametrize("seconds, passes, sounds_s", [
    (None, 1, 24.1), (10.0, 1, 24.1), (38.0, 1, 24.1), (40.0, 2, 50.1), (300.0, 12, 310.1)])
def test_the_file_repeats_as_many_times_as_is_closest_to_the_asked_length(seconds, passes, sounds_s):
    track = repeated(SONG, seconds)
    assert pass_seconds(SONG) == 26.0 and track.passes == passes
    assert play_seconds(track) == pytest.approx(sounds_s)  # после последнего прохода паузы до такта нет


def test_the_deck_sounds_all_the_passes_and_ends_after_the_last_one():
    deck = _deck()
    track = repeated(AudioTrack("gen_abc_1", WAV, 12.0), 36.0)  # 60 ударов: такт 4 с, проход 12 с
    assert deck.owner.play(render_audio(track, "A"), dj={"title": "Хор"}, once=True)["ok"]
    start = 36.0  # форма встаёт на долю, кратную своей длине
    _fire(deck.clock, start + 0.5)
    assert deck.owner.now_playing()["length_s"] == 36.0
    _fire(deck.clock, start + 35.0)
    assert _names(deck.raw) == ["started"]  # первые два прохода трек не кончают
    with patch("rob_box_mcp_tools.engine.renardo_adapter.time.sleep"):
        _fire(deck.clock, start + 48.0)
    assert _names(deck.raw) == ["started", "finished"] and deck.samples.freed == [WAV]


def test_the_mouth_sings_every_pass():
    second = "9" * LEVELS_HZ
    song = second + "5" * LEVELS_HZ  # две секунды песни, проход — три: секунда тишины до такта
    silence = "0" * LEVELS_HZ
    assert repeated_levels(song, 1, 3.0) == song and repeated_levels("", 5, 3.0) == ""
    assert repeated_levels(song, 2, 3.0) == (song + silence) * 2
    assert repeated_levels(song + silence, 2, 2.0) == song * 2  # хвост файла закрывает следующий проход
    assert len(repeated_levels(song, 1000, 3.0)) == MAX_SECONDS * LEVELS_HZ


@pytest.mark.parametrize("seconds, passes", [(None, 1), (5.5, 3)])
def test_the_ready_choir_plays_the_asked_time(tmp_path, seconds, passes):
    """Файл 0,32 с при 132 ударах — проход длиной в такт, 1,82 с; фраза и ответ — о всём сроке, а не о файле."""
    adapter = FakeAdapter()
    owner, states, _, _ = _owner(adapter)
    result = play_library_track(SimpleNamespace(_player_owner=owner), _library(tmp_path), "song", seconds=seconds)
    adapter.fire()
    levels = json.loads(states[-1])["dj"]["choir_levels"]
    assert levels.count("999") == passes
    assert result.data["duration_s"] == pytest.approx(0.3 + (passes - 1) * 240 / 132, abs=0.1)


def test_the_song_that_replaces_the_synth_plays_the_asked_time(tmp_path, monkeypatch):
    rig, hold, lib, bridge = _synth_hold(tmp_path, monkeypatch)
    ready = bridge["start_beat"] + 37.3
    rig.clock.run_until(ready)
    assert hold.deliver(cache_tracks(lib)[0].id, seconds=180.0)
    _wait(lambda: rig.owner._pending is not None)  # noqa: SLF001 — вход поставлен из фона
    rig.clock.run_until(ready + 3 * BAR)
    live = _events(rig, "started")[-1]
    once = 60.0 * rig.owner.now_playing()["length_s"] / 180.0
    assert live["track_id"] == hold.live_id and once == pytest.approx(60.0, rel=0.05)
