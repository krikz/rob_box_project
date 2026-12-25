"""Огибающая готового хора для лица на снимке реально стартовавшей деки."""

import json
import wave
from types import SimpleNamespace

import numpy as np
import pytest
from rob_box_mcp_tools.engine.gen.audio import SERVER_WAV
from rob_box_mcp_tools.engine.gen.choir import KIND
from rob_box_mcp_tools.engine.gen.choir_levels import choir_levels
from rob_box_mcp_tools.engine.gen.library_play import content_fact, play_library_track
from rob_box_music import knowledge as kn

from .test_engine_player_owner import FakeAdapter, _owner, _program

pytestmark = pytest.mark.unit


def _library(tmp_path, kind=KIND, channels=2, tones=(75, 75, 800, 800, 800, 6000, 0, 0)):
    mp3 = tmp_path / "track.mp3"
    mp3.write_bytes(b"cached")
    # Равные по амплитуде бас, голос, тарелки, пауза. Последний кадр неполный.
    t = np.arange(kn.SC_SERVER_RATE_HZ // 25) / kn.SC_SERVER_RATE_HZ
    pcm = np.concatenate([np.sin(2 * np.pi * f * t) for f in tones])
    with wave.open(str(tmp_path / SERVER_WAV), "wb") as out:
        out.setparams((channels, 2, kn.SC_SERVER_RATE_HZ, 0, "NONE", ""))
        out.writeframes(np.repeat((pcm[:-1] * 12000).astype("<i2"), channels).tobytes())
    info = {"success": True, "path": str(mp3), "title": "Хор", "kind": kind, "bpm_nominal": 132}
    return SimpleNamespace(get_track_info=lambda _: info, increment_play_count=lambda _: None)


def test_choir_levels_suppress_one_frame_flicker_but_keep_a_short_pause_on_time(tmp_path):
    _library(tmp_path, tones=(800, 800, 0, 800, 800, 0, 0, 800, 0, 0, 800, 800))
    assert choir_levels(tmp_path / SERVER_WAV) == "999990000099"
    _library(tmp_path, tones=(800, 800, 0, 0, 800, 800))
    assert choir_levels(tmp_path / SERVER_WAV) == "990099"


def test_missing_silent_and_truncated_wav_have_no_envelope(tmp_path):
    wav = tmp_path / SERVER_WAV
    assert not choir_levels(wav)
    _library(tmp_path, tones=(0, 0, 0))
    assert not choir_levels(wav)
    _library(tmp_path)
    wav.write_bytes(wav.read_bytes()[:-100])
    assert not choir_levels(wav)
    wav.write_bytes(b"RIFF")
    assert not choir_levels(wav)


def test_choir_levels_enter_only_the_playing_snapshot_at_the_audible_beat(tmp_path):
    adapter = FakeAdapter()
    owner, states, events, now = _owner(adapter)
    result = play_library_track(SimpleNamespace(_player_owner=owner), _library(tmp_path), "song")
    assert result.success and not states
    adapter.fire()
    dj = json.loads(states[-1])["dj"]
    assert dj.get("choir_levels") == "00999000"
    assert dj["choir_at"] == events[0]["beat_at"] == pytest.approx(1000.4955)
    assert not any("choir_levels" in item for item in (result.data, owner.now_playing(), events[0]))
    now[0] += 0.6
    owner.publish_state()
    assert json.loads(states[-1])["dj"] == dj
    owner.finish(events[0]["track_id"])
    assert "choir_levels" not in json.loads(states[-1])["dj"]


@pytest.mark.parametrize("kind,channels", [("song", 2), (KIND, 1)])
def test_same_title_or_unknown_audio_format_keeps_regular_playback(tmp_path, kind, channels):
    adapter = FakeAdapter()
    owner, states, _, _ = _owner(adapter)
    result = play_library_track(SimpleNamespace(_player_owner=owner), _library(tmp_path, kind, channels), "song")
    adapter.fire()
    assert result.success and "choir_levels" not in json.loads(states[-1])["dj"]


@pytest.mark.parametrize("kind,content", [(KIND, "song"), ("song", "song"), ("robot_song", "song"),
                                          ("cover", "piece"), ("instrumental", "нет")])
def test_started_of_a_cached_record_says_whether_a_voice_or_a_piece_came_in(tmp_path, kind, content):
    """24.12 12:53Z: хор встал посреди рэпа, и 15 с звучали два голоса. По ``content`` события ``started`` чтение
    уступает (ADR-0150 §5.6.4); инструментал - фон, поля нет."""
    adapter = FakeAdapter()
    owner, _, events, _ = _owner(adapter)
    assert play_library_track(SimpleNamespace(_player_owner=owner), _library(tmp_path, kind), "record").success
    adapter.fire()
    assert events[0]["event"] == "started" and events[0].get("content", "нет") == content


@pytest.mark.parametrize("info,content", [({"is_instrumental": True}, {}),
                                          ({"kind": "", "is_instrumental": True}, {}),
                                          ({"is_instrumental": False}, {"content": "song"})])
def test_old_records_without_a_kind_are_told_by_the_instrumental_flag(info, content):
    assert content_fact(info) == content


def test_bridge_and_replacement_do_not_inherit_the_choir(tmp_path):
    adapter = FakeAdapter()
    owner, states, events, _ = _owner(adapter)
    node, library = SimpleNamespace(_player_owner=owner), _library(tmp_path)
    play_library_track(node, library, "choir")
    owner.play(_program(), once=True)
    adapter.fire(0)  # запоздалый started хора
    assert not states
    adapter.fire(1)
    assert "choir_levels" not in json.loads(states[-1])["dj"]
    result = play_library_track(node, library, "bridge", hold=lambda _, program, facts: owner.play(program, dj=facts))
    adapter.fire()
    assert result.success and "choir_levels" not in json.loads(states[-1])["dj"]
    assert "content" not in events[-1]  # мост ожидания - фон: чтение вслух ему не уступает
