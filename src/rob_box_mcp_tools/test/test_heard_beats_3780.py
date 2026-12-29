"""Когда слышна доля играющей музыки (#3780): сетка движка, доли записи, смена темпа — в снимке плеера для лица."""

import json
import os
import wave
from types import SimpleNamespace

import numpy as np
import pytest

from rob_box_mcp_tools.engine.gen.beats import beats_of
from rob_box_mcp_tools.engine.heard_beats import EARLY_S, KEPT, HeardBeats
from rob_box_mcp_tools.engine.player_owner import PlayerOwner
from rob_box_music import knowledge as kn

from .test_engine_player_owner import FakeAdapter, _program

pytestmark = pytest.mark.unit

RATE = kn.SC_SERVER_RATE_HZ
WAV = os.path.abspath("lib/abc/track.16k.wav")


def _drum(tmp_path, moments, seconds, channels=2):
    """Запись: бочка и щелчок в каждом из моментов, тихий шум вокруг."""
    noise = np.random.default_rng(7)
    sound = noise.normal(0, 15, int(seconds * RATE))
    kick = 9000 * np.sin(2 * np.pi * 70 * np.arange(1600) / RATE) * np.exp(-np.arange(1600) / 500)
    kick[:400] += 4000 * noise.normal(0, 1, 400) * np.exp(-np.arange(400) / 80)
    for moment in moments:
        at = int(moment * RATE)
        sound[at: at + 1600] += kick[: max(0, len(sound) - at)]
    path = tmp_path / "track.16k.wav"
    with wave.open(str(path), "wb") as out:
        out.setparams((channels, 2, RATE, 0, "NONE", ""))
        out.writeframes(np.repeat(np.clip(sound, -32000, 32000).astype("<i2"), channels).tobytes())
    return str(path)


def _far(beats, moments):
    """Отход каждой доли от ближайшего удара, мс."""
    return np.abs(np.asarray(beats)[:, None] - 1000.0 * np.asarray(moments)[None, :]).min(axis=1)


# ---------------------------------------------------------------- доли записи
def test_beats_of_a_recording_are_its_drum_hits(tmp_path):
    moments = np.arange(0.35, 24.0, 0.6)                            # 100 BPM, первая доля не в начале файла
    beats = beats_of(_drum(tmp_path, moments, 24.5))
    assert np.percentile(_far(beats, moments), 95) <= 15.0
    assert np.median(np.diff(beats)) == pytest.approx(600.0, abs=10.0) and len(beats) >= len(moments) - 3


def test_beats_follow_a_band_that_speeds_up(tmp_path):
    """Клубная запись за полторы минуты уходит со 130 до 136 BPM: одним темпом её не описать."""
    steps = np.linspace(60.0 / 128.0, 60.0 / 137.0, 160)
    moments = 0.2 + np.concatenate([[0.0], np.cumsum(steps)])
    beats = beats_of(_drum(tmp_path, moments, float(moments[-1]) + 0.5))
    assert np.percentile(_far(beats, moments), 95) <= 20.0
    even = np.polyval(np.polyfit(np.arange(len(beats)), beats, 1), np.arange(len(beats)))
    assert np.abs(even - beats).max() > 100.0


def test_no_pulse_no_beats(tmp_path):
    assert beats_of(_drum(tmp_path, (), 12.0)) == ()                 # шум
    assert beats_of(_drum(tmp_path, np.arange(0.2, 3.0, 0.5), 3.0)) == ()      # короче четырёх секунд
    assert beats_of(_drum(tmp_path, np.arange(0.2, 9.0, 0.5), 9.0, channels=1)) == ()   # не тот формат
    assert beats_of(str(tmp_path / "нет.wav")) == ()


# ---------------------------------------------------------------- снимок плеера
class Clock(FakeAdapter):
    """Дека, у которой клок знает время своих долей."""

    begun = 999.9955                                                   # доля старта формы по часам машины

    def beat_time(self, _beat):
        return self.begun


def _rig(listen=lambda path: (350, 950, 1550)):
    adapter, states, threads, now = Clock(), [], [], [1000.0]
    owner = PlayerOwner(adapter, lambda body: states.append(json.loads(body)["dj"]), lambda _event: None,
                        clock=lambda: now[0])
    owner.beats = HeardBeats(owner.publish_state, listen=listen, spawn=threads.append)
    return SimpleNamespace(owner=owner, adapter=adapter, states=states, threads=threads, now=now)


HEARD = 999.9955 + 0.5 - EARLY_S                                     # доля на клоке, Clock.latency, JACK


def test_a_track_of_the_engine_tells_when_its_first_beat_is_heard():
    rig = _rig()
    rig.owner.play(_program(), dj={"enabled": True})
    rig.adapter.fire()
    assert rig.states[-1]["beat_at"] == pytest.approx(HEARD, abs=1e-3)
    assert "beats_ms" not in rig.states[-1] and rig.threads == []     # слушать нечего: сетка ровная
    assert "beat_at" not in rig.owner.now_playing()                    # модели эти числа не нужны
    rig.owner.stop()
    assert "beat_at" not in rig.states[-1]


def test_a_tempo_changed_on_the_go_keeps_the_phase():
    rig = _rig()
    rig.owner.play(_program(), dj={"enabled": True, "bpm": 132})
    rig.adapter.fire()
    rig.now[0], rig.adapter.begun = 1010.0, 1010.0 - 22 * 60.0 / 150.0    # 22 доли формы прошли, дальше по 150 BPM
    assert rig.owner.update_dj("v2:1:A:aaaa", {"bpm": 150})
    first = rig.states[-1]["beat_at"]
    assert (1010.5 - EARLY_S - first) * 150.0 / 60.0 == pytest.approx(22.0, abs=1e-2)
    rig.owner.update_dj("v2:1:A:aaaa", {"melody": "Тетрис"})
    assert rig.states[-1]["beat_at"] == first                          # темп тот же — доля на месте


def test_a_recording_is_heard_out_after_it_has_started_and_the_snapshot_gets_its_beats():
    rig = _rig()
    rig.owner.play(_program("gen:1", files=(WAV,)), dj={"bpm": None}, once=True)
    assert rig.threads == []                                           # старту трека не мешаем
    rig.adapter.fire()
    assert "beat_at" not in rig.states[-1] and len(rig.threads) == 1
    rig.threads.pop()()
    told = rig.states[-1]
    assert told["beats_ms"] == [350, 950, 1550] and told["beat_at"] == pytest.approx(HEARD, abs=1e-3)
    assert told["pass_s"] == pytest.approx(128.0 * 60.0 / 132.0, abs=1e-3)


def test_a_recording_in_the_queue_is_heard_out_before_its_turn_and_only_once():
    heard = []
    rig = _rig(lambda path: heard.append(path) or (100, 600))
    for turn in range(2):
        rig.owner.enqueue(_program(f"gen:{turn}", files=(WAV,)), "gen:0")
    assert len(rig.threads) == 1 and rig.states == []
    rig.threads.pop()()
    assert len(heard) == 1 and rig.states == []                        # не играет — снимок не трогаем


def test_a_recording_stopped_before_it_was_heard_out_does_not_come_back_to_the_snapshot():
    rig = _rig()
    rig.owner.play(_program("gen:1", files=(WAV,)), once=True)
    rig.adapter.fire()
    rig.owner.stop()
    told = len(rig.states)
    rig.threads.pop()()
    assert len(rig.states) == told and "beat_at" not in rig.states[-1]


def test_a_recording_without_a_pulse_and_a_broken_one_say_nothing():
    def broken(_path):
        raise OSError("диск")

    for listen in (lambda _path: (), broken):
        rig = _rig(listen)
        rig.owner.play(_program("gen:1", files=(WAV,)), once=True)
        rig.adapter.fire()
        rig.threads.pop()()
        assert not {"beat_at", "beats_ms", "pass_s"} & set(rig.states[-1])


def test_only_the_last_recordings_are_remembered():
    beats = HeardBeats(lambda: None, listen=lambda path: (1, 2), spawn=lambda fn: fn())
    for number in range(3 * KEPT):
        beats.coming(_program(f"gen:{number}", files=(os.path.abspath(f"lib/{number}.wav"),)))
        beats.hear(f"gen:{number}")
    assert len(beats._files) == len(beats._beats) == KEPT
