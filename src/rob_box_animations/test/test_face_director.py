"""FaceDirector: which scene the face shows and with which live values (ADR-0150 §5.5)."""

from __future__ import annotations

import json
import math
from dataclasses import replace

import numpy as np
import pytest

from rob_box_animations.face.voice import VoiceNow
from rob_box_animations.face_director import FaceDirector, GazeTrack, MusicTrack, parse_animation_request
from rob_box_animations.face_sound import MouthTrack
from rob_box_core.msg_stub import build_dialog_msgs_module

T0 = 1_800_000_000.0     # epoch seconds, like envelope t0 / player started_at
SpeechEvent = build_dialog_msgs_module().SpeechEvent   # built from the real .msg: same kinds as the owner sends
QUEUED, SYNTHESIZED, STARTED = SpeechEvent.KIND_QUEUED, SpeechEvent.KIND_SYNTHESIZED, SpeechEvent.KIND_STARTED
FINISHED, CANCELLED, REJECTED = SpeechEvent.KIND_FINISHED, SpeechEvent.KIND_CANCELLED, SpeechEvent.KIND_REJECTED


def speech(d: FaceDirector, kind: int, now: float, sid: str = 's1', agent: str = 'personality') -> None:
    """SpeechEvent of the speech owner (tts_node) as face_node hands it to the director."""
    d.on_speech_event(SpeechEvent(kind=kind, speech_id=sid, agent=agent), now)


def awake(**kw) -> FaceDirector:
    """Director past its start-up wakeup, voice owner present."""
    d = FaceDirector(T0, **kw)
    d.voice_seen(T0 + 7.0)
    assert d.choose(T0 + 7.0)[0] == 'idle_stare'
    return d


def test_start_shows_wakeup_then_idle():
    d = FaceDirector(T0)
    assert d.choose(T0)[0] == 'wakeup'
    d.voice_seen(T0 + 5)
    assert d.choose(T0 + 6.5)[0] == 'idle_stare'


def test_no_voice_owner_for_timeout_sleeps_then_wakes_when_it_returns():
    d = awake(voice_timeout_s=10.0)
    assert d.choose(T0 + 16.9)[0] == 'idle_stare'
    assert d.choose(T0 + 17.1)[0] == 'sleep'
    d.voice_seen(T0 + 30)
    assert d.choose(T0 + 30)[0] == 'wakeup'
    assert d.choose(T0 + 36.5)[0] == 'idle_stare'


def test_never_seen_voice_owner_sleeps_after_timeout():
    d = FaceDirector(T0, voice_timeout_s=10.0)
    assert d.choose(T0 + 10.5)[0] == 'sleep'


def test_speech_event_speaking_with_hang_between_replies():
    """PR-15 15-0b: «speaking» = a reply sounds (started ... finished); the hang bridges the replies of one answer."""
    d = awake()
    now = T0 + 8
    speech(d, STARTED, now)
    assert d.choose(now)[0] == 'talk'
    speech(d, FINISHED, now + 1.0)
    assert d.choose(now + 1.3)[0] == 'talk'          # 0.6 s hang: no flicker between replies
    speech(d, STARTED, now + 1.35, sid='s2')
    assert d.choose(now + 2.5)[0] == 'talk'
    speech(d, FINISHED, now + 3.0, sid='s2')
    assert d.choose(now + 3.7)[0] == 'idle_stare'


def test_synthesis_without_sound_is_not_speaking():
    """queued / synthesized (pre-synthesis of a performance minutes ahead) does not open the talking face."""
    d = awake()
    speech(d, QUEUED, T0 + 8)
    speech(d, SYNTHESIZED, T0 + 8.5)
    assert d.choose(T0 + 9)[0] == 'idle_stare'


def test_rejected_reply_ends_speech_like_finished():
    d = awake()
    speech(d, STARTED, T0 + 8)
    speech(d, REJECTED, T0 + 9)
    assert d.choose(T0 + 9.7)[0] == 'idle_stare'


def test_any_agent_speaks_and_overlapping_replies_end_with_the_last_one():
    """The speaker plays every agent (personality, operator, telegram /say, system): the face talks for all of them."""
    d = awake()
    speech(d, STARTED, T0 + 8, sid='p')
    speech(d, STARTED, T0 + 8.2, sid='op', agent='operator')
    speech(d, FINISHED, T0 + 9, sid='p')
    assert d.choose(T0 + 10)[0] == 'talk'             # operator still sounds
    speech(d, FINISHED, T0 + 10.5, sid='op', agent='operator')
    assert d.choose(T0 + 11.2)[0] == 'idle_stare'


def test_cancelled_ends_speech_at_once_and_shuts_the_mouth():
    d = awake()
    now = T0 + 8
    d.on_envelope('s1', now, 40, [0.3] * 100, [], now)
    speech(d, STARTED, now)
    for k in range(5):
        d.choose(now + 0.04 * k)
    assert d.mouth.pose(now + 0.2)[0] > 0.5
    speech(d, CANCELLED, now + 0.25)
    assert d.mouth.pose(now + 0.26)[0] < 0.05
    assert not d.speaking(now + 0.26)


def test_cancel_of_one_reply_keeps_the_face_talking_while_another_sounds():
    d = awake()
    speech(d, STARTED, T0 + 8, sid='p')
    speech(d, STARTED, T0 + 8.1, sid='op', agent='operator')
    speech(d, CANCELLED, T0 + 8.5, sid='p')
    assert d.speaking(T0 + 8.6)


def test_lost_end_of_reply_does_not_keep_the_face_talking_forever():
    """No finished (event lost): after SpeakingWatch's stale limit the face is idle again."""
    from rob_box_core.speech_client import SPEAKING_STALE_S

    d = awake()
    speech(d, STARTED, T0 + 8)
    assert d.speaking(T0 + 8 + SPEAKING_STALE_S - 1)
    assert not d.speaking(T0 + 8 + SPEAKING_STALE_S + 1)


def test_mouth_follows_the_envelope_window_of_real_speech():
    m = MouthTrack()
    # 40 ms windows: loud, silence, loud
    m.add('s1', 100.0, 40, [0.2] * 5 + [0.0] * 5 + [0.2] * 5, [], 100.0)
    opened = [m.pose(100.02 + 0.04 * i)[0] for i in range(15)]
    assert min(opened[1:4]) > 0.9           # open while the voice sounds
    assert max(opened[6:9]) < 1e-6          # shut in the pause: the end of the word is known ahead, nothing drags behind
    assert min(opened[11:14]) > 0.9
    assert m.pose(100.68)[0] == 0.0         # and after the last word
    assert m.until() == pytest.approx(100.6)


def test_cancel_by_speech_id_shuts_the_mouth_and_keeps_the_other_reply():
    m = MouthTrack()
    m.add('a', 10.0, 40, [0.5] * 10, [2] * 10, 10.0)
    m.add('b', 10.5, 40, [0.5] * 10, [], 10.0)
    assert m.pose(10.1)[0] > 0.3
    m.cancel('a')
    assert m.pose(10.14)[0] == 0.0
    assert m.until() == pytest.approx(10.9)


def test_a_newer_chunk_corrects_the_windows_that_have_not_sounded_yet():
    """The next piece of a streamed reply hears again how the previous one ended (#5542)."""
    m = MouthTrack()
    m.add('s', 100.0, 40, [0.5] * 20, [4] * 20, 100.0)
    assert [m.pose(100.02 + 0.04 * i) for i in range(10)][-1][1] < 0.1        # «у»
    m.add('s', 100.4, 40, [0.5] * 20, [5] * 20, 100.39)
    assert [m.pose(100.42 + 0.04 * i) for i in range(10)][-1][1] > 0.9        # «и», though the first chunk says «у»
    assert m.until() == pytest.approx(101.2)


def _sung(hints, levels=None):
    """Lips (openness, width) at the end of every 40 ms window of a reply with these vowel hints."""
    m = MouthTrack()
    m.add('s', 100.0, 40, levels or [0.5] * len(hints), hints, 100.0)
    return [m.pose(100.02 + 0.04 * i) for i in range(len(hints))]


def test_every_vowel_has_its_own_lips():
    """1 «а» wide open, 2 «о» round, 3 «э», 4 «у» a tube, 5 «и» stretched, 6 «м/п/б» shut (Камертон, 26.12.2026)."""
    shape = {hint: _sung([hint] * 8)[4] for hint in range(1, 7)}
    assert shape[1][0] > shape[2][0] > shape[3][0] > shape[4][0] > shape[5][0] > shape[6][0] == 0.0     # openness
    assert shape[4][1] < shape[2][1] < shape[1][1] < shape[3][1] < shape[5][1]                          # width
    assert len({tuple(round(v, 2) for v in s) for s in shape.values()}) == 6


def test_lips_are_shut_exactly_on_m_and_hold_the_vowel_through_a_consonant():
    lips = _sung([1, 1, 1, 1, 6, 6, 1, 1, 0, 0, 0, 0, 0])
    assert lips[2][0] > 0.9 and lips[3][0] > 0.7                       # «ама»: the first «а» is not eaten by the «м»
    assert max(lips[4][0], lips[5][0]) < 1e-6
    assert lips[6][0] > 0.7 and lips[7][0] > 0.9
    assert abs(lips[9][1] - lips[2][1]) < 0.02                          # no hint — still «а», not a jump to rest


def test_quiet_vowel_keeps_its_shape_and_only_opens_less():
    loud, quiet = _sung([2] * 9, [1.0] * 9)[5], _sung([2] * 9, [1.0] + [0.2] * 8)[5]
    assert 0.4 < quiet[0] / loud[0] < 0.8 and quiet[1] == pytest.approx(loud[1])


# -- streamed reply (#4144): chunks arrive faster than they sound, each with its own t0 ahead of the clock --------------
CHUNK_FRAMES, FRAME_MS = 17, 40                      # one MiniMax chunk is ~0.66 s; the owner counts in 40 ms frames
CHUNK_S = CHUNK_FRAMES * FRAME_MS / 1000.0
TALK_FRAMES = 12                                     # a chunk: 12 loud frames (a word), then 5 quiet ones (a pause)
CHUNK_LEVELS = [0.5] * TALK_FRAMES + [0.0] * (CHUNK_FRAMES - TALK_FRAMES)
N_CHUNKS = 60
OUTPUT_LATENCY_S = 0.3                               # the owner publishes the first chunk this long before it sounds


def stream_arrival(k: int, start: float, period_s: float) -> float:
    """When chunk ``k`` reaches the face: the first one ``OUTPUT_LATENCY_S`` before it sounds, then every ``period_s``."""
    return start - OUTPUT_LATENCY_S + k * period_s


def play_streamed_reply(d: FaceDirector, start: float, period_s: float):
    """Run a streamed reply of ``N_CHUNKS`` chunks through the director; yield (frame no., mouth level) per 25 fps tick.

    Chunk ``k`` sounds from ``start + k * CHUNK_S`` and arrives at ``stream_arrival``; ticks sample the middle of
    every 40 ms frame (no float luck at the borders)."""
    speech(d, STARTED, start - OUTPUT_LATENCY_S)
    arrived = 0
    for n in range(N_CHUNKS * CHUNK_FRAMES):
        now = start + (n + 0.5) * FRAME_MS / 1000.0
        while arrived < N_CHUNKS and stream_arrival(arrived, start, period_s) <= now:
            d.on_envelope('s1', start + arrived * CHUNK_S, FRAME_MS, CHUNK_LEVELS, [],
                          stream_arrival(arrived, start, period_s))
            arrived += 1
        d.voice_seen(now)                                              # the voice owner is there all the time
        key, ctx = d.choose(now)
        assert key == 'talk', (n, key)
        yield n, ctx.mouth_level


@pytest.mark.parametrize('period_s', [0.0, 5.0 / N_CHUNKS, CHUNK_S],
                         ids=['all_at_once', '60_chunks_in_5s', 'in_real_time'])
def test_streamed_reply_mouth_moves_over_the_whole_speech(period_s):
    """#4144: chunks come faster than they sound -> the mouth still follows the chunk that sounds NOW, to the very end."""
    d = awake()
    levels = dict(play_streamed_reply(d, T0 + 8, period_s))
    assert len(levels) == N_CHUNKS * CHUNK_FRAMES
    shut_in_speech = [n for n, lv in levels.items() if n % CHUNK_FRAMES < TALK_FRAMES and lv <= 0.5]
    assert shut_in_speech == []                                        # open on every loud frame of all 60 chunks
    still_open_in_pause = [n for n, lv in levels.items() if n % CHUNK_FRAMES == CHUNK_FRAMES - 1 and lv > 0.2]
    assert still_open_in_pause == []                                   # and shut again at the end of every pause


def test_streamed_reply_does_not_keep_chunks_that_have_sounded():
    """Memory: the played chunks go away by the clock, the track holds the unplayed rest of the reply and ~1 s behind."""
    d = awake()
    start = T0 + 8
    peak = 0
    for n, _ in play_streamed_reply(d, start, 5.0 / N_CHUNKS):
        peak = max(peak, len(d.mouth._chunks))
    assert peak <= N_CHUNKS                                            # never more than the reply itself
    now = start + N_CHUNKS * CHUNK_S + 5.0
    d.on_envelope('s2', now, FRAME_MS, CHUNK_LEVELS, [], now)          # the next reply forgets all of the previous one
    assert len(d.mouth._chunks) == 1


def test_ordinary_reply_is_one_chunk_followed_to_its_end():
    """Not streamed: one chunk with the whole reply, as before."""
    d = awake()
    start = T0 + 8
    d.on_envelope('s1', start + OUTPUT_LATENCY_S, FRAME_MS, [0.4] * 250, [], start)    # 10 s of loud voice
    speech(d, STARTED, start)
    for n in range(250):
        now = start + OUTPUT_LATENCY_S + (n + 0.5) * FRAME_MS / 1000.0
        d.voice_seen(now)
        assert d.choose(now)[1].mouth_level > 0.5, n
    end = start + OUTPUT_LATENCY_S + 10.0
    speech(d, FINISHED, end)
    assert d.choose(end + 0.4)[0] == 'talk'                        # inside the hang after the end
    assert d.choose(end + 0.7)[0] == 'idle_stare'


def test_cancel_of_a_streamed_reply_shuts_the_mouth_at_once():
    """A25: ``cancelled`` mid-reply with 60 chunks already held -> mouth shut within one frame, face stops talking."""
    d = awake()
    start = T0 + 8
    gen = play_streamed_reply(d, start, 5.0 / N_CHUNKS)
    for n, level in gen:
        if n == 3 * CHUNK_FRAMES + 2:                                  # ~2 s in, inside a word
            assert level > 0.5
            break
    cut = start + (n + 1) * FRAME_MS / 1000.0
    speech(d, CANCELLED, cut)
    assert d.mouth.pose(cut + 0.04)[0] == 0.0
    assert d.mouth.until() == -math.inf                                # nothing of the reply is left
    assert d.choose(cut + 0.04)[0] == 'idle_stare'


def test_chunk_with_a_garbage_t0_is_not_kept_and_does_not_hold_the_face_talking():
    """A bad ``t0`` (a day ahead) must neither pile up in memory nor keep ``speaking`` true for a day."""
    m = MouthTrack()
    m.add('bad', 10.0 + 86400.0, 40, [0.5] * 10, [], 10.0)
    assert m.until() == -math.inf
    m.add('ok', 10.5, 40, [0.5] * 10, [], 10.0)
    assert m.until() == pytest.approx(10.9)


def test_envelope_alone_makes_the_face_talk_with_hang():
    d = awake()
    now = T0 + 8
    d.on_envelope('s1', now + 0.55, 40, [0.2] * 25, [], now)   # t0 = now + output latency
    key, ctx = d.choose(now + 0.6)
    assert key == 'talk' and ctx.mouth_level is not None
    assert d.choose(now + 0.55 + 1.0 + 0.5)[0] == 'talk'
    assert d.choose(now + 0.55 + 1.0 + 0.7)[0] == 'idle_stare'


def test_cancelled_speech_event_closes_mouth():
    d = awake()
    now = T0 + 8
    d.on_envelope('s1', now, 40, [0.4] * 50, [], now)
    d.choose(now + 0.1)
    assert d.choose(now + 0.15)[1].mouth_level > 0.5
    speech(d, CANCELLED, now + 0.2)
    assert d.mouth.pose(now + 0.24)[0] == 0.0              # mouth shut within one frame (A25: <= 80 ms)
    assert d.choose(now + 0.24)[0] == 'idle_stare'         # and the face stops talking at once


def test_request_v1_name_with_duration_and_unknown_name():
    d = awake()
    assert d.request('happy', 3.0, T0 + 8) == 'happy'
    assert d.choose(T0 + 9)[0] == 'happy'
    assert d.choose(T0 + 11.1)[0] == 'idle_stare'
    assert d.request('thinking', None, T0 + 12) == 'thinking_teeth'
    assert d.request('no_such', None, T0 + 12) is None
    assert parse_animation_request('angry:2.5') == ('angry', 2.5)
    assert parse_animation_request('sad') == ('sad', None)
    assert parse_animation_request('sad:x') == ('sad', None)


def test_4083_request_without_seconds_holds_the_dialogue_show_default():
    """Запрос без ``ttl_ms`` держится столько же, сколько показ по просьбе в диалоге (одно число в knowledge)."""
    from rob_box_dialog.knowledge import FACE_SHOW_DEFAULT_S, FACE_SHOW_MIN_S

    assert FACE_SHOW_DEFAULT_S >= FACE_SHOW_MIN_S
    d = awake()
    assert d.request('sad', None, T0 + 8) == 'sad'
    assert d.choose(T0 + 8 + FACE_SHOW_DEFAULT_S - 0.1)[0] == 'sad'
    assert d.choose(T0 + 8 + FACE_SHOW_DEFAULT_S + 0.1)[0] != 'sad'


@pytest.mark.parametrize('delay,design', [(0.0117, 'thinking_teeth'), (0.0128, 'thinking_orbit')])
def test_listening_perk_survives_thinking_between_two_frames(delay, design):
    """24.12: в обоих заказах хора «думаю» пришло до первого кадра «слушаю» (25 к/с)."""
    d = awake(thinking_design=design)
    now = T0 + 8
    d.tick(now - 0.01)
    d.request('listening', 8.0, now)
    d.request('thinking', 60.0, now + delay)
    keys = []
    for i in range(1, 15):
        d.tick(now + i / 25)
        keys.append(d.key)
    assert keys == ['listening'] * 8 + [design] * 6
    d.request('happy', 3.0, now + 0.58)
    assert d.choose(now + 0.60)[0] == 'happy'


@pytest.mark.parametrize('scene', ['happy', 'error', 'wink'])
def test_listening_perk_never_holds_other_requests_or_returns_after_them(scene):
    d = awake()
    now = T0 + 8
    d.request('listening', 8.0, now)
    d.request('thinking', 60.0, now + 0.012)
    d.request(scene, 3.0, now + 0.05)
    assert d.choose(now + 0.08)[0] == scene
    d.request('thinking', 60.0, now + 0.1)
    assert d.choose(now + 0.12)[0] == 'thinking_teeth'


def test_listening_perk_keeps_both_request_deadlines():
    d = awake()
    now = T0 + 8
    d.request('listening', 0.1, now)
    d.request('thinking', 0.2, now + 0.012)
    assert d.choose(now + 0.08)[0] == 'listening'
    assert d.choose(now + 0.12)[0] == 'thinking_teeth'
    assert d.choose(now + 0.22)[0] == 'idle_stare'


def test_listening_perk_yields_to_speech_and_silence():
    d = awake()
    now = T0 + 8
    d.request('listening', 8.0, now)
    d.request('thinking', 60.0, now + 0.012)
    speech(d, STARTED, now + 0.04)
    assert d.choose(now + 0.08)[0] == 'talk'
    speech(d, CANCELLED, now + 0.10)
    assert d.choose(now + 0.12)[0] == 'thinking_teeth'
    d.request('listening', 8.0, now + 0.16)
    d.set_silenced(True)
    assert d.choose(now + 0.20)[0] == 'taped_mouth'
    d.set_silenced(False)
    d.request('thinking', 60.0, now + 0.24)
    assert d.choose(now + 0.28)[0] == 'thinking_teeth'


@pytest.mark.parametrize('asked, tone', [('in_love', 'love'), ('blooming', 'bloom'), ('crying', 'cry'), ('sad', 'sad'),
                                         ('angry', 'angry')])
def test_speaking_face_keeps_the_eyes_that_were_asked_for(asked, tone):
    """«Покажи цветочки в глазах» while the robot speaks: flowers for eyes, the lips go on by the voice."""
    plain, d = awake(), awake()
    d.request(asked, 5.0, T0 + 8)
    for one in (plain, d):
        one.on_envelope('s1', T0 + 8, 40, [0.5] * 100, [1] * 100, T0 + 8)
    frames = [[one.tick(T0 + 8 + i / 25) for i in range(30)][-1] for one in (plain, d)]
    assert d.key == 'talk' and d.choose(T0 + 9.24)[1].mood == tone
    assert not np.allclose(frames[0].eye_l, frames[1].eye_l)
    assert (frames[1].mouth.max(axis=2) > 5).sum() > 40


def test_requested_emotion_while_speaking_becomes_the_tone():
    d = awake()
    d.request('happy', 5.0, T0 + 8)
    speech(d, STARTED, T0 + 8)
    key, ctx = d.choose(T0 + 8.5)
    assert key == 'talk' and ctx.mood == 'happy'
    speech(d, CANCELLED, T0 + 9)
    assert d.choose(T0 + 9.1)[0] == 'happy'               # the request outlives the speech


def _snap(**kw):
    base = {'state': 'playing', 'track_id': 't', 'stops_at': None, 'dj': {'enabled': True}, 'ts': T0}
    base.update(kw)
    return json.dumps(base)


@pytest.mark.parametrize('bpm,scene', [(90, 'music_vibe'), (118, 'music_groove'), (128, 'music_shades'), (None, 'music_groove')])
def test_music_scene_by_tempo(bpm, scene):
    d = awake()
    assert d.on_music_state(_snap(dj={'enabled': True, 'bpm': bpm, 'started_at': T0}), T0 + 8)
    key, ctx = d.choose(T0 + 10)
    assert key == scene
    if bpm:
        assert ctx.beat_phase == pytest.approx(10 * bpm / 60)


def _scenes_over(d: FaceDirector, start: float, seconds: int):
    """The music scene the face shows each second, ``[(t, scene)]``."""
    return [(t, d.choose(T0 + t)[0]) for t in range(start, start + seconds)]


def _changes(shown):
    return [(t, b) for (_t, a), (t, b) in zip(shown, shown[1:]) if a != b]


def test_4010_one_tempo_set_of_three_tracks_shows_more_than_one_music_scene():
    """24.10: a set at 130 BPM (every track the same tempo) kept ``music_shades`` for the whole hour."""
    d = awake(voice_timeout_s=1e6)
    scenes = set()
    for no in range(3):
        start = T0 + 8 + no * 60
        d.on_music_state(_snap(track_id=f'gen62603:0{no}:A', dj={'enabled': True, 'bpm': 130.0, 'started_at': start}), start)
        scenes |= {d.choose(start + 5)[0]}
    assert len(scenes) >= 2 and scenes <= {'music_vibe', 'music_groove', 'music_shades'}


def test_4010_every_scene_of_the_circle_is_a_rendered_music_scene():
    from rob_box_animations.face.states import SCENES
    from rob_box_dialog.knowledge import MUSIC_SCENES

    assert {name for name, spec in SCENES.items() if spec.group == 'music'} == set(MUSIC_SCENES)


def test_4010_new_track_starts_on_the_next_scene_of_the_circle_whatever_the_tempo():
    d = awake(voice_timeout_s=1e6)
    first = []
    for no in range(4):
        start = T0 + 8 + no * 20
        d.on_music_state(_snap(track_id=f'a:{no}', dj={'enabled': True, 'bpm': 130.0, 'started_at': start}), start)
        first.append(d.choose(start + 1)[0])
    assert first == ['music_shades', 'music_vibe', 'music_groove', 'music_shades']


def test_4010_scene_changes_by_time_inside_one_long_track_not_faster_than_the_hold():
    d = awake(voice_timeout_s=1e6)
    d.on_music_state(_snap(dj={'enabled': True, 'bpm': 130.0, 'started_at': T0 + 8}), T0 + 8)
    shown = _scenes_over(d, 9, 130)
    changes = _changes(shown)
    assert [b for _t, b in changes][:3] == ['music_vibe', 'music_groove', 'music_shades']
    assert [t for t, _b in changes][:2] == [8 + 30, 8 + 60]            # MUSIC_SCENE_HOLD_S
    assert all(b - a >= 30 for (a, _), (b, _) in zip(changes, changes[1:]))


def test_4010_scene_is_held_for_the_floor_when_a_track_change_falls_next_to_the_time_step():
    """The time step at 68 s (groove) and the next track at 71 s (its first scene is vibe) would flicker for 3 s."""
    d = awake(voice_timeout_s=1e6)
    d.on_music_state(_snap(track_id='a', dj={'enabled': True, 'bpm': 130.0, 'started_at': T0 + 8}), T0 + 8)
    shown = _scenes_over(d, 9, 62)                       # t = 9..70
    assert shown[-1] == (70, 'music_groove')
    d.on_music_state(_snap(track_id='b', dj={'enabled': True, 'bpm': 130.0, 'started_at': T0 + 71}), T0 + 71)
    shown += _scenes_over(d, 71, 40)                     # t = 71..110
    assert dict(shown)[72] == 'music_groove' and dict(shown)[83] == 'music_groove'
    assert dict(shown)[84] == 'music_vibe'               # held until 68 + MUSIC_SCENE_MIN_S
    changes = [t for t, _b in _changes(shown)]
    assert all(y - x >= 16 for x, y in zip(changes, changes[1:])), changes


def test_4010_snapshot_without_start_time_still_rotates_by_the_time_it_was_seen():
    d = awake(voice_timeout_s=1e6)
    d.on_music_state(_snap(dj={'enabled': True, 'bpm': 130.0}), T0 + 8)
    assert d.choose(T0 + 10)[0] == 'music_shades'
    assert d.choose(T0 + 8 + 31)[0] == 'music_vibe'


def test_4010_silence_forgets_the_set_so_the_next_music_starts_on_the_tempo_scene():
    d = awake(voice_timeout_s=1e6)
    for no in range(2):
        d.on_music_state(_snap(track_id=f'a:{no}', dj={'bpm': 130.0, 'started_at': T0 + 8 + no * 20}), T0 + 8 + no * 20)
    assert d.choose(T0 + 30)[0] == 'music_vibe'
    d.on_music_state(_snap(state='idle', track_id=None), T0 + 60)
    d.on_music_state(_snap(track_id='b:0', dj={'bpm': 130.0, 'started_at': T0 + 90}), T0 + 90)
    assert d.choose(T0 + 91)[0] == 'music_shades'


def test_music_idle_and_finished_track_and_bad_json():
    d = awake()
    d.on_music_state(_snap(stops_at=T0 + 9, dj={'bpm': 118}), T0 + 8)
    assert d.choose(T0 + 9.5)[0] == 'music_groove'
    assert d.choose(T0 + 10.5)[0] == 'idle_stare'          # stops_at + 1 s grace passed
    d.on_music_state(_snap(state='idle'), T0 + 11)
    assert d.choose(T0 + 11)[0] == 'idle_stare'
    assert not MusicTrack().on_state('not json')


def test_speech_wins_over_music():
    d = awake()
    d.on_music_state(_snap(dj={'bpm': 118}), T0 + 8)
    speech(d, STARTED, T0 + 8)
    assert d.choose(T0 + 8.1)[0] == 'talk'


def test_choir_uses_the_audible_clock_across_snapshots_and_after_the_last_sample():
    d = awake()
    start = T0 + 9
    snap = _snap(dj={'started_at': T0, 'bpm': 130, 'choir_at': start, 'choir_levels': '309'})
    d.on_music_state(snap, start - 1)
    assert d.choose(start - 0.25)[1].mouth_level == 0
    assert 0.1 < d.choose(start - 0.08)[1].mouth_level < 0.3              # вдох перед первой нотой
    first = d.choose(start + 0.02)[1].mouth_level
    gap = d.choose(start + 0.06)[1].mouth_level
    d.on_music_state(snap, start + 0.07)
    second = d.choose(start + 0.10)[1].mouth_level
    after = d.choose(start + 0.14)[1].mouth_level
    assert 0 < gap < first and second > first and after < second
    assert d.choose(start + 0.6)[1].mouth_level < 0.01


def test_choir_sings_with_the_vowels_of_the_song():
    """``dj.choir_vowels`` stands next to ``dj.choir_levels``: the same lips as in speech; an old record sings «а»."""
    start = T0 + 9
    width = {}
    for vowels in ('4' * 20, '5' * 20, None, 'x' * 20):
        d = awake()
        dj = {'bpm': 130, 'choir_at': start, 'choir_levels': '9' * 20, 'choir_vowels': vowels}
        d.on_music_state(_snap(dj=dj), start - 1)
        width[vowels] = [d.choose(start + 0.04 * i)[1].mouth_wide for i in range(15)][-1]
    assert width['4' * 20] < 0.1 and width['5' * 20] > 0.9
    assert width[None] == width['x' * 20] == pytest.approx(0.5, abs=0.01)


@pytest.mark.parametrize('levels,at', [
    ('', T0), ('1x3', T0), ('９', T0), ([9], T0), (None, T0), ('9', None), ('9', True), ('9', math.nan),
])
def test_invalid_choir_data_on_the_next_track_restores_ordinary_music(levels, at):
    d = awake()
    d.on_music_state(_snap(dj={'choir_levels': '99', 'choir_at': T0 + 8}), T0 + 8)
    assert d.choose(T0 + 8.04)[1].mouth_level > 0.5
    d.on_music_state(_snap(track_id='next', dj={'choir_levels': levels, 'choir_at': at}), T0 + 8.05)
    assert d.choose(T0 + 8.06)[1].mouth_level is None


@pytest.mark.parametrize('seconds,expected', [(1, 'music_groove'), (91, 'music_vibe')])
def test_next_track_without_idle_holds_only_the_scene_actually_shown_during_choir(seconds, expected):
    d = awake(voice_timeout_s=200)
    start = T0 + 8
    dj = {'bpm': 130, 'started_at': start, 'choir_at': start, 'choir_levels': '7' * (seconds * 25)}
    d.on_music_state(_snap(track_id='choir', dj=dj), start)
    for offset in range(seconds):
        assert d.choose(start + offset)[0] == 'music_groove'
    now = start + seconds
    d.on_music_state(_snap(track_id='next', dj={'bpm': 130, 'started_at': now}), now)
    name, ctx = d.choose(now)
    assert name == expected
    assert ctx.mouth_level is None


def test_choir_keeps_its_face_across_rotation_but_yields_to_speech_and_explicit_faces():
    d = awake(voice_timeout_s=100)
    start = T0 + 8
    d.on_music_state(_snap(dj={'bpm': 130, 'choir_at': start, 'choir_levels': '9' * 1800}), start)
    for offset in (0.1, 31, 61):
        key, ctx = d.choose(start + offset)
        assert key == 'music_groove' and ctx.mouth_level > 0.5
        assert ctx.face is None                                         # фон не лезет на губы, цвет вайба - можно
    d.apply_face({'eyes': 'wide'}, 1.0, start + 62)
    key, ctx = d.choose(start + 62)
    assert key == 'face_dsl' and ctx.mouth_level is None
    speech(d, STARTED, start + 63)
    assert d.choose(start + 63.1)[0] == 'talk'
    speech(d, FINISHED, start + 64)
    assert d.choose(start + 65)[1].mouth_level > 0.5
    d.on_music_state(_snap(state='idle'), start + 66)
    assert d.choose(start + 66)[0] == 'idle_stare'


def test_song_has_lips_for_the_voice_and_bars_for_the_instrumental_part():
    """Как в клипе: спел строку — рот стал эквалайзером, вступает голос — снова губы (#5542)."""
    d = awake(voice_timeout_s=1e6)
    start = T0 + 9
    vowels = '1' * 50 + '0' * 100 + '2' * 50
    dj = {'bpm': 118, 'started_at': start, 'choir_at': start, 'choir_levels': '7' * 200, 'choir_vowels': vowels}
    d.on_music_state(_snap(dj=dj), start - 1)
    sings = {round(t, 1): d.choose(start + t)[1].mouth_level is not None for t in (1.0, 2.6, 4.0, 5.4, 5.8, 7.0)}
    assert sings == {1.0: True, 2.6: True, 4.0: False, 5.4: False, 5.8: True, 7.0: True}
    assert all(d.choose(start + t)[0] == 'music_groove' for t in (1.0, 4.0, 7.0))


def test_lips_turn_into_bars_smoothly():
    from rob_box_animations.face.scene import FaceContext, Scene
    from rob_box_animations.face.states import SCENES

    scene, bands = Scene(SCENES['music_groove']), (0.9, 0.7, 0.5, 0.4, 0.4, 0.3, 0.3, 0.2)
    corner = [float(scene.frame(1 + i * 0.04, FaceContext(bpm=118, bands=bands, mouth_level=0.0 if i < 3 else None)).mouth[2, 0].max())
              for i in range(12)]
    assert corner[2] == 0.0 and corner[-1] > 3.0                      # у губ угол рта тёмный, у столбиков светится
    assert any(0.1 < v < corner[-1] - 0.1 for v in corner[3:8])       # между ними — переход, не скачок


def test_choir_opens_the_lips_by_the_note_and_rests_between_them():
    d = awake()
    start = T0 + 8
    d.on_music_state(_snap(dj={'choir_at': start, 'choir_levels': '0' * 5 + '3' * 8 + '0' * 12 + '9' * 8}), start - 1)
    d.tick(start - 1)  # входная волна уже прошла к первым нотам
    lit = [int((d.tick(start + i * 0.04).mouth[:, 12].max(axis=1) > 3).sum()) for i in range(33)]
    assert lit[0] == lit[18] == 1                                      # пауза: одна строка
    assert lit[23] == 2                                                # вдох перед следующей нотой
    assert 3 <= lit[9] <= 4 and lit[29] == 5                           # громкая нота открывает рот шире


def test_only_sustained_forte_closes_the_eyes_with_pleasure_then_opens_them():
    from rob_box_animations.face.scene import Scene
    from rob_box_animations.face.states import SCENES

    start = T0 + 8
    d = awake()
    levels = '9' * 7 + '6' + '78' * 10 + '0' * 8
    snap = _snap(dj={'choir_at': start, 'choir_levels': levels})
    d.on_music_state(snap, start)
    scene = Scene(SCENES['music_groove'])
    lids = []
    for i in range(len(levels)):
        ctx = d.choose(start + i * 0.04)[1]
        # Одинаковая фаза моргания и взгляда, без ударений и цвета вайба. Меняется только прищур.
        eye = scene.frame(0.3, replace(ctx, voice=VoiceNow(), tint=None)).eye_l
        lids.append(eye.sum())
    assert len(set(lids[:16])) == 1
    assert lids[15] > lids[18] > lids[22]
    assert lids[22] == lids[27]
    assert lids[27] < lids[30] < lids[-1] == lids[0]


def test_gaze_follows_doa_only_while_someone_speaks():
    g = GazeTrack(front_deg=0.0, ccw=True, hold_s=8.0)
    g.on_direction(40.0, 1.0)
    assert g.gaze(1.0) is None                      # TV noise has a DOA too
    g.on_vad(True, 1.1)
    assert g.gaze(1.1) == pytest.approx(40.0)
    g.on_direction(350.0, 1.2)
    assert g.gaze(1.2) == pytest.approx(-10.0)
    g.on_vad(False, 2.0)
    assert g.gaze(9.0) == pytest.approx(-10.0)      # looks at the last speaker a while
    assert g.gaze(10.5) is None
    flipped = GazeTrack(front_deg=90.0, ccw=False)
    flipped.on_vad(True, 0.0)
    flipped.on_direction(120.0, 0.0)
    assert flipped.gaze(0.0) == pytest.approx(-30.0)


def test_the_operators_head_leads_the_eyes_and_the_speaker_waits():
    g = GazeTrack()
    g.on_vad(True, 1.0)
    g.on_direction(-40.0, 1.0)
    g.lead(30.0, 10.0, 1.2)
    assert g.gaze(1.2) == pytest.approx(30.0) and g.led(1.2) == pytest.approx((30.0, 10.0))
    g.lead(50.0, -20.0, 1.4)
    assert 30.0 < g.gaze(1.46) < 50.0                   # between messages the eyes travel, not jump
    assert g.led(1.6) == pytest.approx((50.0, -20.0))
    assert g.led(3.0) is None                           # the helmet is off or the link is gone
    assert g.gaze(3.0) == pytest.approx(-40.0)


def test_behind_the_operators_head_the_pupils_have_no_life_of_their_own():
    from rob_box_animations.face.face import led_gaze
    from rob_box_animations.face.scene import FaceContext

    assert led_gaze(FaceContext(), 1.0, 0.5, 0.25) == (1.0, 0.5)
    assert led_gaze(FaceContext(gaze_deg=30.0), 1.0, 0.5, 0.25) == pytest.approx((1.35, 0.5))
    assert led_gaze(FaceContext(gaze_deg=30.0, gaze_up_deg=35.0), 1.0, 0.5, 0.25) == pytest.approx((1.1, -1.8))
    assert led_gaze(FaceContext(gaze_deg=-170.0, gaze_up_deg=-80.0), 1.0, 0.5) == pytest.approx((-2.2, 1.8))


def test_a_nod_of_the_operator_reaches_the_frame_in_every_scene_that_looks():
    for prepare in (lambda d: None, lambda d: d.request('listening', 8.0, T0 + 8.0), lambda d: d.set_silenced(True),
                    lambda d: speech(d, STARTED, T0 + 8.0), lambda d: d.apply_face({'eyes': 'open'}, 20.0, T0 + 8.0)):
        eyes = []
        for up in (30.0, -30.0):
            d = awake()
            prepare(d)
            d.on_head(0.0, up, T0 + 8.0)
            eyes.append(np.asarray(d.tick(T0 + 8.0).eye_l))
        assert not np.array_equal(*eyes), d.key


def test_the_face_neither_sleeps_nor_gets_bored_while_the_operator_is_in_the_helmet():
    d = awake(idle_bored_every_s=60.0)
    d.note_frame(True, T0 + 7.0)                         # nobody in front of the robot
    for s in range(8, 8 + 11 * 60):
        d.voice_seen(T0 + s)
        d.on_head(0.0, 0.0, T0 + s)
        assert d.choose(T0 + s)[0] == 'idle_stare', s


def test_idle_gets_bored_and_comes_back():
    d = awake(idle_bored_every_s=60.0)
    d.tick(T0 + 7.0)
    for s in range(8, 70):
        d.voice_seen(T0 + s)
        d.tick(T0 + s)
    assert d.key == 'idle_bored'
    for s in range(70, 85):
        d.voice_seen(T0 + s)
        d.tick(T0 + s)
    assert d.key == 'idle_stare'


def test_tick_crossfades_between_scenes():
    d = awake(crossfade_s=0.12)
    a = d.tick(T0 + 7.0)
    d.request('angry', 5.0, T0 + 7.0)
    mid = d.tick(T0 + 7.06)
    after = d.tick(T0 + 7.2)
    assert d.key == 'angry'
    assert d._prev is None
    assert mid.mouth.shape == a.mouth.shape == after.mouth.shape


def test_test_pattern_overrides_everything():
    d = FaceDirector(T0, test_pattern=True)
    f = d.tick(T0 + 100)
    assert d.key == 'test_pattern'
    assert np.asarray(f.mouth).sum() > 0


# -- тишина (#3984, решение Шифу 23.10): рот заклеен, пока в сессии сцена Silence -----------------------------------
def test_silence_shows_the_taped_mouth_instead_of_idle_and_ends_back_in_idle():
    d = awake()
    assert d.set_silenced(True) is True and d.set_silenced(True) is False
    assert d.silenced and d.choose(T0 + 9.0)[0] == 'taped_mouth'
    d.voice_seen(T0 + 399.0)
    assert d.choose(T0 + 400.0)[0] == 'taped_mouth'              # держится, пока Silence не снята (а не 8 с запроса)
    assert d.set_silenced(False) is True
    d.voice_seen(T0 + 400.5)
    assert d.choose(T0 + 401.0)[0] == 'idle_stare'


def test_entering_silence_takes_the_requested_scene_and_the_llm_scene_off():
    d = awake()
    d.request('listening', 8.0, T0 + 8.0)
    d.apply_face({'eyes': 'wide'}, 20.0, T0 + 8.0)
    assert d.choose(T0 + 8.5)[0] == 'face_dsl'
    d.set_silenced(True)
    assert d.choose(T0 + 8.6)[0] == 'taped_mouth'


def test_music_does_not_beat_the_taped_mouth():
    d = awake()
    d.set_silenced(True)
    d.on_music_state(json.dumps({'state': 'playing', 'dj': {'bpm': 118}}), T0 + 8.0)
    assert d.choose(T0 + 8.1)[0] == 'taped_mouth'


def test_taped_mouth_draws_tape_across_the_mouth_and_is_not_the_listening_face():
    from rob_box_animations.face.scene import Scene
    from rob_box_animations.face.states import SCENES

    taped, listening = Scene(SCENES['taped_mouth']).frame(1.0), Scene(SCENES['listening']).frame(1.0)
    lit = taped.mouth.sum(axis=2) > 0
    assert lit[1:4, 2:23].all() and not lit[4].any()             # полоса скотча на весь рот
    assert taped.mouth.max() <= 25 and taped.eye_l.max() <= 25   # уровни драйвера 0..25
    assert not np.array_equal(taped.mouth, listening.mouth)
