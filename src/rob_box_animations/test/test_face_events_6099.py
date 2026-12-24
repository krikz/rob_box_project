"""Эффекты лица по событиям (#6099, шаг 4): импульс входа в сцену и загрузка на долгом раздумье ставит код."""

import json

import pytest
from rob_box_animations.face import effects as E
from rob_box_animations.face.dsl import DSL_KEY
from rob_box_animations.face.face import FPS, IDLE_MA, SCENE_LIT_LIMIT_MA, frame_ma
from rob_box_animations.face.scene import FaceContext
from rob_box_animations.face.states import SCENES
from rob_box_animations.face_director import FaceDirector
from rob_box_animations.face_events import ENTRY_FX, LONG_THINKING, LONG_THINKING_S, PULSE_GAP_S, EntryPulses, dressed
from rob_box_dialog.knowledge import FACE_SCENE_SLOTS, MUSIC_SCENES

T0 = 1_800_000_000.0


def awake(**kw):
    """Директор после стартового пробуждения и час его работы: ``(директор, часы)``. Темы обстановки выключены."""
    director = FaceDirector(T0, themes=False, **kw)
    now = T0 + SCENES["wakeup"].period + 1.0
    show(director, now)
    assert director.key == "idle_stare"
    return director, now + 1.0


def show(director, now):
    """Кадр в момент ``now``: (сцена, слоты эффектов, сам кадр)."""
    director.voice_seen(now)
    frame = director.tick(now)
    return director.key, dict(director._cur[2].face or {}), frame


def play_music(director, now, bpm=120):
    director.on_music_state(
        json.dumps({"state": "playing", "track_id": "t1", "dj": {"bpm": bpm, "started_at": now}}), now
    )


def test_every_event_is_a_real_scene_with_an_effect_the_face_can_draw():
    assert set(ENTRY_FX) <= set(SCENES) and set(MUSIC_SCENES) <= set(ENTRY_FX)
    assert set(ENTRY_FX.values()) <= set(E.PULSES) & set(FACE_SCENE_SLOTS["fx"])
    assert LONG_THINKING["feat"] in E.FEATURES and LONG_THINKING["bg"] in E.BACKGROUNDS


def test_waking_up_lights_the_boards_one_by_one():
    director = FaceDirector(T0, themes=False)
    key, slots, _ = show(director, T0)
    assert (key, slots) == ("wakeup", {"fx": "boot"})
    _, _, early = show(director, T0 + 0.4)
    assert not early.rear_l.any() and not early.rear_r.any()  # до задних плат загрузка ещё не дошла
    _, _, late = show(director, T0 + 2.0)
    assert late.rear_l.any() and late.rear_r.any()


def test_music_scene_starts_with_a_wave_and_a_quick_return_does_not_repeat_it():
    director, now = awake()
    play_music(director, now)
    key, slots, _ = show(director, now)
    assert key in MUSIC_SCENES and slots["fx"] == "shockwave"
    director.request("wink", 1.0, now + 3.0)  # подмигнул посреди трека
    assert show(director, now + 3.0)[0] == "wink"
    key, slots, _ = show(director, now + 5.0)
    assert key in MUSIC_SCENES and "fx" not in slots
    director.request("wink", 1.0, now + PULSE_GAP_S)
    show(director, now + PULSE_GAP_S)
    key, slots, _ = show(director, now + PULSE_GAP_S + 2.0)
    assert key in MUSIC_SCENES and slots["fx"] == "shockwave"


def test_final_frames_of_a_song_do_not_spend_the_next_songs_wave():
    """24.12: 119 мс между ротацией «Ёлочки» и idle, волна пропадала и на входе Jingle Bells."""
    director, now = awake()
    dj = {"bpm": 100, "started_at": now, "length_s": 60.0}
    director.on_music_state(json.dumps({"state": "playing", "track_id": "tree", "dj": dj}), now)
    assert show(director, now + 4.831)[0] == "music_groove"
    assert show(director, now + 30.032)[0] == "music_shades"
    assert show(director, now + 60.032)[0] == "music_shades"
    director.on_music_state('{"state":"idle"}', now + 60.115)
    assert show(director, now + 60.151)[0] == "idle_stare"

    start = now + 63.246
    dj = {"bpm": 104, "started_at": start, "length_s": 64.6}
    director.on_music_state(json.dumps({"state": "playing", "track_id": "bells", "dj": dj}), start)
    key, slots, _ = show(director, now + 66.997)
    assert key == "music_groove" and slots["fx"] == "shockwave"
    assert show(director, start + 30.026)[0] == "music_shades"
    assert show(director, start + 60.026)[0] == "music_vibe"


@pytest.mark.parametrize("remaining,expected", [(0.01, "music_groove"), (1.0, "music_shades")])
def test_music_rotation_needs_time_for_the_whole_pulse_but_keeps_the_beat(remaining, expected):
    director, now = awake()
    snap = {"state": "playing", "dj": {"bpm": 100, "started_at": now}, "stops_at": now + 30 + remaining}
    director.on_music_state(json.dumps(snap), now)
    assert show(director, now)[0] == "music_groove"
    assert director.music.scene(now + 30) == (expected, 100, 50)
    assert director.music.scene(snap["stops_at"] + 1.1) is None


def test_music_first_scene_and_looping_tracks_are_not_trimmed_at_form_end():
    director, now = awake()
    snap = {"state": "playing", "dj": {"bpm": 100, "started_at": now, "length_s": 0.5}}
    director.on_music_state(json.dumps(snap), now)
    assert show(director, now)[0] == "music_groove"
    del snap["dj"]["length_s"]
    snap["form_ends_at"] = now + 30.1
    director.on_music_state(json.dumps(snap), now)
    assert show(director, now + 30)[0] == "music_shades"


def test_short_new_track_can_change_the_scene_without_an_idle_gap():
    director, now = awake()
    play_music(director, now)
    assert show(director, now)[0] == "music_groove"
    dj = {"bpm": 120, "started_at": now + 20, "length_s": 0.5}
    director.on_music_state(json.dumps({"state": "playing", "track_id": "t2", "dj": dj}), now + 20)
    assert show(director, now + 20)[0] == "music_shades"


def test_new_track_that_keeps_the_same_scene_still_skips_a_last_frame_rotation():
    director, now = awake()
    play_music(director, now, bpm=130)
    assert show(director, now)[0] == "music_shades"
    dj = {"bpm": 120, "started_at": now + 20, "length_s": 30.1}
    director.on_music_state(json.dumps({"state": "playing", "track_id": "t2", "dj": dj}), now + 20)
    assert show(director, now + 20)[0] == "music_shades"
    assert show(director, now + 50)[0] == "music_shades"


def test_the_gap_is_counted_for_every_pulse_apart():
    pulses = EntryPulses()
    assert pulses.enter("happy", T0) == "sparkle"
    assert pulses.enter("victory", T0 + 1.0) == ""  # те же искры
    assert pulses.enter("error", T0 + 2.0) == "glitch"
    assert pulses.enter("idle_stare", T0 + 3.0) == ""


@pytest.mark.parametrize("scene", [name for name, spec in SCENES.items() if spec.group == "thinking"])
def test_long_thinking_becomes_a_loading_face(scene):
    director, now = awake()
    director.request(scene, 20.0, now)
    show(director, now)
    assert show(director, now + LONG_THINKING_S - 0.1)[:2] == (scene, {})
    assert show(director, now + LONG_THINKING_S + 0.1)[:2] == (scene, dict(LONG_THINKING))
    director.request(scene, 20.0, now + 5.0)  # та же стадия хода прислана ещё раз — ожидание не начинается заново
    assert show(director, now + 5.1)[:2] == (scene, dict(LONG_THINKING))


def test_long_thinking_keeps_the_chosen_rear_lights():
    director, now = awake(rear_theme="hazard")
    director.request("thinking_teeth", 20.0, now)
    show(director, now)
    _, slots, frame = show(director, now + LONG_THINKING_S + 0.1)
    assert slots == {"feat": LONG_THINKING["feat"]}
    assert frame.rear_l.any()


def test_a_slot_of_the_model_or_of_the_theme_is_stronger():
    theme = FaceContext(face={"bg": "snow"})
    assert dressed("thinking_teeth", theme, LONG_THINKING_S, "").face == {"feat": LONG_THINKING["feat"], "bg": "snow"}
    assert dressed(MUSIC_SCENES[0], theme, 0.0, "shockwave").face == {"fx": "shockwave", "bg": "snow"}
    model = FaceContext(face={"eyes": "happy", "fx": "slash"})
    assert dressed(DSL_KEY, model, LONG_THINKING_S, "boot") is model


@pytest.mark.parametrize("scene", sorted(set(ENTRY_FX) | {"thinking_teeth", "thinking_orbit"}))
def test_effects_stay_in_the_current_budget(scene):
    director, now = awake()
    director.request(scene, 20.0, now)
    lit = [frame_ma(show(director, now + i / FPS)[2]) - IDLE_MA for i in range(int(6.0 * FPS))]
    assert max(lit) < SCENE_LIT_LIMIT_MA, max(lit)
