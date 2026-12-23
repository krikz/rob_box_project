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
