"""Motion, timing, inputs and control precedence for the second batch of #3780."""

import json

import numpy as np
import pytest

from rob_box_animations.face import effects as E
from rob_box_animations.face.dsl import DSL_SPEC
from rob_box_animations.face.face import FPS, IDLE_MA, SCENE_LIT_LIMIT_MA, Frame, frame_ma
from rob_box_animations.face.scene import FaceContext, Scene, finish
from rob_box_animations.face_director import FaceDirector
from rob_box_dialog import face_scene

NOW = 1_800_000_008.0


def awake():
    director = FaceDirector(NOW - 8)
    director.voice_seen(NOW)
    return director


@pytest.mark.parametrize("effect", ["shockwave", "flash", "sparkle", "wipe", "charge"])
def test_one_pulse_visits_every_panel_then_returns_the_scene(effect):
    blank = Frame()
    pulse = E.PULSES[effect]
    assert pulse(-1 / FPS, blank) is blank
    frames = [pulse(i / FPS, blank) for i in range(int(E.PULSE_S[effect] * FPS))]
    for panel in E.PANELS:
        assert any(getattr(f, panel).any() for f in frames), panel
    assert pulse(E.PULSE_S[effect], blank) is blank
    assert pulse(8.3, blank) is blank
    assert not E.CANVAS.flat(blank).any()


def test_wave_starts_in_the_mouth_and_wipe_follows_panel_order():
    start = E.PULSES["shockwave"](0.0, Frame())
    assert start.mouth[2, 12].max() == 25
    assert not start.eye_l.any() and not start.rear_r.any()
    frames = [E.PULSES["wipe"](i / FPS, Frame()) for i in range(FPS)]
    first = [next(i for i, f in enumerate(frames) if getattr(f, panel).any()) for panel in E.PANELS]
    assert first == sorted(set(first))


def test_white_flash_over_heavy_features_and_snow_keeps_the_current_budget():
    ctx = FaceContext(face=dict(eyes="wide", mouth="teeth", rear="party", bg="snow", fx="flash"))
    scene = Scene(DSL_SPEC)
    frames = [scene.frame(E.PULSE_LEAD_S + i / FPS, ctx) for i in range(8)]
    assert (E.CANVAS.flat(frames[0]) == 9).all()
    assert max(frame_ma(f) - IDLE_MA for f in frames) < SCENE_LIT_LIMIT_MA


def test_pixelation_keeps_a_centred_pupil_visible():
    eye = Scene(DSL_SPEC).frame(0, FaceContext(face={"feat": "pixel_eyes"}, gaze_deg=0)).eye_l
    assert eye.any() and not eye[3:5, 3:5].any()


def test_charge_rises_and_equalizer_respects_silent_speech_on_all_panels():
    early = E.PULSES["charge"](0.24, Frame())
    for panel in early.panels().values():
        assert panel[-1].any() and not panel[0].any()
    for volume in (0.0, 1.0):
        ctx = FaceContext(face={"bg": "equalizer"}, mouth_level=volume, beat_phase=0.25)
        for panel in finish(Frame(), 0.1, ctx).panels().values():
            assert bool(panel[-1].any()) == bool(volume)


@pytest.mark.parametrize("feat", ["pixel_eyes", "spiral_eyes", "star_eyes", "heart_eyes", "dollar_eyes", "tear"])
def test_feature_leaves_the_speaking_mouth_and_rear_alone(feat):
    f = Frame()
    f.eye_l[0, 0] = (20, 12, 4)
    f.mouth[2, 12] = (0, 20, 5)
    before = {p: a.copy() for p, a in f.panels().items()}
    E.features(f, 0.6, {"feat": feat})
    for key in ("mouth", "rear_l", "rear_r"):
        np.testing.assert_array_equal(getattr(f, key), before[key])
    assert not np.array_equal(f.eye_l, before["eye_l"])
    if feat == "pixel_eyes":
        assert (f.eye_l[:2, :2] == (5, 3, 1)).all()
    if feat == "tear":
        np.testing.assert_array_equal(f.eye_r, before["eye_r"])


def test_track_phase_drives_the_heartbeat_inside_an_overlay():
    d = awake()
    snap = {"state": "playing", "track_id": "test", "dj": {"bpm": 120, "started_at": NOW - 2}}
    assert d.on_music_state(json.dumps(snap), NOW)
    d.apply_face({"bg": "heartbeat"}, 3, NOW)
    levels = []
    for offset in (0.05, 0.36, 0.55):
        _, ctx = d.choose(NOW + offset)
        assert ctx.beat_phase == pytest.approx((2 + offset) * 2)
        levels.append(finish(Frame(), offset, ctx).rear_l.max())
    assert levels[0] == pytest.approx(levels[2])
    assert levels[0] > 4 * levels[1]


@pytest.mark.parametrize("bpm, bg", [(90, "plasma"), (115, "rainbow"), (130, "fire")])
def test_music_background_obeys_manual_overrides(bpm, bg):
    d = awake()
    snap = {"state": "playing", "track_id": "test", "dj": {"bpm": bpm, "started_at": NOW}}
    assert d.on_music_state(json.dumps(snap), NOW)
    assert d.choose(NOW + 0.5)[1].face == {"bg": bg}
    d.apply_face({"bg": "none"}, 1, NOW + 1)
    assert d.choose(NOW + 1.5)[1].face == {"bg": "none"}
    assert d.choose(NOW + 2.5)[1].face == {"bg": bg}
    assert d.set_rear("party", 2, NOW + 3)
    assert d.choose(NOW + 3.5)[1].face is None


@pytest.mark.parametrize("value, pulse, style", [("praise", "sparkle", "fire"), ("blame", "glitch", "glitch")])
def test_structured_feedback_survives_validation_and_explicit_fx_wins(value, pulse, style):
    d = awake()
    face, why = face_scene.validate({"feedback": value})
    assert not why
    d.apply_face(face.slots(), 1, NOW)
    assert d.choose(NOW + 0.2)[1].face["fx"] == pulse
    assert d.vibe.at(NOW + 1.5).style == style
    d.apply_face({"feedback": value, "fx": "wipe"}, 1, NOW + 2)
    assert d.choose(NOW + 2.5)[1].face["fx"] == "wipe"
