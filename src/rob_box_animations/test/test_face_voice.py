"""A voice the face knows ahead: lips without a delay, phrases, accents and the eyes that play them.

Шифу, 29.12.2026, с камерой напротив лица: «намутить, чтоб лицо было максимально живым и синхронным звуку».
"""

from __future__ import annotations

import math
import random
from dataclasses import replace

import numpy as np
import pytest

from rob_box_animations.face.dsl import DSL_SPEC
from rob_box_animations.face.face import Eye, draw_eye
from rob_box_animations.face.scene import FaceContext, Scene
from rob_box_animations.face.states import SCENES
from rob_box_animations.face.talk import LID, Acting, imagined_voice
from rob_box_animations.face.voice import REST_WIDE, VoiceLine, VoiceNow
from rob_box_animations.face_director import FaceDirector

T0 = 1_800_000_000.0                       # a December afternoon would bring snow; this moment is January
STEP = 0.04


def line(*pieces, begin=0.0, **options) -> VoiceLine:
    """Windows of 40 ms: pieces are (seconds, loudness, vowel hint)."""
    share, hint = [], []
    for seconds, loud, vowel in pieces:
        count = round(seconds / STEP)
        share += [loud] * count
        hint += [vowel] * count
    return VoiceLine(begin + (np.arange(len(share)) + 0.5) * STEP, share, hint, **options)


def opened(voice: VoiceLine, *moments):
    return [voice.lips(moment)[0] for moment in moments]


# ---------------------------------------------------------------- lips
def test_lips_do_not_drag_behind_the_voice():
    """Syllables of 160 ms with gaps of 80 ms: the openness goes with the loudness window by window, not after it."""
    syllables = [(0.16, 1.0, 1), (0.08, 0.2, 1)] * 10
    voice = line(*syllables)
    at = np.arange(0.4, 2.0, 0.01)
    mouth = np.array(opened(voice, *at))
    loud = np.where((at % 0.24) < 0.16, 1.0, 0.2)

    def alike(shift):
        moved = np.interp(at + shift, at, mouth)[10:-10]
        return np.corrcoef(moved, loud[10:-10])[0, 1]

    best = max(np.arange(-0.08, 0.081, 0.01), key=alike)
    assert abs(best) <= 0.011
    assert mouth.max() > 0.9 and mouth.min() < 0.6                      # every syllable is seen


def test_mouth_begins_to_open_a_moment_before_the_sound_and_is_shut_right_after_it():
    voice = line((0.4, 1.0, 1), (0.4, 0.0, 0), (0.4, 1.0, 1), begin=5.0)
    assert opened(voice, 5.6)[0] == pytest.approx(0.0, abs=0.2)
    assert 0.0 < opened(voice, 5.79)[0]                                  # a breath and the first vowel
    assert opened(voice, 6.24)[0] < 0.25 and opened(voice, 6.3)[0] == 0.0


def test_shut_lips_are_already_on_the_way_to_the_next_vowel():
    """«у-м-и»: the closed line stretches while it is still closed."""
    voice = line((0.2, 1.0, 4), (0.16, 0.8, 6), (0.2, 1.0, 5))
    widths = [voice.lips(moment)[1] for moment in (0.10, 0.22, 0.30, 0.44)]
    assert widths == sorted(widths) and widths[0] < 0.1 and widths[-1] > 0.9
    assert max(opened(voice, 0.22, 0.26, 0.30, 0.34)) < 1e-6


def test_lips_let_the_vowel_go_between_two_syllables():
    """«секунду, думаю»: слоги на одной «у» — это слоги, а не одна трубочка на полсекунды; протяжную «у» губы держат."""
    voice = line(*[(0.12, 1.0, 4), (0.08, 0.35, 4)] * 6)
    vowels, dips = (0.46, 0.66), (0.54, 0.74)
    assert max(opened(voice, *dips)) < 0.8 * min(opened(voice, *vowels))
    narrow, spread = ([voice.lips(at - VoiceLine.LEAN_S)[1] for at in moments] for moments in (vowels, dips))
    assert max(narrow) < 0.1 < 0.3 < min(spread)
    held = line((1.2, 1.0, 4))
    poses = np.array([held.lips(at) for at in np.arange(0.2, 1.0, 0.03)])
    assert np.ptp(poses, axis=0) == pytest.approx([0.0, 0.0], abs=1e-9)


def test_a_breath_before_a_phrase_only_after_a_real_pause():
    after_pause = line((0.4, 1.0, 1), (0.8, 0.0, 0), (0.4, 1.0, 1))
    assert max(opened(after_pause, 1.04, 1.08, 1.12)) > 0.15
    between_words = line((0.4, 1.0, 1), (0.24, 0.0, 0), (0.4, 1.0, 1))
    assert opened(between_words, 0.52)[0] == pytest.approx(0.0, abs=1e-6)


@pytest.mark.parametrize('hints', [[9, 9, 9], [-1, 0, 7]])
def test_unknown_vowels_speak_with_a(hints):
    voice = VoiceLine([0.02, 0.06, 0.10], [1.0, 1.0, 1.0], hints)
    assert voice.lips(0.06)[0] > 0.9


def test_an_empty_or_a_silent_line_is_a_mouth_at_rest():
    for voice in (VoiceLine((), (), ()), line((1.0, 0.0, 0)), line((1.0, 0.05, 1))):
        assert voice.lips(0.5) == (0.0, REST_WIDE)
        assert voice.phrases == [] and voice.moment(0.5) == VoiceNow()


# ---------------------------------------------------------------- phrases and accents
def test_phrases_are_parted_by_pauses_and_the_strongest_syllable_is_accented():
    word = [(0.12, 0.6, 1), (0.04, 0.2, 1), (0.12, 1.0, 1), (0.04, 0.2, 1), (0.12, 0.6, 1)]
    voice = line(*word, (0.4, 0.0, 0), *word, begin=10.0)
    first, second = voice.phrases
    assert (first.begin, first.end) == pytest.approx((10.0, 10.44))
    assert second.begin == pytest.approx(10.84)
    assert first.stresses == pytest.approx((10.22,), abs=0.04) and len(second.stresses) == 1
    assert voice.moment(10.22).stress == 1.0 and voice.moment(10.7).stress == 0.0


def test_accents_of_a_long_phrase_are_apart():
    syllables = [(0.12, 1.0 if n % 3 == 1 else 0.6, 1) if part == 0 else (0.06, 0.2, 1) for n in range(20) for part in (0, 1)]
    (phrase,) = line(*syllables).phrases
    assert len(phrase.stresses) >= 4
    assert min(np.diff(phrase.stresses)) >= VoiceLine.STRESS_APART_S - 1e-6


def test_moment_tells_what_is_coming_what_sounds_and_what_has_ended():
    voice = line((0.4, 1.0, 1), (0.8, 0.0, 0), (0.4, 1.0, 1), begin=1.0)
    assert voice.moment(0.5) == VoiceNow()
    assert voice.moment(0.8).began == pytest.approx(-0.2)
    now = voice.moment(1.7)
    assert now.began == pytest.approx(0.7) and now.ended == pytest.approx(0.3)
    now = voice.moment(2.0)
    assert now.began == pytest.approx(-0.2) and now.ended == pytest.approx(0.6)
    assert voice.moment(2.3).ended == pytest.approx(0.9)                # the phrase that sounds has not ended


# ---------------------------------------------------------------- acting
def played(voice: VoiceLine, seconds: float, seed: int = 1, fps: int = 50):
    actor = Acting(random.Random(seed), seconds)
    eyes = []
    for n in range(int(seconds * fps)):
        t = n / fps
        eyes.append((t, actor.eye(t, voice.moment(t), voice.lips(t)[0], Eye(top=LID))))
    return eyes


def blinks(eyes):
    shut = [t for t, eye in eyes if eye.top > 5.0]
    return [t for n, t in enumerate(shut) if n == 0 or t - shut[n - 1] > 0.1]


def test_eyes_blink_when_a_phrase_is_over_and_not_after_every_short_one():
    phrases = [(1.6, 1.0, 1), (0.5, 0.0, 0)] * 6
    voice = line((0.4, 0.0, 0), *phrases)
    ends = [phrase.end for phrase in voice.phrases]
    for seed in range(5):
        for at in blinks(played(voice, 12.5, seed)):
            assert min(abs(at - end) for end in ends) < 0.2, (seed, at)
    short = line((0.4, 0.0, 0), *[(0.3, 1.0, 1), (0.3, 0.0, 0)] * 20)
    assert min(np.diff(blinks(played(short, 12.0)))) > Acting.BLINK_APART_S


def test_a_long_phrase_does_not_leave_the_eyes_staring():
    voice = line(*[(0.2, 1.0, 1), (0.04, 0.0, 0)] * 60)
    assert len(voice.phrases) == 1
    moments = [-1.0, *blinks(played(voice, 14.0))]
    assert len(moments) > 2 and max(np.diff(moments)) < Acting.BLINK_OVERDUE_S + 2.0


def test_lids_fly_up_on_the_accent():
    voice = line((0.4, 0.4, 1), (0.16, 1.0, 1), (0.6, 0.4, 1))
    (accent,) = voice.phrases[0].stresses
    lids = {round(t, 2): eye.top for t, eye in played(voice, 1.0)}
    assert lids[round(accent, 2)] == 0.0 and lids[0.1] == pytest.approx(LID)


def middle_row(eye: Eye) -> float:
    """Where the light of the eye is, in rows from the top."""
    panel = np.zeros((8, 8, 3))
    draw_eye(panel, eye, 'l')
    light = panel.max(axis=2).sum(axis=1)
    return float((light * np.arange(8)).sum() / light.sum())


def test_a_smiling_eye_jumps_on_the_accent():
    """Дуге «^» взлетать нечем: век у неё нет. Она подпрыгивает сама, спящая «︶» и открытый глаз — нет."""
    voice = line((0.4, 0.4, 1), (0.16, 1.0, 1), (0.6, 0.4, 1))
    (accent,) = voice.phrases[0].stresses
    lifts = {round(t, 2): eye.lift for t, eye in played(voice, 1.0)}
    assert lifts[round(accent, 2)] == 1.0 and lifts[0.1] == 0.0
    assert middle_row(Eye(arc=1.0, lift=1.0)) == pytest.approx(middle_row(Eye(arc=1.0)) - 1.0, abs=0.15)
    for still in (Eye(), Eye(arc=-1.0)):
        assert middle_row(replace(still, lift=1.0)) == middle_row(still)


@pytest.mark.parametrize('eyes', ['smile', 'half', 'open'])
def test_eyes_of_a_scene_play_the_voice_too(eyes):
    """Сцена, заданная моделью, говорит тем же голосом: на ударении глаза идут вверх, без него — как нарисованы."""
    slots = {'eyes': eyes, 'blink': 'none'}

    def light(**live):
        return Scene(DSL_SPEC).raw(1.0, FaceContext(face=slots, **live)).eye_l

    calm = light(mouth_level=0.5, voice=VoiceNow(began=0.4))
    accent = light(mouth_level=0.5, voice=VoiceNow(began=0.4, stress=1.0))
    assert np.array_equal(calm, light())
    assert accent[:3].sum() > calm[:3].sum() if eyes != 'open' else not np.array_equal(accent, calm)


def test_some_phrases_begin_with_a_glance_aside_and_the_eyes_come_back():
    voice = line((0.5, 0.0, 0), *[(1.5, 1.0, 1), (0.5, 0.0, 0)] * 10)
    eyes = played(voice, 20.0)
    aside = [t for t, eye in eyes if abs(eye.gx) > 1.2]
    assert aside, 'never looks away'
    starts = [t for n, t in enumerate(aside) if n == 0 or t - aside[n - 1] > 0.1]
    assert len(starts) < 10                                              # not before every phrase
    for t in starts:
        assert min(abs(t - phrase.begin) for phrase in voice.phrases) < 0.4
    assert len(aside) < 0.35 * len(eyes)                                 # most of the time it looks at the listener


def test_preview_speaks_with_the_same_machinery():
    voice = imagined_voice(random.Random(6), 10.0)
    assert len(voice.phrases) >= 2 and all(phrase.stresses for phrase in voice.phrases)
    assert SCENES['talk'].period == 10.0


# ---------------------------------------------------------------- the face
def silent_face(at: float, **options) -> FaceDirector:
    d = FaceDirector(at - 40.0, **options)
    for n in range(41):                                                  # the theme of the day has come up
        d.voice_seen(at - 40.0 + n)
        d.tick(at - 40.0 + n)
    return d


def talking_face(at: float, **options) -> FaceDirector:
    d = silent_face(at, **options)
    d.on_envelope('s1', at, 40, [0.5] * 50, [1] * 50, at)
    return d


DECEMBER = 1_798_560_000.0                 # 29.12.2026 19:00 МСК


def test_the_face_speaks_in_the_colour_it_was_silent_in():
    """Снято камерой 29.12: в покое лицо синее со снегом, на каждом слове вспыхивало белым и гасло обратно."""
    d = silent_face(DECEMBER)
    key, silent = d.choose(DECEMBER)
    d.on_envelope('s1', DECEMBER, 40, [0.5] * 50, [1] * 50, DECEMBER)
    talk, speaking = d.choose(DECEMBER + 0.2)
    assert (key, talk) == ('idle_stare', 'talk')
    assert silent.tint_slot == speaking.tint_slot == 'cold' and speaking.face == {'bg': 'snow'}
    d.request('listening', 5.0, DECEMBER + 3.0)
    assert d.choose(DECEMBER + 3.5)[1].tint_slot == 'cold'
    d.request('thinking', 5.0, DECEMBER + 4.0)
    thinking = d.choose(DECEMBER + 4.5)[1]
    assert thinking.tint_slot == 'cold' and thinking.face is None        # фон долгого раздумья свой


def test_snow_does_not_fall_on_a_speaking_mouth():
    d = talking_face(DECEMBER)
    for n in range(40):
        lit = d.tick(DECEMBER + 0.2 + n * 0.04).mouth.max(axis=2) > 0
        assert n < 4 or not lit[:, :3].any() and not lit[:, -3:].any(), n    # первые кадры — переход из покоя
    assert any(d.tick(DECEMBER + 4.0 + n * 0.04).mouth[:, :3].any() for n in range(40))


def test_a_scene_with_a_background_speaks_on_black_too():
    """Марафон 29.12, камера: «праздник» с радугой за губами — цветная таблетка, слогов не видно."""
    d = talking_face(T0)
    d.apply_face({'eyes': 'half', 'bg': 'rainbow'}, 15.0, T0 + 0.1)
    d.on_envelope('s2', T0 + 0.2, 40, [0.5] * 50, [1] * 50, T0 + 0.2)
    key, ctx = d.choose(T0 + 1.0)
    assert key == 'face_dsl' and ctx.clear_mouth and ctx.voice.began > 0
    for n in range(10):
        frame = d.tick(T0 + 1.0 + n * 0.04)
        assert n < 4 or not frame.mouth[:, :2].any() and frame.eye_l.any() and frame.rear_l.any(), n
    silent = [d.tick(T0 + 6.0 + n * 0.04) for n in range(10)][-1]
    assert not d.choose(T0 + 6.4)[1].clear_mouth and silent.mouth[:, :2].any()      # договорил — радуга вернулась


def test_an_emotion_keeps_its_own_colours_while_speaking():
    d = talking_face(DECEMBER)
    d.request('angry', 5.0, DECEMBER + 0.1)
    key, ctx = d.choose(DECEMBER + 0.2)
    assert key == 'talk' and ctx.mood == 'angry' and ctx.tint is None


def test_the_voice_is_read_ahead_by_the_way_of_a_frame_to_the_leds():
    plain, ahead = talking_face(T0), talking_face(T0, lead_s=0.06)
    for d in (plain, ahead):
        d.on_envelope('s2', T0 + 3.0, 40, [0.0] * 5 + [0.5] * 20 + [0.0] * 5, [1] * 30, T0 + 2.0)
    for moment in np.arange(3.1, 4.2, 0.03):
        assert ahead.choose(T0 + moment)[1].mouth_level == pytest.approx(plain.mouth.pose(T0 + moment + 0.06)[0])


def test_loudness_is_counted_from_the_whole_reply_not_from_its_piece():
    """A quiet last piece of a stream does not open the mouth as wide as a loud one."""
    d = talking_face(T0)
    d.mouth.cancel()
    d.on_envelope('s', T0 + 5.0, 40, [0.5] * 25, [1] * 25, T0 + 5.0)
    d.on_envelope('s', T0 + 6.0, 40, [0.1] * 25, [1] * 25, T0 + 5.2)
    assert d.mouth.pose(T0 + 5.5)[0] == pytest.approx(1.0)
    assert 0.2 < d.mouth.pose(T0 + 6.5)[0] < 0.6
    assert math.isinf(d.mouth.voice(T0 + 20.0).began) is False
