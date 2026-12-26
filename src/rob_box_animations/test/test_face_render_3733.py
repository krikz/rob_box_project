"""#3733: the fast renderers draw the same picture as the plain per-LED formulas, a later «speed-up» cannot shift a shade.

The references of the eyes and the mouth are the formulas of the «Весна» clip (Шифу, 26.12.2026: the same effects on the
robot), written one LED at a time; ``shapes`` counts whole boards at once and must give the same light. ``rear.disco`` and
``effects.under`` are held byte for byte by the loops they replaced.
"""

from __future__ import annotations

import math
import types

import numpy as np
import pytest

from rob_box_animations.face import effects as E
from rob_box_animations.face import shapes as S
from led_matrix_effects import lamps as R
from rob_box_animations.face.face import (EYE, TONGUE, Eye, Frame, Mouth, col, draw_bars, draw_eye, draw_mouth, frame_ma,
                                          to_wire, wire_ma)
from rob_box_animations.face.scene import FaceContext, Scene
from rob_box_animations.face.states import SCENES
from rob_box_animations.face_node import PanelPublisher


def smooth(a, b, x):
    t = min(max((x - a) / (b - a), 0.0), 1.0)
    return t * t * (3 - 2 * t)


def share(x):
    return min(max(x, 0.0), 1.0)


def per_led(rows, cols, light):
    """One LED at a time: ``light(x, y, column, row)`` in -1..1 coordinates, y up."""
    return np.array([[light((c - (cols - 1) / 2) / (cols / 2), ((rows - 1) / 2 - r) / (rows / 2), c, r)
                      for c in range(cols)] for r in range(rows)])


def ref_eyeball(top, slant, bot, bot_arc, gx, gy, pupil, side):
    inner = 1 if side == 'l' else -1
    outer_r, inner_r = {1: (0.46, 0.28), 2: (0.56, 0.36), 3: (0.70, 0.50)}.get(pupil, (1.0, 0.0))

    def light(x, y, column, row):
        r = math.hypot(x, y)
        ball = smooth(1.02, 0.86, (abs(x) ** 2.6 + abs(y) ** 2.6) ** (1 / 2.6)) * (0.82 + 0.18 * r)
        u = (column - 3.5) / 3.5 * inner
        upper = top + slant * (u + 1) * 1.1 - slant * 0.6
        lower = bot - bot_arc * (1 - u * u)
        value = ball * (1 - max(share(upper - row), share(row - lower)))
        if not pupil:
            return value
        px, py = min(max(gx * 0.2, -0.46), 0.46), min(max(-gy * 0.2, -0.46), 0.46)
        hole = smooth(outer_r, inner_r, math.hypot(x - px, y - py))
        glint = smooth(0.22, 0.08, math.hypot(x - px - 0.13, y - py - 0.13)) if pupil > 1 else 0.0
        return value * (1 - hole * (1 - glint))
    return per_led(8, 8, light)


EYES = [
    dict(), dict(top=1.75, slant=-0.625, gx=1.625, gy=-1.625), dict(bot=6.25, bot_arc=3.375, gy=-1), dict(top=2.625, slant=-2.0, gy=1),
    dict(top=1.625, slant=2.25), dict(top=3.125, bot=4.0, bot_arc=0.375), dict(pupil=1), dict(pupil=3, gx=-2.5), dict(pupil=0),
]


@pytest.mark.parametrize('side', ['l', 'r'])
@pytest.mark.parametrize('given', EYES)
def test_eye_is_the_formula_of_the_clip_at_every_led(given, side):
    e = Eye(**given)
    arr = np.zeros((8, 8, 3))
    draw_eye(arr, e, side)
    want = ref_eyeball(e.top, e.slant, e.bot, e.bot_arc, e.gx, e.gy, e.pupil, side)
    assert np.allclose(arr, want[..., None] * EYE, atol=1e-9)


@pytest.mark.parametrize('up', [1.0, -1.0])
def test_closed_eye_is_an_arc(up):
    want = per_led(8, 8, lambda x, y, c, r: smooth(0.3, 0.1, abs(y - up * (0.32 - 0.62 * x * x) + 0.12)) * smooth(1.02, 0.86, abs(x)))
    assert np.allclose(S.eye_arc(up), want, atol=1e-12)


def test_heart_flower_and_squeezed_eyes_are_the_formulas_of_the_clip():
    def heart(x, y, _c, _r):
        px, py = x / 0.98, y / 0.98 + 0.12
        k = py - math.sqrt(abs(px)) * 0.62
        d = px * px * 1.05 + k * k * 1.25
        return smooth(0.86, 0.6, d) * (0.75 + 0.25 * smooth(0.6, 0, d))

    def flower(x, y, _c, _r):
        r, a = math.hypot(x, y), math.atan2(y, x) + 0.7
        reach = 0.62 + 0.42 * math.cos(a * 5)
        return max(smooth(reach + 0.16, reach - 0.1, r), smooth(0.42, 0.24, r))

    def squeezed(x, y, _c, _r):
        return smooth(0.34, 0.12, abs(abs(y) - 0.74 * share((0.85 - x) / 1.7))) * smooth(1.05, 0.85, abs(x))

    assert np.allclose(S.heart(), per_led(8, 8, heart), atol=1e-12)
    assert np.allclose(S.flower(0.7)[0], per_led(8, 8, flower), atol=1e-12)
    assert np.allclose(S.eye_squeezed('l'), per_led(8, 8, squeezed), atol=1e-12)
    assert np.allclose(S.eye_squeezed('r'), S.eye_squeezed('l')[:, ::-1], atol=1e-12)      # «> <»


@pytest.mark.parametrize('opened, wide, smile', [(0.0, 0.4, 0.5), (1.0, 0.52, 0.1), (0.8, 0.2, 0.1), (0.4, 0.0, 0.1), (0.36, 1.0, 0.1),
                                                 (0.6, 0.6, 0.75)])
def test_lips_are_the_formula_of_the_clip_at_every_led(opened, wide, smile):
    w, h = 0.26 + 0.66 * wide, 0.2 + 0.82 * opened

    def parts(x, y):
        d = (abs(x) / w) ** 2.4 + (abs(y - smile * (x * x * 1.1 - 0.12)) / h) ** 2.2
        inside = smooth(0.62, 0.3, d) * smooth(0.18, 0.5, opened)
        return smooth(1.22, 0.86, d) * (1 - 0.25 * inside), 0.85 * inside

    arr = np.zeros((5, 25, 3))
    draw_mouth(arr, Mouth(open=opened, wide=wide, smile=smile))
    light = per_led(5, 25, lambda x, y, c, r: parts(x, y)[0])[..., None]
    tongue = per_led(5, 25, lambda x, y, c, r: parts(x, y)[1])[..., None]
    assert np.allclose(arr, light * (EYE + (TONGUE - EYE) * tongue), atol=1e-9)


def test_bars_grow_from_the_middle_of_the_mouth_bass_in_the_centre():
    arr = np.zeros((5, 25, 3))
    draw_bars(arr, [1.0, 0.0])
    lit = arr.max(axis=2) > 5
    assert lit[:, 12].all() and not lit[[0, 1, 3, 4], 0].any()
    assert np.allclose(arr, arr[:, ::-1]) and np.allclose(arr, arr[::-1])
    assert arr[2].max(axis=1).min() > 0                              # an empty bar is a thin line, not a gap
    draw_bars(arr, [0.0] * 8)
    assert not arr[[0, 1, 3, 4]].any()


def test_memo_hands_out_copies_a_scene_may_paint_over():
    a = np.zeros((8, 8, 3))
    draw_eye(a, Eye(), 'l')
    clean = a.copy()
    a[5, 6] = col(3, 9, 25)                     # sad: a tear painted over the drawn eye
    b = np.zeros((8, 8, 3))
    draw_eye(b, Eye(), 'l')
    assert b.tobytes() == clean.tobytes()
    m1, m2 = np.zeros((5, 25, 3)), np.zeros((5, 25, 3))
    draw_mouth(m1, Mouth(smile=1.0))
    m1[:] = 0
    draw_mouth(m2, Mouth(smile=1.0))
    assert m2.any()


def _ref_disco(t, bpm):
    beat = t * bpm / 60.0
    outs = []
    pal = [col(25, 0, 10), col(25, 12, 0), col(18, 22, 0), col(0, 20, 8), col(0, 9, 25), col(12, 0, 25)]
    for side in (0, 1):
        img = np.zeros((8, 8, 3))
        ang = beat * math.pi / 2 * (1 if side else -1)
        for y in range(8):
            for x in range(8):
                sector = int((((math.atan2(y - 3.5, x - 3.5) + ang) % math.tau) / math.tau) * 6)
                if math.hypot(x - 3.5, y - 3.5) <= 3.95:
                    img[y, x] = pal[sector] * (0.9 if (sector + int(beat)) % 2 == 0 else 0.25)
        outs.append(img)
    return outs


@pytest.mark.parametrize('t', [0.0, 0.37, 1.0, 2.51, 7.96, 123.4])
def test_disco_matches_the_per_pixel_loop(t):
    got = R.disco(t, 118)
    for a, b in zip(got, _ref_disco(t, 118)):
        assert a.tobytes() == b.tobytes()


def _ref_under(f: Frame, bg: Frame) -> Frame:
    out = Frame()
    for p in E.PANELS:
        a, b = getattr(f, p), getattr(bg, p)
        lv = a.max(axis=2, keepdims=True)
        lit = lv[..., 0] >= E.LIT_LV
        bl = b.max(axis=2, keepdims=True)
        w = np.clip(bl / E.BG_LV, 0.0, 1.0) * E.THROUGH
        feat = a / np.maximum(lv, 1e-6) * (1.0 - w) + b / np.maximum(bl, 1e-6) * w
        feat *= lv / np.maximum(feat.max(axis=2, keepdims=True), 1e-6)
        n = lit.copy()
        n[1:] |= lit[:-1]
        n[:-1] |= lit[1:]
        n[:, 1:] |= lit[:, :-1]
        n[:, :-1] |= lit[:, 1:]
        dim = np.where(n, E.UNDER_FEATURES, 1.0)[..., None]
        setattr(out, p, np.where(lit[..., None], feat, b * dim))
    return out


@pytest.mark.parametrize('bg', sorted(E.BACKGROUNDS))
@pytest.mark.parametrize('t', [0.0, 0.52, 3.3])
def test_background_under_the_face_matches_the_per_panel_code(bg, t):
    face = Scene(SCENES['music_shades']).frame(t, FaceContext(bpm=118))
    want = _ref_under(face, E.BACKGROUNDS[bg](t))
    got = E.under(face, E.BACKGROUNDS[bg](t))
    for p in E.PANELS:
        assert getattr(got, p).shape == getattr(want, p).shape
        assert getattr(got, p).tobytes() == getattr(want, p).tobytes(), p


def test_publisher_counts_the_current_once_and_only_on_a_change():
    try:    # real sensor_msgs/Image (CI) insists on builtin_interfaces/Time
        from builtin_interfaces.msg import Time
    except ImportError:
        Time = type(None)
    node = types.SimpleNamespace(
        create_publisher=lambda *a: types.SimpleNamespace(publish=lambda m: None),
        get_clock=lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=Time)))
    pub = PanelPublisher(node)
    scene = Scene(SCENES['music_shades'])
    for i in range(30):
        f = scene.frame(i / 25.0, FaceContext(bpm=118))
        assert pub.publish(f, 100.0 + i / 25.0) == frame_ma(f)
    f = scene.frame(0.0)
    assert wire_ma([to_wire(a) for a in f.panels().values()]) == frame_ma(f)
