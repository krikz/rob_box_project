"""Eight-pixel face accents. Work on the two headlights only, before tint and background compositing.

``render(t, f, beats)``: ``t`` seconds of the scene, ``beats`` the beat clock of the playing track or None.
"""

import math

import numpy as np

from . import shapes as S
from .face import EYE, HEART, PETAL, POLLEN, TEAR, Eye, draw_eye, ease_io

_Y, _X = np.mgrid[0:8, 0:8]
_RAD = np.hypot(_X - 3.5, _Y - 3.5)
_ANGLE = np.arctan2(_Y - 3.5, _X - 3.5)
#: A heart without music beats this many times a second (72 a minute).
PULSE_HZ = 1.2
#: The flower turns this fast, radians per second, and opens in this many seconds.
FLOWER_TURN, FLOWER_OPEN_S = 0.5, 0.9
#: The usual eye turns into a flower or a heart in this many seconds.
CHANGE_S = 0.35


def pixel_eyes(t, f, beats=None):
    """Keep the pupil black even where it straddles the boundary of four large pixels, and without its glint."""
    for side in ('eye_l', 'eye_r'):
        cells = getattr(f, side).reshape(4, 2, 4, 2, 3)
        blocks = cells.mean(axis=(1, 3))
        blocks[1:3, 1:3] = cells[1:3, :, 1:3].min(axis=(1, 3))
        blocks[blocks.max(axis=2) < 3.0] = 0.0
        setattr(f, side, blocks.repeat(2, axis=0).repeat(2, axis=1))


def spiral_eyes(t, f, beats=None):
    arm = np.clip(0.5 + np.cos(_ANGLE - 2.15 * _RAD + math.tau * 0.8 * t), 0, 1)
    glow = np.clip(4.5 - _RAD, 0, 1)
    f.eye_l = (glow * arm)[:, :, None] * (7, 23, 25)
    f.eye_r = f.eye_l[:, ::-1].copy()


def _badge(rows, color):
    mask = np.array([[c == '#' for c in row] for row in rows])[:, :, None]
    color = np.asarray(color)

    def render(t, f, beats=None):
        glow = 0.8 - 0.14 * math.cos(math.tau * t)
        shine = np.maximum(0, 1 - abs(_X + _Y * 0.4 - (t * 10 % 16 - 2)) / 1.5)
        f.eye_l = mask * (glow * color + shine[:, :, None] * (25 - glow * color))
        f.eye_r = f.eye_l.copy()

    return render


star_eyes = _badge((
    '...##...',
    '...##...',
    '..####..',
    '########',
    '.######.',
    '..####..',
    '.##..##.',
    '.#....#.',
), (25, 16, 0))

dollar_eyes = _badge((
    '...#....',
    '..#####.',
    '.#.#....',
    '..####..',
    '...#..#.',
    '...#..#.',
    '.#####..',
    '...#....',
), (2, 24, 6))


def _knock(t, beats):
    """0..1: the push of a heart — on every beat of the track, else a double knock of its own."""
    if beats is not None:
        return math.exp(-4.5 * (beats % 1.0))
    phase = t * PULSE_HZ % 1.0
    return max(math.exp(-9.0 * phase), 0.6 * math.exp(-9.0 * ((phase - 0.26) % 1.0)))


def _turn_into(f, panel, picture, t):
    """The eye drawn by the scene fades into ``picture``."""
    k = ease_io(t / CHANGE_S)
    setattr(f, panel, getattr(f, panel) * (1.0 - k) + picture * k)


def heart_eyes(t, f, beats=None):
    """Hearts that beat with the music."""
    knock = _knock(t, beats)
    picture = S.heart(0.88 + 0.16 * knock)[:, :, None] * HEART * (0.72 + 0.28 * knock)
    for panel in ('eye_l', 'eye_r'):
        _turn_into(f, panel, picture, t)


def flower_eyes(t, f, beats=None):
    """A bud opens into a flower and slowly turns; the other eye turns the other way."""
    for panel, turn in (('eye_l', FLOWER_TURN * t), ('eye_r', -FLOWER_TURN * t)):
        light, middle = S.flower(turn, ease_io(t / FLOWER_OPEN_S))
        _turn_into(f, panel, light[:, :, None] * (PETAL + (POLLEN - PETAL) * middle[:, :, None]), t)


def crying_eyes(t, f, beats=None):
    """Lids like a roof, eyes down, water runs over the lower half."""
    eye = Eye(top=1.9, slant=-1.9, gy=0.8)
    wet = np.clip(S.flowing_tears(t), 0.0, 1.0)[:, :, None]
    for panel, side in (('eye_l', 'l'), ('eye_r', 'r')):
        arr = getattr(f, panel)
        draw_eye(arr, eye, side)
        arr[:] = arr * (1.0 - wet) + TEAR * wet


def squeezed_eyes(t, f, beats=None):
    """«> <»: squeezed shut, trembling a little."""
    tremble = 0.92 + 0.08 * math.sin(math.tau * 6.0 * t)
    f.eye_l = S.eye_squeezed('l')[:, :, None] * EYE * tremble
    f.eye_r = S.eye_squeezed('r')[:, :, None] * EYE * tremble


def tear(t, f, beats=None):
    """A drop wells up at the corner of the eye, stretches and accelerates off the board."""
    drop(f.eye_l, (t / 1.55) % 1)


def drop(arr, p):
    """One tear on its way down the eye: ``p`` 0..1."""
    y = 4.5 + 5.5 * p ** 3
    d = np.hypot(_X - 5.75, (_Y - y) * 0.8)
    alpha = np.clip(1.7 - d, 0, 1)[:, :, None] * min(1, p * 6)
    arr[:] = (1 - alpha) * arr + alpha * (1, 13, 25)
