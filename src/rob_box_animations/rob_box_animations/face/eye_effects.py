"""Eight-pixel face accents. Work on the two headlights only, before tint and background compositing."""

import math

import numpy as np


_Y, _X = np.mgrid[0:8, 0:8]
_RAD = np.hypot(_X - 3.5, _Y - 3.5)
_ANGLE = np.arctan2(_Y - 3.5, _X - 3.5)


def pixel_eyes(t, f):
    """Keep the pupil black even where it straddles the boundary of four large pixels."""
    for side in ('eye_l', 'eye_r'):
        cells = getattr(f, side).reshape(4, 2, 4, 2, 3)
        blocks = cells.mean(axis=(1, 3))
        blocks[1:3, 1:3] = cells[1:3, :, 1:3].min(axis=(1, 3))
        setattr(f, side, blocks.repeat(2, axis=0).repeat(2, axis=1))


def spiral_eyes(t, f):
    arm = np.clip(0.5 + np.cos(_ANGLE - 2.15 * _RAD + math.tau * 0.8 * t), 0, 1)
    glow = np.clip(4.5 - _RAD, 0, 1)
    f.eye_l = (glow * arm)[:, :, None] * (7, 23, 25)
    f.eye_r = f.eye_l[:, ::-1].copy()


def _badge(rows, color):
    mask = np.array([[c == '#' for c in row] for row in rows])[:, :, None]
    color = np.asarray(color)

    def render(t, f):
        glow = 0.8 - 0.14 * math.cos(math.tau * t)
        shine = np.maximum(0, 1 - abs(_X + _Y * 0.4 - (t * 10 % 16 - 2)) / 1.5)
        f.eye_l = mask * (glow * color + shine[:, :, None] * (25 - glow * color))
        f.eye_r = f.eye_l.copy()

    return render


heart_eyes = _badge((
    '........',
    '.##..##.',
    '########',
    '########',
    '.######.',
    '..####..',
    '...##...',
    '........',
), (25, 1, 5))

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


def tear(t, f):
    """A drop wells up at the corner of the eye, stretches and accelerates off the board."""
    p = (t / 1.55) % 1
    y = 4.5 + 5.5 * p ** 3
    d = np.hypot(_X - 5.75, (_Y - y) * 0.8)
    alpha = np.clip(1.7 - d, 0, 1)[:, :, None] * min(1, p * 6)
    f.eye_l = (1 - alpha) * f.eye_l + alpha * (1, 13, 25)
