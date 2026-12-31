"""Eye and mouth shapes of the face: soft silhouettes evaluated at the centre of every LED.

The drawings are those of the «Весна» clip (Шифу, 26.12.2026: «крутые эффекты рта и глаз — хочу, чтоб они были на
роботе все»): round warm eyes with a soft pupil and a glint, lips that open by the vowel, a flower, a beating heart,
tears, squeezed eyes, bars of an equaliser growing from the middle of the mouth. A shape is a formula in normalised
coordinates (-1..1, y up), so eight pixels get honest half-tones instead of a staircase, and motion between two LEDs
is seen. Values are shares 0..1; colours and levels are applied in ``face``.
"""
from __future__ import annotations

from typing import Sequence, Tuple

import numpy as np

_ROW, _COL = np.mgrid[0:8, 0:8]
#: LED centres of an eye, -1..1, y up.
EX, EY = (_COL - 3.5) / 4.0, (3.5 - _ROW) / 4.0
_RADIUS = np.hypot(EX, EY)
_ANGLE = np.arctan2(EY, EX)
_M_ROW, _M_COL = np.mgrid[0:5, 0:25]
#: LED centres of the mouth, -1..1, y up.
MX, MY = (_M_COL - 12) / 12.5, (2 - _M_ROW) / 2.5


def ramp(a: float, b: float, x):
    """0 at ``a``, 1 at ``b``, smooth between them; ``a > b`` is a falling edge."""
    t = np.clip((x - a) / (b - a), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


# ---------------------------------------------------------------- eyes
#: The eyeball: a rounded square, a little brighter at the rim.
_BALL = ramp(1.02, 0.86, (np.abs(EX) ** 2.6 + np.abs(EY) ** 2.6) ** (1 / 2.6)) * (0.82 + 0.18 * _RADIUS)
#: Pupil size -> radii where its edge begins and ends.
_PUPIL = {1: (0.46, 0.28), 2: (0.56, 0.36), 3: (0.70, 0.50)}
#: Shift of the pupil, share of the half-eye per LED of gaze; no further than this.
_LOOK, _LOOK_MAX = 0.2, 0.46


def eyeball(top: float, slant: float, bot: float, bot_arc: float, gx: float, gy: float, pupil: int, side: str):
    """Light of an open eye. Lids in rows as in ``face.Eye``: they cut the light, there is no metal shutter."""
    inner = _COL - 3.5 if side == 'l' else 3.5 - _COL
    upper = top + slant * (inner / 3.5 + 1) * 1.1 - slant * 0.6
    lower = bot - bot_arc * (1 - (inner / 3.5) ** 2)
    light = _BALL * (1.0 - np.maximum(np.clip(upper - _ROW, 0.0, 1.0), np.clip(_ROW - lower, 0.0, 1.0)))
    if pupil:
        px = min(max(gx * _LOOK, -_LOOK_MAX), _LOOK_MAX)
        py = min(max(-gy * _LOOK, -_LOOK_MAX), _LOOK_MAX)
        hole = ramp(*_PUPIL[pupil], np.hypot(EX - px, EY - py))
        glint = ramp(0.22, 0.08, np.hypot(EX - px - 0.13, EY - py - 0.13)) if pupil > 1 else 0.0
        light = light * (1.0 - hole * (1.0 - glint))
    return light


def eye_arc(up: float, lift: float = 0.0):
    """A closed eye: ``up`` 1 is a smile «^», -1 is sleep «︶»; ``lift`` — how many LEDs higher it is drawn."""
    curve = up * (0.32 - 0.62 * EX ** 2) - 0.12 + 0.25 * lift
    return ramp(0.30, 0.10, np.abs(EY - curve)) * ramp(1.02, 0.86, np.abs(EX))


def eye_squeezed(side: str):
    """Eyes squeezed shut: «> <», the points to the nose."""
    u = -EX if side == 'r' else EX
    line = np.abs(np.abs(EY) - 0.74 * np.clip((0.85 - u) / 1.7, 0.0, 1.0))
    return ramp(0.34, 0.12, line) * ramp(1.05, 0.85, np.abs(EX))


def heart(size: float = 1.0):
    x, y = EX / (0.98 * size), EY / (0.98 * size) + 0.12
    d = 1.05 * x ** 2 + 1.25 * (y - 0.62 * np.sqrt(np.abs(x))) ** 2
    return ramp(0.86, 0.60, d) * (0.75 + 0.25 * ramp(0.6, 0.0, d))


def flower(turn: float, opened: float = 1.0) -> Tuple[np.ndarray, np.ndarray]:
    """(petals, middle) of a five-petal flower turned by ``turn`` radians; ``opened`` 0..1 is a bud to a bloom."""
    reach = opened * (0.62 + 0.42 * np.cos(5.0 * (_ANGLE + turn)))
    middle = ramp(0.42, 0.24, _RADIUS)
    return np.maximum(ramp(reach + 0.16, reach - 0.10, _RADIUS), middle * float(ramp(0.0, 0.3, opened))), middle


def flowing_tears(t: float):
    """Water over the lower half of a crying eye: every column runs down with its own phase."""
    fall = (EY * 1.6 + t * 2.6 + _COL * 0.37) % 1.0
    return ramp(0.0, -0.75, EY) * (0.55 + 0.45 * ramp(0.35, 0.8, fall)) * ramp(1.02, 0.80, np.abs(EX))


# ---------------------------------------------------------------- mouth
def lips(opened: float, wide: float, smile: float, tilt: float = 0.0, smirk: float = 0.0,
         jaw: float = 0.0) -> Tuple[np.ndarray, np.ndarray]:
    """(light, share of the tongue in the colour). ``opened`` 0 is a line one LED high, 1 is all five rows; ``wide``
    0 is «у», 1 is a stretched «и»; ``smile`` moves the corners up or down (on a closed line a whole LED is about 1);
    ``smirk`` lifts one of them (+ is the right). ``jaw`` 1: the mouth opens downwards first, as a jaw drops, so that
    rows light one by one and not in pairs; five rows are five steps of a voice instead of three."""
    w, h = 0.26 + 0.66 * wide, 0.20 + 0.82 * opened
    lift = smile * (1.1 * MX ** 2 - 0.12) + 0.9 * tilt * MX
    if smirk:
        lift = lift + 1.2 * abs(smirk) * np.maximum(0.0, MX if smirk > 0 else -MX) ** 1.5
    if jaw:
        lift = lift - 0.2 * jaw * float(ramp(0.0, 0.25, opened) * ramp(1.0, 0.7, opened))
    d = (np.abs(MX) / w) ** 2.4 + (np.abs(MY - lift) / h) ** 2.2
    inside = ramp(0.62, 0.30, d) * float(ramp(0.18, 0.50, opened))
    return ramp(1.22, 0.86, d) * (1.0 - 0.25 * inside), 0.85 * inside


#: Rows of a bar from the middle of the mouth out: what a level must exceed to light them.
_STEP = np.array([2.6, 1.1, 0.0, 1.1, 2.6])
_FROM_MIDDLE = np.abs(np.arange(25) - 12)          # 0 in the centre .. 12 at the corners


def bars(levels: Sequence[float]) -> np.ndarray:
    """Equaliser from the middle of the mouth: the first of ``levels`` (0..1, bass) is in the centre, the last at the
    corners; a bar grows up and down at once. An empty bar still glows as a thin line."""
    height = np.asarray(levels, dtype=float)[_FROM_MIDDLE * len(levels) // 13] * 5.2
    lit = np.clip(height[None, :] - _STEP[:, None], 0.0, 1.0)
    lit[2] = np.maximum(lit[2], 0.16)
    return lit


#: Share of the accent colour in every row of a bar: the middle keeps the colour of the lips.
BAR_ACCENT = np.array([0.8, 0.35, 0.0, 0.35, 0.8])[:, None]

__all__ = ['BAR_ACCENT', 'EX', 'EY', 'MX', 'MY', 'bars', 'eye_arc', 'eye_squeezed', 'eyeball', 'flower',
           'flowing_tears', 'heart', 'lips', 'ramp']
