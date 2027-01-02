"""Effects on the face canvas (#3780, part A): backgrounds under the features, one-shot pulses, feature swaps.

One slot of ``knowledge.FACE_SCENE_SLOTS`` per kind, the tables below are the renderers of their values:

* ``bg`` (:data:`BACKGROUNDS`) lasts with the scene and lies UNDER the eyes and mouth: ``bg(t) -> Frame`` on the
  canvas of ``layout.CANVAS_AT``, no channel above :data:`BG_LV` levels. It runs through the features too: they keep
  their level and take its hue (:func:`under`), the background next to them is dimmed to :data:`UNDER_FEATURES` —
  the features read and the strip stays in the current budget. The rear boards show it instead of their theme.
* ``fx`` (:data:`PULSES`) is one pulse from the scene start (after :data:`PULSE_LEAD_S`): ``fx(t, f) -> Frame``
  takes the composed frame (``glitch`` tears it, ``boot``/``power_down`` mask it, ``slash`` draws over it); past
  its length the frame is the scene's own, only ``power_down`` stays dark — the face has been switched off.
* ``feat`` (:data:`FEATURES`) replaces or accents the eyes, keeping the speaking mouth.

``t`` is seconds since the scene started. Levels 0..25 as everywhere in ``face``. The tables combine ros2leds
effects with the rover's own renderers on a single shared canvas.
"""
from __future__ import annotations

import math
from typing import Callable, Dict, Mapping, Optional, Tuple

import numpy as np

from led_matrix_effects import Boot, Canvas, Fire, Glitch, MatrixRain, PowerDown, Rainbow, Slash
from led_matrix_effects import hue as _hue
from led_matrix_effects import under as _under

from . import eye_effects
from .backdrops import Backdrops
from .face import EYE, EYE_RIM_MASK, FPS, RAINBOW_PERIOD_S, Frame
from .layout import CANVAS_AT, GROUP_OF, ROVER
from .pulses import pulses
from .sides import MARKS

#: The rover canvas (``layout.CANVAS_AT``); effects return frames of the face's own ``Frame``.
CANVAS = Canvas(ROVER, frame=Frame)
PANELS: Tuple[str, ...] = CANVAS.panels
#: Canvas coordinates (X, Y) of every LED of a panel.
XY: Dict[str, Tuple[np.ndarray, np.ndarray]] = CANVAS.xy
CANVAS_W = CANVAS.width
CANVAS_H = CANVAS.height

#: Brightest channel of a background: 6 of 25 levels (24 %) — the eyes (25), their rim (13) and the teeth (17)
#: stay at least twice as bright.
BG_LV = 6.0
#: Background next to a lit feature pixel (4-neighbours) is dimmed to this share: a dark outline around the features.
UNDER_FEATURES = 0.25
#: A feature pixel is lit from this level; dimmer ones (the metal lids, 2) are background.
LIT_LV = 3.0
#: Share of the background's hue a lit feature takes where the background is at full strength.
THROUGH = 0.85
#: Seed of the matrix rain, the rain and the glitch (#3780): the same face every run.
SEED = 3780
#: Plasma washes the canvas once in this many seconds (slow, not a pulse).
PLASMA_PERIOD_S = 12.0
#: A rain drop is this tall, in rows; one column in this many carries a drop.
RAIN_TRAIL = 2.5
RAIN_EVERY = 5
RAIN_GAP = 6.0
RAIN_BLUE = (0.15, 0.45, 1.0)


def _drops(seed, every):
    """Per LED: speed (rows/s), phase (rows), and whether its column carries a drop. Drawn once."""
    rng = np.random.RandomState(seed)
    width = CANVAS.width
    speeds = rng.uniform(3.0, 6.0, width)
    phases = rng.uniform(0.0, CANVAS.height + RAIN_GAP, width)
    carries = np.zeros(width, dtype=bool)
    carries[rng.permutation(width)[::every]] = True
    column = CANVAS.X.astype(int)
    return speeds[column], phases[column], carries[column]


class _Plasma:
    """Slow colour washes under the features: patches of light drift along the strip, dark between them - a mouth panel
    lit from edge to edge was a teal box around the smile. ``led_matrix_effects`` has no Plasma, this is the binding."""

    def __init__(self, level):
        self.level = level

    def __call__(self, t):
        phase = math.tau * t / PLASMA_PERIOD_S
        w = (np.sin(CANVAS.X * 0.11 + phase) + np.sin(CANVAS.Y * 0.37 - phase * 0.6)
             + np.sin((CANVAS.X + CANVAS.Y) * 0.07 + phase * 0.35)) / 3.0
        drift = 0.5 + 0.5 * np.sin(CANVAS.X * 0.42 - phase * 2.0 + 1.2 * np.sin(CANVAS.Y * 0.55 + phase))
        return CANVAS.split(_hue(0.55 + 0.18 * w) * (self.level * drift ** 1.5)[..., None])


class _Rain:
    """Rare blue drops falling down. ``led_matrix_effects`` has no Rain, so this is the binding."""

    def __init__(self, level):
        self.level = level
        self._speed, self._phase, self._carries = _drops(SEED, RAIN_EVERY)
        self._cycle = float(CANVAS.height) + RAIN_GAP

    def __call__(self, t):
        d = (t * self._speed + self._phase) % self._cycle - CANVAS.Y
        k = np.where(self._carries & (d >= 0.0) & (d < RAIN_TRAIL), 1.0 - d / RAIN_TRAIL, 0.0)
        return CANVAS.split(k[..., None] * self.level * np.array(RAIN_BLUE))


# ---------------------------------------------------------------- backgrounds
bg_rainbow = Rainbow(CANVAS, period_s=RAINBOW_PERIOD_S, level=BG_LV)
bg_fire = Fire(CANVAS, level=BG_LV)
bg_matrix = MatrixRain(CANVAS, seed=SEED, level=BG_LV)
bg_plasma = _Plasma(BG_LV)
bg_rain = _Rain(BG_LV)
_sky = Backdrops(CANVAS, BG_LV, SEED)

#: Slot ``bg`` -> background. ``none`` — no background.
BACKGROUNDS: Mapping[str, Callable[[float], Frame]] = {
    'rainbow': bg_rainbow, 'fire': bg_fire, 'matrix': bg_matrix, 'plasma': bg_plasma, 'rain': bg_rain,
    'snow': _sky.snow, 'stars': _sky.stars, 'aurora': _sky.aurora, 'scanline': _sky.scanline,
    'heartbeat': _sky.heartbeat, 'equalizer': _sky.equalizer,
}


def under(f: Frame, bg: Frame, gain: Optional[float] = None) -> Frame:
    """Background through the canvas, features on top. A lit feature pixel keeps its level (the brightest channel)
    and takes the background's hue by :data:`THROUGH` of the background's strength there — the wave passes through
    the eyes too, they stay the brightest; elsewhere the background, dimmed next to the features.

    ``gain`` — доля яркости фона 0..1 (волна темы вайба, #6099): фон гаснет, черты — нет; None — фон как нарисован."""
    if gain is not None:
        bg = CANVAS.split(CANVAS.flat(bg) * min(max(float(gain), 0.0), 1.0))
    return _under(CANVAS, f, bg, level=BG_LV, dim=UNDER_FEATURES, lit_level=LIT_LV, through=THROUGH)


def has_bg(slots: Optional[Mapping[str, str]]) -> bool:
    """A background is on: the rear lights show it too, unless the scene sets its own ``rear``."""
    return (slots or {}).get('bg') in BACKGROUNDS


# ---------------------------------------------------------------- pulses
fx_slash = Slash(CANVAS)
SLASH_S, SLASH_C = fx_slash.duration, fx_slash.color
fx_glitch = Glitch(CANVAS, fps=FPS, seed=SEED)
GLITCH_S = fx_glitch.duration
#: Boards light up in the order of their numbers L1 -> R2 -> mouth -> L3 -> R4 (``sides.MARKS``, the mouth after 2).
BOOT_ORDER: Tuple[str, ...] = tuple(sorted(
    PANELS, key=lambda p: float(MARKS[GROUP_OF[p]][1]) if GROUP_OF[p] in MARKS else 2.5))
fx_boot = Boot(CANVAS, order=BOOT_ORDER)
BOOT_S = fx_boot.duration
#: The picture collapses to the middle of the mouth.
fx_power_down = PowerDown(CANVAS, centre=(CANVAS_AT['mouth'][0] + 12.0, (CANVAS_H - 1) / 2.0))
POWER_DOWN_S = fx_power_down.duration

#: Slot ``fx`` -> pulse.
PULSES: Mapping[str, Callable[[float, Frame], Frame]] = {
    'slash': fx_slash, 'glitch': fx_glitch, 'boot': fx_boot, 'power_down': fx_power_down,
    **pulses(CANVAS, (CANVAS_AT['mouth'][0] + 12, CANVAS_AT['mouth'][1] + 2), SEED),
}
#: Length of every pulse, seconds (``power_down`` then holds the face dark).
PULSE_S: Mapping[str, float] = {key: pulse.duration for key, pulse in PULSES.items()}
#: A pulse starts this long after its scene: ``FaceDirector`` crossfades into a new scene for 0.12 s, and a 0.24 s
#: slash would lose half of itself in the fade.
PULSE_LEAD_S = 0.12


# ---------------------------------------------------------------- features
def _ring() -> Tuple[Tuple[int, int], ...]:
    cells = [(y, x) for y in range(8) for x in range(8) if EYE_RIM_MASK[y, x]]
    return tuple(sorted(cells, key=lambda c: math.atan2(c[0] - 3.5, c[1] - 3.5)))


SPIN_RING = _ring()           # rim LEDs of an eye, clockwise from the left
SPIN_HZ = 1.2                 # turns per second
SPIN_TAIL = 6                 # LEDs of the spinner's tail


def loading_eyes(t: float, f: Frame, beats: Optional[float] = None) -> None:
    """Spinners in place of the eyes: a comet runs round the rim, the eyes turn mirror-wise (to the mouth on top)."""
    n = len(SPIN_RING)
    head = int(t * SPIN_HZ * n)
    for p, mirror in (('eye_l', False), ('eye_r', True)):
        a = np.zeros((8, 8, 3))
        for j in range(SPIN_TAIL):
            y, x = SPIN_RING[(head - j) % n]
            a[y, 7 - x if mirror else x] = EYE * (1.0 - j / SPIN_TAIL)
        setattr(f, p, a)


#: Slot ``feat`` -> feature swap (draws into the frame in place; the last argument is the beat clock of the track).
FEATURES: Mapping[str, Callable[[float, Frame, Optional[float]], None]] = {
    'loading_eyes': loading_eyes, 'pixel_eyes': eye_effects.pixel_eyes, 'spiral_eyes': eye_effects.spiral_eyes,
    'heart_eyes': eye_effects.heart_eyes, 'star_eyes': eye_effects.star_eyes, 'dollar_eyes': eye_effects.dollar_eyes,
    'flower_eyes': eye_effects.flower_eyes, 'crying_eyes': eye_effects.crying_eyes,
    'squeezed_eyes': eye_effects.squeezed_eyes, 'tear': eye_effects.tear,
}


def features(f: Frame, t: float, slots: Optional[Mapping[str, str]], beats: Optional[float] = None) -> None:
    """Slot ``feat``: before the tint, so a tinted scene tints the spinners too."""
    fn = FEATURES.get((slots or {}).get('feat') or '')
    if fn is not None:
        fn(t, f, beats)


def layers(f: Frame, t: float, slots: Optional[Mapping[str, str]], *,
           beats: Optional[float] = None, level: Optional[float] = None, gain: Optional[float] = None,
           music: bool = False, bands: Optional[Tuple[float, ...]] = None, clear_mouth: bool = False) -> Frame:
    """Slots ``bg`` and ``fx`` over a finished (tinted) frame: background under (at ``gain`` of its level), then
    the pulse. ``clear_mouth``: no background around the lips - a speaking mouth is read on black."""
    slots = slots or {}
    name = slots.get('bg')
    bg = None
    if name == 'heartbeat':
        bg = _sky.heartbeat(t, beats)
    elif name == 'equalizer':
        bg = _sky.equalizer(t, beats, level, bands)
    elif name in BACKGROUNDS:
        bg = BACKGROUNDS[name](t)
    if bg is not None:
        if clear_mouth:
            bg.mouth[:] = 0
        if music:
            # На музыке волна красит черты, оставляя зрачки и просветы эквалайзера чёрными.
            for panel in ('eye_l', 'eye_r', 'mouth'):
                getattr(bg, panel)[~getattr(f, panel).any(axis=2)] = 0
        f = under(f, bg, gain)
    fx = PULSES.get(slots.get('fx') or '')
    return f if fx is None else fx(t - PULSE_LEAD_S, f)


__all__ = ['BACKGROUNDS', 'CANVAS_H', 'CANVAS_W', 'FEATURES', 'PULSES', 'PULSE_S', 'XY', 'features', 'has_bg',
           'layers', 'under']
