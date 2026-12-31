"""Procedural LED face for rob_box: eye, mouth, palette, current budget (boards — ``layout``, forms — ``shapes``).

All colours are in *LED levels* 0..25: the driver runs at brightness 25/255,
so a channel value v becomes v*25//255 on the wire. Designing in levels keeps
every shade we pick actually distinguishable on the robot.

Panels (viewer space, robot faces the viewer):
    eye_l, eye_r : 8x8   (front headlights)
    mouth        : 25x5  (main_display)
    rear_l, rear_r : 8x8 (rear lights, seen from behind)
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np

from led_matrix_effects import Strip, clamp, col
from led_matrix_effects import Frame as _Frame

from . import shapes as S
from .layout import N_LEDS, ROVER

FPS = 25
DT = 1.0 / FPS

# ---------------------------------------------------------------- palette
EYE = col(25, 21, 9)        # warm white of the eyes and the lips
TONGUE = col(25, 6, 10)
TEETH = col(17, 17, 13)
TEETH_HI = col(25, 25, 21)
HEART = col(25, 3, 5)
PETAL, POLLEN = col(25, 21, 21), col(25, 16, 1)
TEAR = col(3, 11, 25)

# ---------------------------------------------------------------- geometry
_YY, _XX = np.mgrid[0:8, 0:8]
#: The round of an eye for the scenes that draw their own picture in it (hypnotoad, the loading spinner).
EYE_MASK = np.hypot(_XX - 3.5, _YY - 3.5) <= 3.95


def _rim(mask):
    h, w = mask.shape
    rim = np.zeros_like(mask)
    for y in range(h):
        for x in range(w):
            if not mask[y, x]:
                continue
            for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                yy, xx = y + dy, x + dx
                if not (0 <= yy < h and 0 <= xx < w) or not mask[yy, xx]:
                    rim[y, x] = True
                    break
    return rim


EYE_RIM_MASK = _rim(EYE_MASK)


def lerp(a, b, t):
    return a + (b - a) * t


def ease_io(t):
    t = clamp(t, 0.0, 1.0)
    return t * t * (3 - 2 * t)


# ---------------------------------------------------------------- frame
class Frame(_Frame):
    """One picture of the face: an (rows, cols, 3) array of levels per panel of ``layout.ROVER`` (ros2leds
    ``led_matrix_effects.Frame``): ``eye_l``, ``eye_r``, ``mouth``, ``rear_l``, ``rear_r``."""

    def __init__(self):
        super().__init__(ROVER)


# ---------------------------------------------------------------- eyes
@dataclass
class Eye:
    top: float = 0.0          # rows above are covered by the upper lid
    slant: float = 0.0        # +: inner corner lower (angry), -: outer lower (sad)
    bot: float = 8.0          # rows below are covered by the lower lid
    bot_arc: float = 0.0      # >0 lifts the lower lid in the middle (a smiling squint)
    gx: float = 0.0           # gaze in LEDs, viewer space (+ = viewer's right)
    gy: float = 0.0
    pupil: int = 2            # 0 none, 1 a point, 2 usual, 3 large
    color: np.ndarray = field(default_factory=lambda: EYE.copy())
    bright: float = 1.0
    arc: float = 0.0          # closed to an arc: 1 is «^», -1 is «︶»; between — on the way there
    lift: float = 0.0         # LEDs a smiling arc «^» or the sunglasses jump up: an accent of the voice, a bass hit
    shades: float = 0.0       # 0..1 sunglasses drop-in
    glint: float = -1.0       # sunglasses glint position (-1 = none)


SHADES_L = [
    "........",
    "........",
    "FFFFFFFF",
    "FLLLLLLF",
    "FLLLLLLF",
    ".FLLLLF.",
    "..FFFF..",
    "........",
]
#: Sunglasses sprite cells per side: (y, x, is_lens), and their colours (built once, not per pixel - #3733).
_SHADES_CELLS = {
    s: tuple((y, x, ch == 'L') for y, row in enumerate(SHADES_L if s == 'l' else [r[::-1] for r in SHADES_L])
             for x, ch in enumerate(row) if ch != '.')
    for s in ('l', 'r')}
SHADES_FRAME, SHADES_LENS_HI, SHADES_LENS = col(14, 14, 15), col(3, 3, 9), col(1, 1, 4)
GLINT, GLINT_HALO = col(25, 25, 25), col(5, 5, 6)
#: Memo of drawn eyes / mouths by their inputs: a scene holds its eyes still most frames, so an unchanged eye is
#: copied, not redrawn (#3733: the per-pixel loops were half of face_node's CPU on the robot). Inputs are rounded to
#: a step the eye cannot see on 8 LEDs, so a slow glance is a few pictures, not one per frame.
_MEMO_MAX = 1024
_EYE_MEMO: dict = {}
_MOUTH_MEMO: dict = {}


def _step(value: float, parts: int) -> float:
    return round(value * parts) / parts


def _memo_put(memo: dict, key, out):
    if len(memo) >= _MEMO_MAX:
        memo.clear()
    memo[key] = out
    return out


def draw_eye(arr, e: Eye, side: str):
    """side: 'l' or 'r' in viewer space; inner corner faces the mouth."""
    lids = tuple(_step(v, 8) for v in (e.top, e.slant, e.bot, e.bot_arc, e.gx, e.gy))
    lift = _step(e.lift, 8) if e.arc > 0 or e.shades > 0 else 0.0
    key = (side, lids, e.pupil, np.asarray(e.color, dtype=float).tobytes(), _step(e.bright, 25), _step(e.arc, 16),
           e.shades, e.glint, lift)
    out = _EYE_MEMO.get(key)
    if out is None:
        out = _memo_put(_EYE_MEMO, key, _draw_eye(e, side, lids, key[4], key[5], lift))
    arr[:] = out


def _draw_eye(e: Eye, side: str, lids, bright: float, arc: float, lift: float):
    if e.shades >= 1:
        out = np.zeros((8, 8, 3))           # opaque sunglasses: the eye under them is black whatever it was
    else:
        light = S.eyeball(*lids, e.pupil, side)
        if arc:
            k = ease_io(abs(arc))
            light = light * (1.0 - k) + S.eye_arc(math.copysign(1.0, arc), lift) * k
        out = light[..., None] * np.asarray(e.color, dtype=float) * bright
    return _put_on_shades(out, e, side, lift) if e.shades > 0 else out


def _put_on_shades(out, e: Eye, side: str, lift: float):
    """Sunglasses ("deal with it"): slide down from above, a glint sweeps the lens, ``lift`` tosses them up."""
    drop = int(round((1 - ease_io(e.shades)) * -7 - lift))
    if e.shades < 1:
        out = out * (1 - e.shades)
    for y, x, lens in _SHADES_CELLS[side]:
        yy = y + drop
        if not 0 <= yy < 8:
            continue
        if not lens:
            out[yy, x] = SHADES_FRAME
            continue
        # mirrored lens: dark blue with a lighter band near the top
        out[yy, x] = SHADES_LENS_HI if y == 3 else SHADES_LENS
        if e.glint >= 0:
            far = abs((x if side == 'l' else 7 - x) + (y - 3) - e.glint)
            if far < 1.6:
                out[yy, x] = GLINT if far < 0.6 else GLINT_HALO
    return out


# ---------------------------------------------------------------- mouth
@dataclass
class Mouth:
    """Lips (``shapes.lips``). At rest — a short calm line; the voice opens and stretches them (``voice.VOWELS``)."""
    open: float = 0.0          # 0 a line .. 1 all five rows
    wide: float = 0.42         # 0 «у» .. 1 a stretched «и»
    smile: float = 0.5         # corners: 1 up, -1 down
    tilt: float = 0.0          # the line slopes up to the viewer's right ("hmm")
    smirk: float = 0.0         # one corner up: >0 the viewer's right, <0 the left
    jaw: float = 0.0           # 1: opens downwards first, row by row (a talking mouth)
    teeth: bool = False        # bared teeth in the open mouth instead of the tongue
    bright: float = 1.0
    color: np.ndarray = field(default_factory=lambda: EYE.copy())


#: Bared teeth: dark gaps between them and the line of the bite.
_GRILLE = np.where(np.arange(25)[None, :] % 4 == 0, 0.3, 1.0) * np.where(np.arange(5)[:, None] == 2, 0.35, 1.0)


def draw_mouth(arr, m: Mouth):
    form = (_step(m.open, 25), _step(m.wide, 25), _step(m.smile, 20), _step(m.tilt, 20), _step(m.smirk, 20), m.jaw)
    key = (form, m.teeth, _step(m.bright, 25), np.asarray(m.color, dtype=float).tobytes())
    out = _MOUTH_MEMO.get(key)
    if out is None:
        light, inside = S.lips(*form)
        within = TEETH_HI * _GRILLE[..., None] if m.teeth else TONGUE
        lips = np.asarray(m.color, dtype=float)
        out = light[..., None] * (lips + (within - lips) * inside[..., None]) * key[2]
        _memo_put(_MOUTH_MEMO, key, out)
    arr[:] = out


#: Bars light up to all 125 LEDs of the mouth: a little dimmer than the lips, to stay in the current budget.
BARS_BRIGHT = 0.8


def draw_bars(arr, levels, accent=TONGUE, color=EYE):
    """Equaliser of the mouth (``shapes.bars``): bass in the middle, the tips of the bars take ``accent``."""
    arr[:] = S.bars(levels)[..., None] * (color + (accent - color) * S.BAR_ACCENT[..., None]) * BARS_BRIGHT


# ---------------------------------------------------------------- tweens
class Track:
    """Piecewise eased keyframes: [(t, value)]."""

    def __init__(self, v0):
        self.keys = [(0.0, v0)]

    def to(self, t, v):
        self.keys.append((t, v))
        return self

    def hold(self, t):
        self.keys.append((t, self.keys[-1][1]))
        return self

    def __call__(self, t):
        ks = self.keys
        if t <= ks[0][0]:
            return ks[0][1]
        for (t0, v0), (t1, v1) in zip(ks, ks[1:]):
            if t0 <= t <= t1:
                if t1 == t0:
                    return v1
                return lerp(v0, v1, ease_io((t - t0) / (t1 - t0)))
        return ks[-1][1]


def blink_curve(t, start, dur=0.22):
    """0 -> 1 (closed) -> 0. Fast close, slightly slower open."""
    if t < start or t > start + dur:
        return 0.0
    p = (t - start) / dur
    if p < 0.35:
        return ease_io(p / 0.35)
    if p < 0.5:
        return 1.0
    return 1 - ease_io((p - 0.5) / 0.5)


def schedule_blinks(rng, T, lo=2.2, hi=5.5, double=0.18):
    out = []
    t = rng.uniform(0.6, 1.8)
    while t < T:
        out.append(t)
        if rng.random() < double:
            out.append(t + 0.32)
        t += rng.uniform(lo, hi)
    return out


#: Where the upper lid lands in a blink: a thin line of light is left under it, the eye does not go out.
LID_DOWN = 6.5


def apply_blink(e: Eye, k: float):
    if k <= 0:
        return e
    return replace(e, top=lerp(e.top, LID_DOWN, k), slant=e.slant * (1 - k), bot=lerp(e.bot, 8.0, k),
                   bot_arc=e.bot_arc * (1 - k))


def schedule_saccades(rng, T, every=(0.9, 2.8), rx=2.0, ry=1.0):
    pts = [(0.0, 0.0, 0.0)]
    t = rng.uniform(*every)
    while t < T:
        if rng.random() < 0.35:
            gx, gy = 0.0, 0.0
        else:
            gx = rng.choice([-1, 1]) * rng.uniform(0.6, rx)
            gy = rng.uniform(-ry, ry * 0.6)
        pts.append((t, gx, gy))
        t += rng.uniform(*every)
    return pts


def gaze_at(pts, t, snap=0.07):
    prev = pts[0]
    for p in pts:
        if p[0] <= t:
            prev = p
        else:
            break
    # quick snap between previous and current target (saccades are fast)
    idx = pts.index(prev)
    before = pts[idx - 1] if idx > 0 else prev
    k = ease_io((t - prev[0]) / snap) if snap > 0 else 1
    return lerp(before[1], prev[1], k), lerp(before[2], prev[2], k)


# ---------------------------------------------------------------- wire and current budget
MA_PER_CHANNEL = 20.0         # WS2812B, one channel at PWM 255 (datasheet)
IDLE_MA_PER_LED = 1.0
DRIVER_BRIGHTNESS = 25        # led_matrix_driver.yaml; raising it is a separate decision
#: The strip as the driver drives it (ros2leds ``led_matrix_effects.Strip``): levels 0..25 at brightness 25, the
#: driver's current model (#3674): every channel is ``v * brightness // 255`` on the wire and draws 20 mA at 255,
#: plus 1 mA idle per LED.
STRIP = Strip(N_LEDS, brightness=DRIVER_BRIGHTNESS, ma_per_channel=MA_PER_CHANNEL, idle_ma_per_led=IDLE_MA_PER_LED)
MAX_LV = STRIP.max_level
IDLE_MA = STRIP.idle_ma
#: Lit current (above the 381 mA idle of the strip) any scene may draw at
#: brightness 25. Total peak of the heaviest scene is then ~1.25 A: x3.6 headroom
#: to the driver limiter (4.5 A), A28.
SCENE_LIT_LIMIT_MA = 1000.0
#: Levels 0..25 -> channel bytes (``ceil``: level L comes back from the driver exactly as L, L=1 -> 11 -> 1).
to_wire = STRIP.to_wire
#: Strip current of a frame, mA.
frame_ma = STRIP.frame_ma
#: ``frame_ma`` of panels already turned into wire bytes (``to_wire``): the node does not convert a frame twice.
wire_ma = STRIP.wire_ma


# ---------------------------------------------------------------- tint
#: Слот ``tint`` сцены лица для LLM: множитель RGB глаз и рта (палитра, не свободный цвет). База - тёплый
#: белый ``EYE`` (25, 21, 9): красный = (25, 3, 1), холод = (7, 15, 20). ``rainbow`` - ``rainbow_tint(t)``.
TINTS = {
    'warm': (1.0, 0.8, 0.5),
    'cold': (0.3, 0.7, 2.2),
    'red': (1.0, 0.15, 0.1),
    'green': (0.2, 1.0, 0.3),
    'blue': (0.1, 0.5, 2.5),
    'purple': (1.0, 0.2, 2.0),
}
RAINBOW_PERIOD_S = 4.0


def rainbow_tint(t):
    """Множитель радуги: оттенок обходит круг за ``RAINBOW_PERIOD_S``; синий канал усилен под тёплую базу."""
    h = (t / RAINBOW_PERIOD_S) % 1.0 * 6.0
    x = 1.0 - abs(h % 2.0 - 1.0)
    r, g, b = [(1, x, 0), (x, 1, 0), (0, 1, x), (0, x, 1), (x, 0, 1), (1, 0, x)][int(h) % 6]
    return (r * 1.0, g * 1.2, b * 2.7)


def tint_of(slot, t):
    """Множитель RGB по слоту ``tint`` (None - без оттенка)."""
    if slot is None:
        return None
    return rainbow_tint(t) if slot == 'rainbow' else TINTS[slot]


# ---------------------------------------------------------------- gaze
GAZE_FULL_DEG = 60.0          # speaker this far off the nose -> pupils at the edge
GAZE_MAX_PX = 2.2


def gaze_px(deg: float) -> float:
    """Direction to the speaker (degrees off the robot's nose, + = robot's left)
    -> pupil offset in viewer space: the robot's left is the viewer's right (+)."""
    return clamp(deg / GAZE_FULL_DEG * GAZE_MAX_PX, -GAZE_MAX_PX, GAZE_MAX_PX)


GAZE_FULL_UP_DEG = 35.0       # a head raised this far -> pupils at the upper edge
GAZE_MAX_UP_PX = 1.8


def gaze_up_px(deg: float) -> float:
    """How far up to look (degrees, + = up) -> pupil offset down the panel, so up is minus."""
    return clamp(-deg / GAZE_FULL_UP_DEG * GAZE_MAX_UP_PX, -GAZE_MAX_UP_PX, GAZE_MAX_UP_PX)


def led_gaze(ctx, gx: float, gy: float, keep: float = 0.0):
    """Where the pupils go when the scene itself looks at (gx, gy). Behind the operator's head
    (``ctx.gaze_up_deg`` is known) - exactly there; at a speaker - at them, keeping the ``keep`` share of the scene's
    own sideways life; nobody to look at - as the scene drew it."""
    if ctx.gaze_deg is None:
        return gx, gy
    if ctx.gaze_up_deg is None:
        return gaze_px(ctx.gaze_deg) + gx * keep, gy
    return gaze_px(ctx.gaze_deg), gaze_up_px(ctx.gaze_up_deg)
