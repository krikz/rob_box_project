"""Face scenes: generators of Frames driven by ``ticks`` (see ``scene.py``).

Every scene is ``fn(ticks, ..., T)``: setup for one pass of ``T`` seconds, then
``for t in ticks: ... yield f``. Live values (speaker direction, mouth level,
beat) come from ``ticks.ctx``. Rear is filled by the scene runner unless the
scene owns it (music, driving)."""
from __future__ import annotations

import math
import random

from dataclasses import replace

import numpy as np

from led_matrix_effects import hue
from led_matrix_effects import lamps as R

from . import eye_effects as FX
from . import talk as TK
from . import vehicles as V
from .scene import SceneSpec
from .face import (EYE, EYE_MASK, Eye, Frame,
                   Mouth, Track, apply_blink, blink_curve, clamp, col, draw_bars, draw_eye,
                   draw_mouth, ease_io, gaze_at, gaze_px, lerp, schedule_blinks,
                   schedule_saccades)

#: Lips at rest: a short calm line, a little dimmer than the eyes.
REST = Mouth(bright=0.75)
#: Lips of a robot in a good mood that does nothing: the corners are one LED up, a shade of a smile.
CALM = Mouth(wide=0.68, smile=1.2, bright=0.75)


def put_face(f: Frame, el: Eye, er: Eye, m: Mouth = REST):
    draw_eye(f.eye_l, el, 'l')
    draw_eye(f.eye_r, er, 'r')
    draw_mouth(f.mouth, m)


def blinked(e, t, blinks, dur=0.22):
    k = max((blink_curve(t, b, dur) for b in blinks), default=0.0)
    return apply_blink(e, k)


# ============================================================ IDLE
def looking(gx=0.0, gy=0.0, **more) -> Eye:
    """An open eye: the upper lid follows a glance down, as a living one does."""
    return Eye(**{'gx': gx, 'gy': gy, 'top': 0.45 * max(0.0, gy), **more})


def idle_stare(ticks, seed=1, T=16.0):
    rng = random.Random(seed)
    blinks = schedule_blinks(rng, T)
    sac = schedule_saccades(rng, T)
    look_t = 7.0
    smirk = Track(0.0).hold(10.2).to(10.5, 1.0).hold(11.6).to(12.0, 0.0)
    for t in ticks:
        gx, gy = gaze_at(sac, t)
        # slow look-around: left ... right ... back
        if look_t <= t < look_t + 2.6:
            p = (t - look_t) / 2.6
            gx, gy = -2.6 * math.sin(p * math.pi * 2), 0.0
        if ticks.ctx.gaze_deg is not None:      # someone speaks: look at them, keep small saccades
            gx = gaze_px(ticks.ctx.gaze_deg) + gx * 0.25
        e = blinked(looking(gx, gy), t, blinks)
        f = Frame()
        put_face(f, e, e, replace(CALM, smirk=smirk(t)))
        yield f


def yawning(y) -> Mouth:
    """Lips of a yawn, ``y`` 0..1; a bored mouth is a flat line."""
    return Mouth(open=y, wide=lerp(0.42, 0.30, y), smile=lerp(-0.3, 0.0, y), bright=lerp(0.75, 1.0, y))


def idle_bored(ticks, seed=2, T=14.0):
    rng = random.Random(seed)
    blinks = [b for b in schedule_blinks(rng, T, 3.5, 7.0, 0.0) if not (5.0 < b < 8.8)]
    drift = Track(0.0).to(2.0, -2.0).hold(4.0).to(5.0, 1.0).hold(9.5).to(11.0, 2.5).hold(13.0).to(14.0, 0.0)
    yawn = Track(0.0).hold(5.4).to(6.4, 1.0).hold(7.4).to(8.2, 0.0)
    for t in ticks:
        y = yawn(t)
        e = blinked(Eye(top=lerp(2.6, 4.6, y), gx=drift(t), gy=0.6, bright=0.9), t, blinks, 0.4)
        f = Frame()
        put_face(f, e, e, yawning(y))
        yield f


# ============================================================ LISTENING
LISTENING_PERK_S = 0.35


def listening(ticks, seed=3, T=9.0):
    rng = random.Random(seed)
    blinks = schedule_blinks(rng, T, 3.0, 6.0, 0.0)
    perk = Track(2.2).to(0.18, 0.0).to(LISTENING_PERK_S, 0.0)
    # preview: the speaker moves from viewer-right to viewer-left at t=4.5;
    # live, the target is the DOA of the speaker (ticks.ctx.gaze_deg)
    target = Track(1.6).hold(4.5).to(4.62, -1.6)
    nods = [2.2, 6.4]
    for t in ticks:
        jitter = 0.5 if (int(t * 1.3) % 3 == 1) else 0.0
        nod = max((math.sin(math.pi * (t - n) / 0.4) for n in nods if n <= t < n + 0.4), default=0.0)
        gx = target(t) if ticks.ctx.gaze_deg is None else gaze_px(ticks.ctx.gaze_deg)
        e = blinked(Eye(top=perk(t) + 1.4 * nod, gx=gx + jitter, gy=-0.4), t, blinks)
        f = Frame()
        put_face(f, e, e, CALM)
        yield f


# ============================================================ THINKING
_COLUMN = np.arange(25)
#: The light that runs along the lips of a thinking face: there and back in this many seconds.
RUN_S = 1.8


def running_light(arr, t):
    """A spark runs along the dim line of the lips, there and back."""
    draw_mouth(arr, Mouth(wide=0.86, smile=0.15, bright=0.3))
    spot = 12 + 10.5 * math.sin(math.tau * t / RUN_S)
    arr *= 1.0 + 2.33 * np.exp(-((_COLUMN - spot) / 2.0) ** 2)[None, :, None]


def thinking_teeth(ticks, seed=4, T=8.0):
    rng = random.Random(seed)
    blinks = schedule_blinks(rng, T, 2.5, 4.5, 0.0)
    glance = Track(1.6).hold(2.5).to(2.7, -1.2).hold(4.0).to(4.2, 1.6).hold(6.5).to(6.7, -1.2).hold(7.8).to(8.0, 1.6)
    for t in ticks:
        gx = glance(t)
        f = Frame()
        put_face(f, blinked(Eye(top=2.4, slant=-0.6, gx=gx, gy=-1.6), t, blinks),       # sceptical squint
                 blinked(Eye(gx=gx, gy=-1.6), t, blinks))
        running_light(f.mouth, t)
        yield f


def thinking_orbit(ticks, seed=5, T=8.0):
    for t in ticks:
        a = t * math.tau / 1.3
        e = Eye(gx=math.cos(a) * 1.9, gy=math.sin(a) * 1.6)
        f = Frame()
        put_face(f, e, e, Mouth(wide=0.5, smile=0.0, tilt=0.9 * math.sin(t * math.tau / 2.6), bright=0.8))
        yield f


# ============================================================ EMOTIONS
def laughing(k, pulse) -> Mouth:
    """An open smile, ``k`` 0..1 on its way; ``pulse`` 0..1 is a «ha»."""
    return Mouth(open=k * (0.58 + 0.34 * pulse), wide=lerp(0.42, 0.62, k), smile=lerp(0.5, 0.75, k))


def happy(ticks, seed=7, T=6.0):
    k = Track(0.0).to(0.25, 1.0)
    for t in ticks:
        kk = k(t)
        giggle = 0.5 + 0.5 * math.sin(t * math.tau * 4.0) if t < 2.2 else 0.25 + 0.25 * math.sin(t * math.tau * 0.5)
        e = Eye(arc=kk)
        f = Frame()
        put_face(f, e, e, laughing(kk, giggle))
        yield f


def wink(ticks, seed=8, T=5.0):
    w = Track(0.0).hold(0.8).to(0.95, 1.0).hold(1.5).to(1.7, 0.0)
    smirk = Track(0.0).hold(0.8).to(1.0, 1.0).hold(3.4).to(3.8, 0.0)
    for t in ticks:
        f = Frame()
        put_face(f, Eye(gx=1), Eye(gx=1, arc=w(t)), Mouth(wide=0.5, smile=0.4, smirk=smirk(t)))
        yield f


def sorrowful(d) -> Eye:
    """Lids like a roof, a look down; ``d`` 0..1 on the way there."""
    return Eye(top=2.3 * d, slant=-2.6 * d, gy=1.2 * d, bright=lerp(1, 0.8, d))


def sad(ticks, seed=9, T=7.0):
    blinks = [1.2, 4.6]
    droop = Track(0.0).to(0.6, 1.0)
    for t in ticks:
        d = droop(t)
        e = blinked(sorrowful(d), t, blinks, 0.5)
        f = Frame()
        lip = 0.05 * abs(math.sin(9.0 * t))               # the lips tremble
        put_face(f, e, e, Mouth(open=lip, wide=lerp(0.42, 0.62, d), smile=lerp(0.5, -1.5, d), bright=lerp(1, 0.85, d)))
        if 2.4 < t < 4.4:                                  # a single tear from the viewer-left eye
            FX.drop(f.eye_l, (t - 2.4) / 2.0)
        yield f


def wailing(t, k=1.0) -> Mouth:
    """The mouth of a loud cry: wide open, corners down, shaking."""
    shiver = 0.5 + 0.5 * math.sin(19.0 * t) * math.sin(7.3 * t)
    return Mouth(open=k * lerp(0.72, 1.0, shiver), wide=lerp(0.36, 0.46, shiver), smile=-0.55)


def crying(ticks, seed=22, T=7.0):
    """Sobs aloud, then squeezes the eyes shut and starts again."""
    for t in ticks:
        f = Frame()
        shut = 4.2 <= t < 6.0
        (FX.squeezed_eyes if shut else FX.crying_eyes)(t, f)
        draw_mouth(f.mouth, wailing(t, ease_io(t / 0.3)))
        yield f


def in_love(ticks, seed=23, T=6.0):
    """Hearts for eyes: they beat with the track when one plays."""
    for t in ticks:
        f = Frame()
        put_face(f, Eye(), Eye())
        FX.heart_eyes(t, f, ticks.ctx.beat_phase)
        draw_mouth(f.mouth, laughing(ease_io(t / 0.4), 0.25 + 0.25 * math.sin(t * math.tau * 0.6)))
        yield f


def blooming(ticks, seed=24, T=8.0):
    """Flowers open in the eyes, as in the spring of the clip."""
    for t in ticks:
        f = Frame()
        put_face(f, Eye(), Eye())
        FX.flower_eyes(t, f)
        draw_mouth(f.mouth, laughing(ease_io((t - 0.4) / 0.6), 0.15 + 0.15 * math.sin(t * math.tau * 0.4)))
        yield f


def angry(ticks, seed=10, T=6.0):
    k = Track(0.0).to(0.2, 1.0)
    red = col(25, 5, 0)
    for t in ticks:
        kk = k(t)
        e = Eye(top=1.2 * kk, slant=2.3 * kk, gy=0.4, color=EYE * (1 - kk) + red * kk)
        f = Frame()
        put_face(f, e, e, Mouth(open=0.8 * kk, wide=lerp(0.42, 0.95, kk), smile=lerp(0.5, -0.12, kk), teeth=True))
        if (t < 1.2 or 3.4 < t < 3.9) and int(t * 12) % 2:         # grinds its teeth
            f.mouth[:] = np.roll(f.mouth, 1, axis=1)
        yield f


def surprised(ticks, seed=11, T=5.0):
    for t in ticks:
        f = Frame()
        if t < 0.12:
            e, m = apply_blink(Eye(), 1.0), REST
        else:
            relax = ease_io((t - 3.2) / 0.8)
            e = Eye(pupil=1 if relax < 0.5 else 2)
            m = Mouth(open=0.95 * (1 - relax), wide=lerp(0.14, 0.42, relax), smile=0.5 * relax,
                      bright=lerp(1.0, 0.75, relax))
        put_face(f, e, e, m)
        yield f


def _lip_trill(cycle, profile, row):
    """Four short exhales per loop. The lower lip follows the upper one frame later at 25 fps."""
    breath = cycle % 1.0
    pressure = ease_io(breath / 0.12) * ease_io((0.88 - breath) / 0.24)
    pulse = math.tau * (6 * breath + 0.14 * math.sin(math.tau * breath))
    upper = np.clip(0.35 - 0.7 * math.cos(pulse), 0.0, 1.0)
    lower = np.clip(0.35 - 0.7 * math.cos(pulse - 1.0), 0.0, 1.0)
    # Pinch the corners and keep the two coloured lips visible even at full extension.
    top = 2 - profile * (0.55 + 1.45 * pressure * upper)
    bottom = 2 + profile * (0.55 + 1.45 * pressure * lower)
    distance = np.minimum(abs(row - top), abs(row - bottom))
    return np.clip(1.35 - distance, 0, 1)


def hypnotoad(ticks, T=6.0):
    """Keep the gaze fixed. Deform the pupil boundary, with one eye trailing the other."""
    y, x = np.mgrid[:8, :8] - 3.5
    radius, angle = np.hypot(x, y), np.arctan2(y, x)
    row, column = np.mgrid[:5, :25]
    profile = np.clip(1 - ((column - 12) / 11.5) ** 2, 0, 1)
    grille = np.where(column % 4 == 0, 0.55, 1.0) * (profile > 0)
    wave = np.hypot(column - 12, 1.5 * (row - 2)) / 13.5
    for t in ticks:
        f = Frame()
        phase = math.tau * t / T
        for eye, offset in ((f.eye_l, 0.0), (f.eye_r, 1.9)):
            # Two lobes stretch the pupil into an oval, three pull it into a rounded triangle.
            stretch = 0.5 + 0.5 * math.cos(8 * phase + offset)
            oval = (0.25 + 0.4 * stretch) * np.cos(2 * angle - 7 * phase - offset)
            wobble = (0.5 - 0.3 * stretch) * np.sin(3 * angle + 5 * phase + offset)
            edge = radius - (2.1 + oval + wobble + 0.09 * math.sin(9 * phase + offset))
            # Stagger the red and green ramps to keep a soft ember rim on the 8x8 grid.
            eye[:, :, 0] = 25 * np.clip(edge + 0.45, 0, 1) * EYE_MASK
            eye[:, :, 1] = 19 * np.clip(edge - 0.35, 0, 1) * EYE_MASK
        lips = _lip_trill(4 * t / T, profile, row)
        f.mouth[:] = (20 * grille * lips)[..., None] * hue(wave - 3 * t / T + 0.75)
        yield f


# ============================================================ SLEEP / WAKE
Z = ["###", ".#.", "###"]


def sleep(ticks, seed=12, T=9.0):
    for t in ticks:
        phase = math.sin(t * math.tau / 3.6)
        breath = 0.5 + 0.5 * phase
        f = Frame()
        e = Eye(arc=-1.0, bright=0.5 * (0.45 + 0.55 * breath))
        snore = 0.4 * ease_io((phase - 0.6) / 0.3)
        put_face(f, e, e, Mouth(open=snore, wide=lerp(0.3, 0.06, snore / 0.4), smile=0.2, bright=0.3 + 0.1 * breath))
        # one z at a time drifts up and to the right above the viewer-right eye
        p = (t / 2.2) % 1.0
        x = int(2 + p * 4)
        y = int(round(1.5 - p * 4))
        k = math.sin(p * math.pi)
        for dy, row in enumerate(Z):
            for dx, ch in enumerate(row):
                yy, xx = y + dy - 1, x + dx
                if ch == '#' and 0 <= yy < 3 and 0 <= xx < 8:
                    f.eye_r[yy, xx] = col(9, 12, 25) * k
        yield f


def sleepy(ticks, seed=25, T=9.0):
    """Fights sleep: the lids slide down, a start, down again, a yawn."""
    lid = Track(1.6).to(2.6, 5.2).hold(2.9).to(3.05, 0.8).hold(3.5).to(5.6, 5.4).hold(5.9).to(6.1, 2.4)
    lid.hold(8.2).to(9.0, 1.6)
    yawn = Track(0.0).hold(6.1).to(6.9, 1.0).hold(7.6).to(8.3, 0.0)
    for t in ticks:
        y = yawn(t)
        e = Eye(top=max(lid(t), 4.8 * y), gy=0.5, bright=0.85)
        f = Frame()
        put_face(f, e, e, yawning(y))
        yield f


def wakeup(ticks, seed=13, T=6.0):
    open_ = Track(0.0).hold(0.6).to(0.75, 0.15).hold(1.0).to(1.35, 1.0)
    look = Track(0.0).hold(1.8).to(1.9, -2.0).hold(2.5).to(2.6, 2.0).hold(3.1).to(3.2, 0.0)
    yawn = Track(0.0).hold(3.6).to(4.3, 1.0).hold(4.9).to(5.4, 0.0)
    blinks = [3.25, 3.55]
    for t in ticks:
        y = yawn(t)
        e = blinked(apply_blink(Eye(top=1.6 * y, gx=look(t)), 1.0 - open_(t)), t, blinks)
        f = Frame()
        put_face(f, e, e, yawning(y) if y > 0 else REST)
        if t < 1.6:   # the line of the lips grows from its middle
            f.mouth[:, np.abs(_COLUMN - 12) > t / 1.6 * 8] = 0
        if t < 0.6:   # CRT line warms up
            k = t / 0.6
            w = int(1 + k * 3.5)
            for arr in (f.eye_l, f.eye_r):
                arr[:] = 0
                arr[3:5, 4 - w:4 + w] = EYE * (0.3 + 0.7 * k)
        yield f


# ============================================================ SILENCE
#: Скотч на рту: тело, кромки и загнутый уголок справа (уровни 0..25, драйвер на 25/255).
TAPE, TAPE_EDGE, TAPE_CORNER = col(12, 11, 8), col(17, 16, 12), col(21, 20, 15)


def tape_mouth(f, t):
    """Полоса скотча через весь рот (строки 1..3, колонки 1..23); раз в ~5 с «мм-мм»: полоса дёргается на пиксель."""
    mm = f.mouth
    mm[:] = 0
    shake = 1 if (t % 5.0) < 0.5 and int(t * 12) % 2 else 0     # попытка что-то сказать
    mm[1:4, 1 + shake:24 + shake] = TAPE
    mm[1, 1 + shake:24 + shake] = TAPE_EDGE
    mm[3, 1 + shake:24 + shake] = TAPE_EDGE
    mm[0, 22 + shake:24 + shake] = TAPE_CORNER                  # уголок скотча отклеился
    mm[2, 6 + shake:19 + shake] = TAPE * 1.25                   # блик по середине полосы


def taped_mouth(ticks, seed=21, T=8.0):
    """Тишина (#3984): рот заклеен скотчем, глаза тяжёлые и косятся на говорящего; вместо «слушаю»."""
    rng = random.Random(seed)
    blinks = schedule_blinks(rng, T, 3.0, 6.0, 0.0)
    glance = Track(0.0).hold(2.0).to(2.3, -1.5).hold(4.0).to(4.3, 1.5).hold(6.0).to(6.4, 0.0)
    for t in ticks:
        gx = gaze_px(ticks.ctx.gaze_deg) if ticks.ctx.gaze_deg is not None else glance(t)
        e = blinked(Eye(top=2.2, slant=-0.4, gx=gx, gy=0.6, bright=0.85), t, blinks, 0.3)
        f = Frame()
        put_face(f, e, e)
        tape_mouth(f, t)
        yield f


# ============================================================ MUSIC
def beat_time(ticks, t, bpm):
    """(bpm, beat clock in seconds): live tempo and phase of the playing track
    from ``ticks.ctx`` when known, else counted from the scene start (preview)."""
    c = ticks.ctx
    bpm = c.bpm or bpm
    if c.beat_phase is None:
        return bpm, t
    return bpm, c.beat_phase * 60.0 / bpm


#: Speed and phase of every imagined band, bass first: bars of a track whose levels nobody measures.
_BANDS = tuple((2.1 + 0.9 * k, 1.7 * k * k) for k in range(8))


def imagined_bands(t, bpm):
    """Eight bands by the beat alone: the bass jumps on the beat, the highs flutter (no ``/voice/music/levels``)."""
    kick = math.exp(-4.5 * (t * bpm / 60.0 % 1.0))
    return tuple(
        clamp(0.30 + 0.20 * math.sin(speed * 2.0 * t + phase) + 0.16 * math.sin(speed * 5.3 * t + 2 * phase)
              + kick * (0.60 - 0.08 * k), 0.0, 1.0)
        for k, (speed, phase) in enumerate(_BANDS))


def equalizer(f, ticks, t, bpm):
    """The mouth of a playing track: real levels of the sound when they come, else the beat."""
    draw_bars(f.mouth, ticks.ctx.bands or imagined_bands(t, bpm))


def _singing(t, ctx, singer) -> Frame:
    """The robot itself sings: lips and eyes by the voice, on a long loud note the eyes close with pleasure."""
    f = Frame()
    e = singer.eye(t, ctx.voice, ctx.mouth_level or 0.0, Eye(top=TK.LID, arc=ease_io(ctx.choir_squint)))
    put_face(f, e, e, TK.lips(ctx.mouth_level or 0.0, ctx.mouth_wide))
    return f


def push_of(beat: float) -> float:
    """0..1, how hard the beat pushes the face: in full on the beat, a third of it an eighth later."""
    return math.exp(-4.5 * (beat % 1.0))


def _grooving(ticks, tb, bpm) -> Frame:
    """The robot listens: a nod on every beat, a glance from side to side every other one, bars for a mouth."""
    f = Frame()
    beat = tb * bpm / 60.0
    side = 1 if int(beat // 2) % 2 == 0 else -1
    push = push_of(beat)
    e = Eye(top=2.4 * push, gy=push, gx=1.6 * side * ease_io((beat % 2.0) / 0.25))
    put_face(f, e, e)
    equalizer(f, ticks, tb, bpm)
    return f


#: The lips of a song turn into the bars of its instrumental part, and back, in this many seconds.
VOICE_CHANGE_S = 0.24


def music_groove(ticks, seed=14, T=8.0, bpm=118):
    singer = TK.Acting(random.Random(seed), T)
    voice, last = None, 0.0                 # share of the singing face; None until the first frame
    for t in ticks:
        bpm_, tb = beat_time(ticks, t, bpm)
        sings = ticks.ctx.mouth_level is not None
        step = (t - last) / VOICE_CHANGE_S
        voice = float(sings) if voice is None else clamp(voice + (step if sings else -step), 0.0, 1.0)
        last = t
        f = _singing(t, ticks.ctx, singer) if voice > 0 else _grooving(ticks, tb, bpm_)
        if 0 < voice < 1:
            other = _grooving(ticks, tb, bpm_)
            for panel in ('eye_l', 'eye_r', 'mouth'):
                setattr(f, panel, lerp(getattr(other, panel), getattr(f, panel), voice))
        f.rear_l, f.rear_r = R.speaker_rings(tb, bpm_)
        yield f


def music_shades(ticks, seed=15, T=8.0, bpm=118):
    for t in ticks:
        bpm_, tb = beat_time(ticks, t, bpm)
        beat = tb * bpm_ / 60.0
        drop = clamp(t / 0.7, 0, 1)
        bar_ph = (beat % 4) / 4
        glint = bar_ph * 16 - 4 if bar_ph < 0.6 else -1
        worn = drop >= 1
        e = Eye(shades=drop, glint=glint if worn else -1, lift=push_of(beat) if worn else 0.0)
        f = Frame()
        put_face(f, e, e)
        equalizer(f, ticks, tb, bpm_)
        f.rear_l, f.rear_r = R.disco(tb, bpm_)
        yield f


def music_vibe(ticks, seed=16, T=8.0, bpm=96):
    """Eyes closed with pleasure; every eight beats it peeps out."""
    for t in ticks:
        bpm_, tb = beat_time(ticks, t, bpm)
        beat = tb * bpm_ / 60.0
        peep = ease_io((beat % 8.0 - 6.0) / 0.4) * ease_io((8.0 - beat % 8.0) / 0.4)
        push = push_of(beat)
        e = Eye(arc=1.0 - peep, lift=push, bright=0.86 + 0.14 * push)
        f = Frame()
        put_face(f, e, e)
        equalizer(f, ticks, tb, bpm_)
        f.rear_l, f.rear_r = R.eq_bars(tb, bpm_)
        yield f


# ============================================================ SYSTEM
X_EYE = [
    "##....##",
    ".##..##.",
    "..####..",
    "...##...",
    "..####..",
    ".##..##.",
    "##....##",
    "........",
]


def error(ticks, seed=17, T=5.0):
    for t in ticks:
        f = Frame()
        on = (t % 1.0) < 0.7
        for arr in (f.eye_l, f.eye_r):
            for y, row in enumerate(X_EYE):
                for x, ch in enumerate(row):
                    if ch == '#' and on:
                        arr[y, x] = col(25, 2, 0)
        draw_mouth(f.mouth, Mouth(wide=0.7, smile=-1.3, bright=0.8))
        if (t % 1.3) < 0.35:      # glitch: rows slide
            g = random.Random(int(t * 20))
            for y in range(5):
                f.mouth[y] = np.roll(f.mouth[y], g.randint(-3, 3), axis=0)
            f.mouth[:, :, 1:] *= 0.4
        yield f


def battery_mouth(f, level, color, blink_on=True):
    mm = f.mouth
    mm[:] = 0
    frame_c = col(12, 12, 12)
    mm[0, 3:21] = frame_c
    mm[4, 3:21] = frame_c
    mm[1:4, 3] = frame_c
    mm[1:4, 20] = frame_c
    mm[1:4, 21] = 0
    mm[2, 21] = frame_c
    cells = int(round(level * 8))
    for c in range(8):
        x0 = 5 + c * 2
        if c < cells and blink_on:
            mm[1:4, x0] = color


def low_battery(ticks, seed=18, T=6.0):
    for t in ticks:
        e = blinked(Eye(top=3.0, gy=0.8, bright=0.7), t, [1.5, 4.0], 0.6)
        f = Frame()
        put_face(f, e, e)
        battery_mouth(f, 1 / 8, col(25, 1, 0), (t % 1.0) < 0.55)
        yield f


def charging(ticks, seed=19, T=6.0):
    for t in ticks:
        e = Eye(arc=1.0, bright=0.7)
        f = Frame()
        put_face(f, e, e)
        lvl = 0.375 + ((t % 2.0) / 2.0) * 0.625
        battery_mouth(f, lvl, col(2, 22, 4))
        yield f


# ============================================================ DRIVING
def brake(ticks, T=4.0):
    for t in ticks:
        k = 1.0 if (t % 2.0) < 1.4 else 0.0
        e = Eye(top=1.9 * k)
        f = Frame()
        put_face(f, e, e, Mouth(wide=0.6, smile=-1.2 * k, bright=0.8))
        f.rear_l, f.rear_r = R.taillight(t, brake=k)
        yield f


# ============================================================ HOLIDAY celebrate
DIGITS = {
    '0': ["###", "#.#", "#.#", "#.#", "###"], '2': ["###", "..#", "###", "#..", "###"],
    '7': ["###", "..#", ".#.", ".#.", ".#."], '1': [".#.", "##.", ".#.", ".#.", "###"],
}


def new_year_eve(ticks, seed=20, T=8.0):
    fw = R.Fireworks(seed)
    text = "2027"
    for t in ticks:
        e = Eye(arc=1.0)
        f = Frame()
        put_face(f, e, e, laughing(1.0, 0.5 + 0.5 * math.sin(t * math.tau * 2.4)))
        if 2.0 < t < 7.2:     # mouth flips to the year, digits drop in one by one
            f.mouth[:] = 0
            for i, ch in enumerate(text):
                appear = 2.0 + i * 0.35
                if t < appear:
                    continue
                dy = max(0, int((appear + 0.25 - t) * 20))
                x0 = 5 + i * 4
                c = [col(25, 4, 2), col(25, 18, 0), col(4, 22, 6), col(6, 12, 25)][i]
                sparkle = 1.0 if int(t * 6 + i) % 5 else 0.55
                for y, row in enumerate(DIGITS[ch]):
                    for x, chh in enumerate(row):
                        yy = y - dy
                        if chh == '#' and 0 <= yy < 5:
                            f.mouth[yy, x0 + x] = c * sparkle
        f.rear_l, f.rear_r = fw(t)
        yield f


def _s(fn, period, group, title, note, **kwargs):
    return SceneSpec(fn, period, group, title, note, kwargs)


#: Every scene the face can show: name -> generator, length of one pass, lab metadata.
SCENES = {
    'idle_stare': _s(idle_stare, 16.0, 'idle', 'Покой · «взгляд»', 'чуть улыбается; моргания 2–6 с, двойные, живой взгляд, осмотр, ухмылка; смотрит на говорящего по DOA'),
    'idle_bored': _s(idle_bored, 14.0, 'idle', 'Покой · «скучно»', 'через минуту тишины: веки ниже, зевок'),
    'listening': _s(listening, 9.0, 'listening', 'Слушает', 'веки поднимаются, зрачки на говорящего (DOA), кивок'),
    'thinking_teeth': _s(thinking_teeth, 8.0, 'thinking', 'Думает · «огонёк»', 'огонёк бежит по губам туда и обратно, прищур'),
    'thinking_orbit': _s(thinking_orbit, 8.0, 'thinking', 'Думает · «орбита»', 'зрачки по кругу, губы наискось «хмм»'),
    'talk': _s(TK.talking, 10.0, 'talking', 'Говорит',
               'губы по гласным: «а» широко, «о» кругло, «у» трубочкой, «и» растянуто, «м» сомкнуты; веки вверх на ударении, '
               'моргает в конце фразы'),
    'talk_happy': _s(TK.talking, 10.0, 'talking', 'Говорит · радостно',
                     'глаза ^^ подпрыгивают на ударении, губы улыбаются', mood='happy'),
    'happy': _s(happy, 6.0, 'emotion', 'Радость', 'глаза ^^, смеётся'),
    'in_love': _s(in_love, 6.0, 'emotion', 'Влюблён', 'сердца вместо глаз, бьются в такт треку'),
    'blooming': _s(blooming, 8.0, 'emotion', 'Расцвёл', 'в глазах раскрываются и вращаются цветы'),
    'wink': _s(wink, 5.0, 'emotion', 'Подмигнул', 'одним глазом + ухмылка'),
    'sad': _s(sad, 7.0, 'emotion', 'Грусть', 'веки домиком, взгляд вниз, губы дрожат, слеза'),
    'crying': _s(crying, 7.0, 'emotion', 'Плачет', 'слёзы ручьём, рот дрожит; зажмуривается «> <» и снова'),
    'angry': _s(angry, 6.0, 'emotion', 'Злость', 'веки клином, краснеет, скалит зубы и скрежещет'),
    'surprised': _s(surprised, 5.0, 'emotion', 'Удивление', 'моргнул — глаза распахнуты, зрачок-точка, «О»'),
    'hypnotoad': _s(hypnotoad, 6.0, 'emotion', 'Гипножаба',
                    'зрачки меняют форму вразнобой, радужные губы вибрируют на выдохе «бр-р-р»'),
    'victory': _s(V.victory, 6.0, 'emotion', 'Победа', 'глаза ^^, радуга по губам, салют и конфетти сзади'),
    'music_groove': _s(music_groove, 8.0, 'music', 'Музыка · «грув»', 'кивок на долю, эквалайзер от середины рта, кольца-динамики; поёт сам — губы по голосу'),
    'music_shades': _s(music_shades, 8.0, 'music', 'Музыка · «очки»',
                       'очки съезжают и подпрыгивают на долю, блик раз в такт, эквалайзер, диско'),
    'music_vibe': _s(music_vibe, 8.0, 'music', 'Музыка · «кайф»',
                     'глаза ^^ подпрыгивают на долю, раз в восемь долей выглянет, эквалайзер во рту и сзади'),
    'police_lights': _s(V.police, 7.2, 'emergency', 'Полиция',
                        'робот-патрульный: строгие глаза в отсветах, рот — балка: двойные вспышки, разбег, чередование'),
    'fire_truck': _s(V.fire_truck, 7.0, 'emergency', 'Пожарная', 'глаза — вращающиеся маяки, балка красно-белая, потом «огонь» во рту'),
    'ambulance': _s(V.ambulance, 6.0, 'emergency', 'Скорая', 'красный крест бьётся в такт пульсу, во рту кардиограмма, синие вспышки'),
    'road_service': _s(V.road_service, 6.0, 'emergency', 'Дорожная служба', 'жёлтые маяки, во рту табло со стрелками, сзади стрелки'),
    'roadworks_beacon': _s(V.roadworks_beacon, 4.8, 'emergency', 'Дорожные работы',
                           'янтарные проблесковые маячки вместо глаз и сзади: двойная вспышка слева (оранжевая), потом '
                           'справа (жёлтая), во рту жёлто-чёрная полосатая доска; тревога зоны безопасности (#4365)'),
    'turn_left': _s(V.turn, 4.0, 'driving', 'Поворот налево', 'глаз со стороны поворота мигает жёлтым, бегущая заливка сзади', side='left'),
    'turn_right': _s(V.turn, 4.0, 'driving', 'Поворот направо', 'то же зеркально', side='right'),
    'brake': _s(brake, 4.0, 'driving', 'Торможение', 'стоп-сигнал, прищур'),
    'accelerating': _s(V.accelerating, 5.0, 'driving', 'Разгон', 'прищур, оскал, сзади форсаж'),
    'sleep': _s(sleep, 9.0, 'system', 'Сон', 'веки «︶» дышат, z, похрапывает'),
    'sleepy': _s(sleepy, 9.0, 'emotion', 'Сонный', 'веки ползут вниз, вздрагивает, зевает'),
    'taped_mouth': _s(taped_mouth, 8.0, 'system', 'Тишина · «рот заклеен»',
                      'скотч на рту, тяжёлые веки, косится на говорящего, «мм-мм» раз в 5 с'),
    'wakeup': _s(wakeup, 6.0, 'system', 'Пробуждение', 'ЭЛТ-включение, губы вырастают из середины, зевок'),
    'error': _s(error, 5.0, 'system', 'Ошибка', 'глаза-крестики, глитч'),
    'low_battery': _s(low_battery, 6.0, 'system', 'Батарея садится', 'сонные веки, батарейка во рту'),
    'charging': _s(charging, 6.0, 'system', 'Зарядка', 'довольные глаза, батарейка наполняется'),
    'new_year_eve': _s(new_year_eve, 8.0, 'holiday', 'Новогодняя полночь', 'салют сзади, «2027» во рту'),
}

#: Names of the animation vocabulary (``rob_box_dialog.knowledge.KNOWN_ANIMATIONS``,
#: ``play_animation``) that are not scene names. ``thinking`` follows the node's ``thinking_design`` (decision В13).
LEGACY = {'idle': 'idle_stare', 'braking': 'brake', 'talking': 'talk', 'thinking': '{thinking}'}


def resolve(name, thinking='thinking_teeth'):
    """Scene name for a scene or v1 animation name; None when unknown."""
    key = str(name or '').strip().lower()
    key = LEGACY.get(key, key).format(thinking=thinking)
    return key if key in SCENES else None
