"""Talking: one mouth — lips by the vowel, as in the «Весна» clip — and the acting of the eyes.

The envelope is synthetic for the lab preview (syllables); live, the lips follow ``ticks.ctx.mouth_level`` and
``ticks.ctx.mouth_wide`` — the real voice (ADR-0150 §5.5.4), a song too.
"""
from __future__ import annotations

import random
from dataclasses import replace

from . import eye_effects as FX
from .face import FPS, Eye, Frame, Mouth, apply_blink, blink_curve, col, draw_eye, draw_mouth, ease_io, gaze_px

#: Vowel of the envelope window (``SpeechEnvelope.vowel_hint``) -> lips: (how far they open on a loud sound, how wide
#: they stretch). «М» is the closed lips of «м», «п», «б».
VOWELS = {'A': (1.0, 0.50), 'O': (0.80, 0.18), 'E': (0.62, 0.76), 'U': (0.42, 0.02), 'I': (0.36, 0.98),
          'M': (0.0, 0.42)}
#: ``vowel_hint`` -> letter; 0 is «no vowel here»: the lips keep the last one.
VOWEL_OF_HINT = {1: 'A', 2: 'O', 3: 'E', 4: 'U', 5: 'I', 6: 'M'}
#: Width of the lips at rest, and the share of the step to a new width per 40 ms.
REST_WIDE, WIDE_STEP = 0.42, 0.5
#: Corners of the lips by the tone of the reply: a speaking mouth is almost straight, a merry one smiles.
SMILE = {'neutral': 0.12, 'excited': 0.12, 'happy': 0.6, 'love': 0.5, 'bloom': 0.5, 'sad': -0.7, 'cry': -0.7,
         'angry': -0.4}
#: Tones whose eyes are a picture of their own (``eye_effects``): the mouth under them goes on speaking.
PICTURE_EYES = {'love': FX.heart_eyes, 'bloom': FX.flower_eyes, 'cry': FX.crying_eyes}
#: Tones that change the lids and the colour of the usual eyes.
TONE_EYES = {
    'happy': dict(arc=1.0),
    'excited': dict(top=0.0),
    'sad': dict(top=2.3, slant=-2.6, gy=1.2, bright=0.8),
    'angry': dict(top=1.2, slant=2.3, gy=0.4, color=col(25, 5, 0)),
    'sleepy': dict(top=3.2, gy=0.5, bright=0.85),
}


def frames(T):
    return [i / FPS for i in range(int(round(T * FPS)))]


# ------------------------------------------------------------ speech model
def speech(rng, T, phrase_pause=(0.45, 0.8)):
    """Syllables grouped into words and phrases. Returns (events, phrases).
    event = (t, dur, amp, vowel, stressed)."""
    ev, phrases = [], []
    t = 0.25
    while t < T - 0.6:
        p0 = t
        for _ in range(rng.randint(2, 5)):                 # words
            n = rng.randint(1, 3)
            stress = rng.randrange(n)
            for k in range(n):
                dur = rng.uniform(0.12, 0.22)
                amp = rng.uniform(0.55, 0.8) if k != stress else rng.uniform(0.85, 1.0)
                vowel = rng.choices(['A', 'O', 'E', 'I', 'U'], [0.34, 0.20, 0.18, 0.18, 0.10])[0]
                ev.append((t, dur, amp, vowel, k == stress))
                t += dur
            t += rng.uniform(0.04, 0.12)
        phrases.append((p0, t))
        t += rng.uniform(*phrase_pause)
    return ev, phrases


def spoken(ev, T):
    """(openness, width, stressed) per frame, smoothed like an audio follower."""
    o, w, out = 0.0, REST_WIDE, []
    for t in frames(T):
        target, wide, st = 0.0, REST_WIDE, False
        for (s, d, amp, vowel, stressed) in ev:
            if s <= t < s + d:
                p = (t - s) / d
                height, wide = VOWELS[vowel]
                target = height * (amp if p < 0.65 else amp * 0.3)
                st = stressed and p < 0.35
                break
        o += (target - o) * (0.6 if target > o else 0.35)          # fast attack, slower release
        w += (wide - w) * WIDE_STEP
        out.append((o, w, st))
    return out


# ------------------------------------------------------------ face acting
def acting(t, phrases, stressed, rng_seed):
    """Eyes while talking: look at the listener, glance away at some phrase
    starts (recalling), wide open + nod on stressed syllables, blink at the
    end of every phrase."""
    e = Eye(top=0.7)
    for i, (p0, p1) in enumerate(phrases):
        r = random.Random(rng_seed * 31 + i)
        if r.random() < 0.55 and p0 <= t < p0 + 0.45:
            k = ease_io((t - p0) / 0.08) if t < p0 + 0.08 else (1 - ease_io((t - p0 - 0.33) / 0.12) if t > p0 + 0.33 else 1)
            side = -1 if r.random() < 0.5 else 1
            e = replace(e, gx=1.8 * side * k, gy=-1.3 * k)
        if p0 <= t < p1 and r.random() < 0.3:
            # small drift toward one side during the phrase
            e = replace(e, gx=e.gx or (1 if i % 2 else -1) * ease_io((t - p0 - 0.8) / 0.2))
    if stressed:
        e = replace(e, top=0.0)        # brows up on the stressed syllable
    k = max((blink_curve(t, p1 + 0.04, 0.2) for (_, p1) in phrases), default=0.0)
    return apply_blink(e, k)


def lips(level, wide, tone='neutral') -> Mouth:
    """The mouth of any voice: openness and width come from the envelope, the corners — from the tone."""
    return Mouth(open=level, wide=wide, smile=SMILE.get(tone, SMILE['neutral']))


def talking(ticks, seed=6, T=10.0, mood='neutral', phrase_pause=(0.45, 0.8)):
    """Live: lips by the voice (``ctx.mouth_level``, ``ctx.mouth_wide``), tone by ``ctx.mood``,
    eyes keep acting on the synthetic phrase timeline and look at the speaker."""
    rng = random.Random(seed)
    ev, phrases = speech(rng, T, phrase_pause)
    said = spoken(ev, T)
    for t in ticks:
        level, wide, stressed = said[min(int(t * FPS + 0.5), len(said) - 1)]
        c = ticks.ctx
        md = mood if c.mood == 'neutral' else c.mood
        e = acting(t, phrases, stressed, seed)
        if c.gaze_deg is not None:
            e = replace(e, gx=gaze_px(c.gaze_deg) + e.gx * 0.5)
        if md in TONE_EYES:
            e = replace(e, **TONE_EYES[md])
        if c.mouth_level is not None:
            level, wide = c.mouth_level, c.mouth_wide
        f = Frame()
        draw_eye(f.eye_l, e, 'l')
        draw_eye(f.eye_r, e, 'r')
        if md in PICTURE_EYES:
            PICTURE_EYES[md](t, f, c.beat_phase)
        draw_mouth(f.mouth, lips(level, wide, md))
        yield f
