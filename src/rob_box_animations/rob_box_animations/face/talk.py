"""Talking: one mouth — lips by the vowel, as in the «Весна» clip — and the eyes that play the same voice.

The lab preview speaks with a made-up voice (syllables, words, phrases); live, the lips follow ``ticks.ctx.mouth_level``
and ``ticks.ctx.mouth_wide``, the eyes — ``ticks.ctx.voice``: the real voice (ADR-0150 §5.5.4), a song too.
"""
from __future__ import annotations

import math
import random
from dataclasses import replace

import numpy as np

from . import eye_effects as FX
from .face import (Eye, Frame, Mouth, apply_blink, blink_curve, col, draw_eye, draw_mouth, ease_io, gaze_at, led_gaze,
                   schedule_saccades)
from .voice import VoiceLine, VoiceNow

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


#: Upper lid of a talking eye between the accents: a little down, so that it has where to fly up from.
LID = 1.0


# ------------------------------------------------------------ a made-up voice
def imagined_voice(rng, T, phrase_pause=(0.45, 0.8)) -> VoiceLine:
    """Syllables grouped into words and phrases, in the windows of a real envelope."""
    middles = np.arange(0.02, T, 0.04)
    loud, hint = np.zeros(middles.size), np.zeros(middles.size, dtype=int)
    t = 0.25
    while t < T - 0.6:
        for _ in range(rng.randint(2, 5)):                 # words
            n = rng.randint(1, 3)
            stress = rng.randrange(n)
            for k in range(n):
                dur = rng.uniform(0.12, 0.22)
                amp = rng.uniform(0.55, 0.8) if k != stress else rng.uniform(0.85, 1.0)
                inside = (middles >= t) & (middles < t + dur)
                loud[inside] = np.where(middles[inside] < t + 0.65 * dur, amp, amp * 0.3)
                hint[inside] = rng.choices([1, 2, 3, 5, 4], [0.34, 0.20, 0.18, 0.18, 0.10])[0]
                t += dur
            t += rng.uniform(0.04, 0.12)
        t += rng.uniform(*phrase_pause)
    return VoiceLine(middles, loud, hint)


# ------------------------------------------------------------ face acting
class Acting:
    """Eyes of a talking face: they play the phrases of the voice, not a clock of their own.

    They look at the listener; before some phrases they glance aside — the robot recalls what to say — and come back with
    the first words. On an accented syllable the lids fly up. They blink where people do: when a phrase is over."""

    ASIDE = 0.45                       # share of the phrases that begin with a glance aside
    BLINK_S = 0.2
    BLINK_APART_S = 1.4                # a short phrase after a blink ends without one
    BLINK_OVERDUE_S = 4.0              # a long phrase: blink as soon as the lips close, a second later — anyway

    def __init__(self, rng, T) -> None:
        self._rng = rng
        self._looks = schedule_saccades(rng, T, every=(0.5, 1.5), rx=0.5, ry=0.4)
        self._last = VoiceNow()
        self._blink = -rng.uniform(0.0, 2.0)
        self._glance = (-math.inf, -math.inf, 0.0, 0.0)        # from, to, aside, up

    def eye(self, t: float, voice: VoiceNow, level: float, base: Eye) -> Eye:
        self._notice(t, voice, level)
        gx, gy = gaze_at(self._looks, t, snap=0.05)
        start, stop, aside, up = self._glance
        away = min(ease_io((t - start) / 0.08), ease_io((stop - t) / 0.12))
        e = replace(base, top=max(0.0, base.top - 1.2 * voice.stress), gx=gx + (aside - gx) * away,
                    gy=base.gy + gy + (up - gy) * away - 0.4 * voice.stress, lift=voice.stress)
        return apply_blink(e, blink_curve(t, self._blink, self.BLINK_S))

    def _notice(self, t: float, voice: VoiceNow, level: float) -> None:
        """A phrase is about to begin or has just ended: decide what the eyes do about it."""
        last, self._last = self._last, voice
        if voice.began < last.began - 0.2 and self._rng.random() < self.ASIDE:
            side = 1.8 if self._rng.random() < 0.5 else -1.8
            self._glance = (t, t + self._rng.uniform(0.35, 0.8), side, self._rng.choice((-1.2, -1.2, 0.8)))
        since = t - self._blink
        if voice.ended < last.ended - 0.2 and since > self.BLINK_APART_S:
            self._blink = t + 0.04
        elif since > self.BLINK_OVERDUE_S + (0.0 if level < 0.25 else 1.0):
            self._blink = t


def lips(level, wide, tone='neutral') -> Mouth:
    """The mouth of any voice: openness and width come from the envelope, the corners — from the tone."""
    return Mouth(open=level, wide=wide, smile=SMILE.get(tone, SMILE['neutral']), jaw=1.0)


def talking(ticks, seed=6, T=10.0, mood='neutral', phrase_pause=(0.45, 0.8)):
    """Live: lips by the voice (``ctx.mouth_level``, ``ctx.mouth_wide``), eyes by its phrases and accents
    (``ctx.voice``), tone by ``ctx.mood``; they look at the speaker."""
    rng = random.Random(seed)
    preview, actor = imagined_voice(rng, T, phrase_pause), Acting(rng, T)
    for t in ticks:
        c = ticks.ctx
        md = mood if c.mood == 'neutral' else c.mood
        level, wide, voice = c.mouth_level, c.mouth_wide, c.voice
        if level is None:
            (level, wide), voice = preview.lips(t), preview.moment(t)
        e = actor.eye(t, voice, level, Eye(**{'top': LID, **TONE_EYES.get(md, {})}))
        if c.gaze_deg is not None:
            gx, gy = led_gaze(c, e.gx, e.gy, 0.5)
            e = replace(e, gx=gx, gy=gy)
        f = Frame()
        draw_eye(f.eye_l, e, 'l')
        draw_eye(f.eye_r, e, 'r')
        if md in PICTURE_EYES:
            PICTURE_EYES[md](t, f, c.beat_phase)
        draw_mouth(f.mouth, lips(level, wide, md))
        yield f
