"""A voice the face knows before it sounds: lips, phrases and accented syllables at any moment. No ROS.

The owner of the speech sends the envelope ahead of the sound (ADR-0150 §5.5.4), a song has it from the first second. So
the lips do not chase the voice, they are read from the line of its windows: the mouth starts to open a moment before the
sound and is shut exactly on «м». The same line tells where a phrase begins and ends and which of its syllables are
stressed: by that the eyes act (``talk.Acting``).
"""
from __future__ import annotations

import math
from bisect import bisect_right
from typing import List, NamedTuple, Sequence, Tuple

import numpy as np

#: Vowel of the envelope window (``SpeechEnvelope.vowel_hint``) -> lips: (how far they open on a loud sound, how wide
#: they stretch). «М» is the closed lips of «м», «п», «б».
VOWELS = {'A': (1.0, 0.50), 'O': (0.80, 0.18), 'E': (0.62, 0.76), 'U': (0.42, 0.02), 'I': (0.36, 0.98),
          'M': (0.0, 0.42)}
#: ``vowel_hint`` -> letter; 0 is «no vowel here»: the lips keep the last one.
VOWEL_OF_HINT = {1: 'A', 2: 'O', 3: 'E', 4: 'U', 5: 'I', 6: 'M'}
SHUT_HINT = 6
#: Width of the lips at rest.
REST_WIDE = 0.42
_HEIGHT, _WIDTH = (np.array([VOWELS[VOWEL_OF_HINT.get(hint, 'A')][part] for hint in range(7)]) for part in (0, 1))
#: A stressed «и» or «у» is quieter than a stressed «а»: the accents are judged with this correction.
_STRESS_GAIN = np.array([1.0, 0.92, 0.95, 1.0, 1.15, 1.15, 0.0])


class Phrase(NamedTuple):
    """A stretch of the voice between two pauses, seconds of the clock."""

    begin: float
    end: float
    stresses: Tuple[float, ...]    # middles of its accented syllables


class VoiceNow(NamedTuple):
    """A moment of the voice as the eyes need it."""

    began: float = math.inf        # seconds since the phrase began; negative — it is about to; inf — no phrase yet
    ended: float = math.inf        # seconds since the last finished phrase ended
    stress: float = 0.0            # 0..1, an accented syllable


class VoiceLine:
    """Windows of a voice in the order they sound -> lips and phrases."""

    PAUSE_S = 0.18                 # a shorter gap is inside a phrase
    LOUD = 0.75                    # share of the loudest window that already opens the mouth in full
    CURVE = 0.65                   # loudness -> openness: every syllable is seen, a quiet vowel still opens
    SOFT = (0.2, 0.6, 0.2)         # neighbours in the openness of a window
    AROUND = 3                     # windows on each side where the neighbour syllables are looked for
    BETWEEN = (0.3, 0.85)          # share of their loudness: here the lips are at rest, here they hold the vowel
    SLACK = 0.6                    # share of its openness that a vowel keeps between two syllables
    LEAN_S = 0.06                  # the lips take the width of the coming vowel this much earlier
    COMING_S = 0.3                 # a phrase is «about to begin» this long before its sound
    BREATH = (0.08, 0.17, 0.20, 0.12)        # openness of the windows before a phrase: the robot takes a breath
    BREATH_AFTER_S = 0.4           # after a pause of this length
    STRESS_APART_S = 0.5           # accents are not closer
    STRESS_S = (-0.14, -0.02, 0.10, 0.34)    # an accent rises, holds and fades around the middle of its syllable
    SILENCE = 8                    # windows of silence kept around the sound

    def __init__(self, middles: Sequence[float], shares: Sequence[float], hints: Sequence[int],
                 gate: float = 0.12) -> None:
        """``middles`` — middles of the windows, s, growing; ``shares`` — loudness, 0..1 of the loudest window;
        ``hints`` — vowels (0 — not known); quieter than ``gate`` is silence."""
        self.phrases: List[Phrase] = []
        self._begins: List[float] = []
        self._at = np.asarray(middles, dtype=float)
        if not self._at.size:
            return
        self._step = float(np.median(np.diff(self._at))) if self._at.size > 1 else 0.04
        share, hint = self._in_silence(np.clip(np.asarray(shares, dtype=float), 0.0, 1.0), np.asarray(hints, dtype=int))
        share = np.where(share < gate, 0.0, share)
        vowel = self._held(np.where((hint < 0) | (hint > SHUT_HINT), 0, hint), share > 0.0)
        hold = self._hold(share)
        self._open, self._wide = self._opened(share, vowel, hold), self._widths(share, vowel, hold)
        self._split(share, vowel)
        self._begins = [phrase.begin for phrase in self.phrases]
        self._breathe()

    def _in_silence(self, share: np.ndarray, hint: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """The line begins, ends and is broken by silence: its windows are put in, a few at every edge."""
        gaps = np.flatnonzero(np.diff(self._at) > 1.5 * self._step)
        before = [self._at[0], *self._at[gaps + 1]]
        after = [*self._at[gaps], self._at[-1]]
        rooms = [self.SILENCE] + [min(self.SILENCE, int((b - a) / self._step - 0.5) // 2 + 1) for a, b in zip(after, before[1:])]
        extra = [b - self._step * np.arange(room, 0, -1) for b, room in zip(before, rooms)]
        extra += [a + self._step * np.arange(1, room + 1) for a, room in zip(after, [*rooms[1:], self.SILENCE])]
        silent = np.concatenate(extra)
        at = np.concatenate([self._at, silent])
        order = np.argsort(at, kind='stable')
        self._at = at[order]
        return (np.concatenate([share, np.zeros(silent.size)])[order],
                np.concatenate([hint, np.zeros(silent.size, dtype=int)])[order])

    @staticmethod
    def _held(hint: np.ndarray, sounds: np.ndarray) -> np.ndarray:
        """A window without a vowel keeps the last one; after silence a voice without hints speaks with «а»."""
        known = np.where(sounds, hint, 1)
        return known[np.maximum.accumulate(np.where(known > 0, np.arange(known.size), 0))]

    def _hold(self, share: np.ndarray) -> np.ndarray:
        """How firmly the lips hold the vowel in every window, 0..1: between two syllables they let it go. Without it
        «секунду, думаю» was one «у» that stood still for half a second (camera, 29.12.2026)."""
        room = np.pad(share, self.AROUND)
        near = np.stack([room[at: at + share.size] for at in range(2 * self.AROUND + 1)])
        around = np.minimum(near[:self.AROUND + 1].max(axis=0), near[self.AROUND:].max(axis=0))   # louder on both sides
        rest, held = self.BETWEEN
        return np.clip((share / np.maximum(around, 1e-6) - rest) / (held - rest), 0.0, 1.0)

    def _opened(self, share: np.ndarray, vowel: np.ndarray, hold: np.ndarray) -> np.ndarray:
        """Openness of every window, softened by its neighbours; «м», «п», «б» shut the mouth whatever is around."""
        opened = _HEIGHT[vowel] * np.minimum(share / self.LOUD, 1.0) ** self.CURVE
        opened = opened * (self.SLACK + (1.0 - self.SLACK) * hold)
        soft = np.convolve(opened, self.SOFT, mode='same')
        return np.where((vowel == SHUT_HINT) & (share > 0.0), 0.0, soft)

    @staticmethod
    def _widths(share: np.ndarray, vowel: np.ndarray, hold: np.ndarray) -> np.ndarray:
        """Width of every window; lips drawn together for «у» and «о» spread between the syllables, shut lips are
        already on the way to the next vowel."""
        wide = np.where(share > 0.0, _WIDTH[vowel], REST_WIDE)
        wide = wide + np.maximum(REST_WIDE - wide, 0.0) * (1.0 - hold)
        known = np.flatnonzero((share <= 0.0) | (vowel != SHUT_HINT))
        return np.interp(np.arange(wide.size), known, wide[known])

    def _split(self, share: np.ndarray, vowel: np.ndarray) -> None:
        """Phrases of the line: stretches of sound with a pause between them."""
        loud = np.flatnonzero(share > 0.0)
        breaks = np.flatnonzero(np.diff(self._at[loud]) > self.PAUSE_S + self._step)
        for piece in np.split(loud, breaks + 1) if loud.size else ():
            inside = slice(int(piece[0]), int(piece[-1]) + 1)
            at = self._at[inside]
            self.phrases.append(Phrase(float(at[0] - self._step / 2), float(at[-1] + self._step / 2),
                                       self._stresses(at, share[inside] * _STRESS_GAIN[vowel[inside]])))

    def _stresses(self, at: np.ndarray, weight: np.ndarray) -> Tuple[float, ...]:
        """Middles of the accented syllables of a phrase: the strongest one and those as strong, apart enough."""
        soft = np.convolve(np.concatenate([[0.0], weight, [0.0]]), (0.25, 0.5, 0.25), mode='same')
        peaks = np.flatnonzero((soft[1:-1] >= soft[:-2]) & (soft[1:-1] > soft[2:]))
        if not peaks.size:
            return ()
        strength = soft[peaks + 1]
        chosen: List[float] = []
        for index in np.argsort(-strength, kind='stable'):
            moment = float(at[peaks[index]])
            strong = not chosen or strength[index] >= strength.mean()
            if strong and all(abs(moment - other) >= self.STRESS_APART_S for other in chosen):
                chosen.append(moment)
        return tuple(sorted(chosen))

    def _breathe(self) -> None:
        """Before a phrase that follows a pause the lips part: the robot takes a breath."""
        heard = -math.inf
        for phrase in self.phrases:
            if phrase.begin - heard >= self.BREATH_AFTER_S:
                first = int(np.searchsorted(self._at, phrase.begin))
                window = slice(first - len(self.BREATH), first)
                self._open[window] = np.maximum(self._open[window], self.BREATH)
            heard = phrase.end

    def lips(self, now: float) -> Tuple[float, float]:
        """(openness 0..1, width 0..1). Outside the line the mouth is at rest."""
        if not self._at.size:
            return 0.0, REST_WIDE
        return (float(np.interp(now, self._at, self._open, left=0.0, right=0.0)),
                float(np.interp(now + self.LEAN_S, self._at, self._wide, left=REST_WIDE, right=REST_WIDE)))

    def moment(self, now: float) -> VoiceNow:
        """The phrase that sounds now or is about to, how long ago the last one ended, and the accent."""
        known = bisect_right(self._begins, now + self.COMING_S)
        if not known:
            return VoiceNow()
        last = self.phrases[max(0, known - 2):known]        # an older phrase has ended long ago
        ended = min((now - phrase.end for phrase in last if phrase.end <= now), default=math.inf)
        stress = max((_hill(now - at, *self.STRESS_S) for phrase in last for at in phrase.stresses), default=0.0)
        return VoiceNow(now - last[-1].begin, ended, stress)


def _hill(x: float, rise: float, top: float, fall: float, foot: float) -> float:
    """0 before ``rise``, 1 from ``top`` to ``fall``, 0 after ``foot``; smooth between them."""
    part = min(1.0, max(0.0, (x - rise) / (top - rise)), max(0.0, (foot - x) / (foot - fall)))
    return part * part * (3.0 - 2.0 * part)


__all__ = ['Phrase', 'REST_WIDE', 'SHUT_HINT', 'VOWELS', 'VOWEL_OF_HINT', 'VoiceLine', 'VoiceNow']
