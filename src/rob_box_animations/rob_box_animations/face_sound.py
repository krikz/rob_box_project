"""What the face hears: a voice becomes the shape of the lips, music — the bars of the equaliser. No ROS.

Time is epoch seconds, as everywhere in ``face_director``. Both followers are tied to the clock, not to the frame
rate: a dropped frame is caught up with, not drawn late.
"""
from __future__ import annotations

import math
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

from .face.talk import REST_WIDE, VOWEL_OF_HINT, VOWELS, WIDE_STEP

#: The step the shares below are given for: a window of the envelope and a frame of the face.
STEP_S = 0.04


def _share(per_step: float, dt: float) -> float:
    """Share of the way to the target in ``dt`` seconds."""
    return 1.0 - (1.0 - per_step) ** (dt / STEP_S)


class _Clock:
    """Seconds since the previous call; the first one counts as a single frame."""

    def __init__(self) -> None:
        self._last: Optional[float] = None

    def tick(self, now: float) -> float:
        dt = STEP_S if self._last is None else min(0.5, max(0.0, now - self._last))
        self._last = now
        return dt


class Lips:
    """Openness and width of the lips behind a voice.

    The vowel gives the shape (``talk.VOWELS``), loudness — how much of it opens. A window without a vowel keeps the
    last one, so the mouth does not jump on consonants; «м», «п», «б» close it at once."""

    OPEN, CLOSE, SHUT = 0.6, 0.35, 0.8   # shares of the way per 40 ms
    QUIET = 0.45                         # a quiet vowel still opens this share of its height

    def __init__(self) -> None:
        self.open, self.wide = 0.0, REST_WIDE
        self._vowel = 'A'
        self._clock = _Clock()

    def shut(self) -> None:
        self.open = 0.0

    def follow(self, loudness: float, hint: int, now: float) -> Tuple[float, float]:
        dt = self._clock.tick(now)
        target, wide, back = 0.0, REST_WIDE, self.CLOSE
        if loudness > 0.0:
            self._vowel = VOWEL_OF_HINT.get(hint, self._vowel)
            height, wide = VOWELS[self._vowel]
            target = height * min(1.0, self.QUIET + (1.1 - self.QUIET) * loudness)
            back = self.CLOSE if height else self.SHUT
        else:
            self._vowel = 'A'            # a voice without hints speaks with «а» only
        self.open += (target - self.open) * _share(self.OPEN if target > self.open else back, dt)
        self.wide += (wide - self.wide) * _share(WIDE_STEP, dt)
        return self.open, self.wide


class MouthTrack:
    """Mouth by the envelope of the real TTS audio (§5.5.4): window ``(now - t0) / frame``.

    A streamed reply (#3930) sends its chunks faster than they sound, each with its own ``t0`` ahead of the clock.
    So the track forgets a chunk by the playback clock ``now`` (it has sounded ``KEEP_S`` ago), never by the ``t0``
    of the newest chunk or by a count: those would throw out the chunks that sound now (#4144)."""

    GATE = 0.12                   # share of the chunk peak below which the mouth is shut
    KEEP_S = 1.0                  # a chunk is kept this long after its end: a late tick still finds its window
    MAX_AHEAD_S = 900.0           # memory guard: a chunk starting later than this ahead of now is no reply (bad t0)

    def __init__(self) -> None:
        self._chunks: List[tuple] = []
        self._lips = Lips()

    def add(self, speech_id: str, t0: float, frame_ms: int, levels: Iterable[float], vowels: Iterable[int],
            now: float) -> None:
        """A chunk of a reply sounding from ``t0``; ``now`` is the clock by which sounded chunks are forgotten."""
        lv = [float(v) for v in levels]
        if not lv or t0 > now + self.MAX_AHEAD_S:
            return
        frame_s = max(1, int(frame_ms)) / 1000.0
        self._chunks = [c for c in self._chunks if c[2] > now - self.KEEP_S]
        self._chunks.append((speech_id, t0, t0 + len(lv) * frame_s, frame_s, lv, max(max(lv), 1e-3), list(vowels)))

    def cancel(self, speech_id: str = '') -> None:
        """Speech cancelled: drop its envelope and shut the mouth at once (≤ 80 ms, A25)."""
        self._chunks = [c for c in self._chunks if speech_id and c[0] != speech_id]
        self._lips.shut()

    def until(self) -> float:
        return max((c[2] for c in self._chunks), default=-math.inf)

    def _window(self, now: float) -> Tuple[float, int]:
        """(share of the peak, vowel hint) of the window that sounds now; silence is (0, 0). Where the chunks overlap,
        the newest is right: a streamed reply hears its last vowels better with the next words."""
        for _sid, t0, t1, frame_s, lv, peak, vw in reversed(self._chunks):
            if t0 <= now < t1:
                i = min(int((now - t0) / frame_s), len(lv) - 1)
                x = lv[i] / peak
                return (0.0 if x < self.GATE else min(1.0, x)), (int(vw[i]) if i < len(vw) else 0)
        return 0.0, 0

    def pose(self, now: float) -> Tuple[float, float]:
        """(openness 0..1, width 0..1) of the lips."""
        return self._lips.follow(*self._window(now), now)


class MusicLevels:
    """Bands of the playing music from ``/voice/music/levels``: eight bytes, bass first, 0 is -54 dB and quieter, 255 is
    -6 dB and louder, about 15 times a second.

    Tracks differ in loudness, in tilt and in how much they are squeezed, so a band is shown against its own average and
    its own swing: a quiet song and a flat loud one move the mouth alike. Between the messages the bars glide."""

    FRESH_S = 0.6                       # silent for longer: nobody measures, the bars go by the beat
    AVERAGE_S = 6.0
    USUAL, SWING = 0.42, 0.24           # height of an average band; what its usual swing adds to it
    SWING_DB, LEAST_DB = 5.0, 2.0       # the swing before the track is known; a steadier band is not blown up
    RISE, FALL = 0.8, 0.26              # shares of the way per 40 ms

    _DB = 48.0 / 255.0

    def __init__(self) -> None:
        self._clock = _Clock()
        self._forget()

    def _forget(self) -> None:
        self._at, self._count = -math.inf, 0
        self._usual = self._swing = self._target = self._shown = np.zeros(0)

    def on_levels(self, values: Sequence[int], now: float) -> None:
        level = np.asarray(values, dtype=float)
        if not level.any():              # the music is over
            self._forget()
            return
        if now - self._at > self.FRESH_S or level.shape != self._usual.shape:
            self._forget()
            self._usual, self._shown = level.copy(), np.zeros_like(level)
            self._swing = np.full_like(level, self.SWING_DB / self._DB)
        self._count += 1
        share = 1.0 / self._count                              # a plain mean at first, then the last seconds only
        if self._count > 1:
            share = max(share, 1.0 - math.exp(-(now - self._at) / self.AVERAGE_S))
        self._usual = self._usual + (level - self._usual) * share
        self._swing = self._swing + (np.abs(level - self._usual) - self._swing) * min(share, 0.05)
        height = self.USUAL + self.SWING * (level - self._usual) / np.maximum(self._swing, self.LEAST_DB / self._DB)
        self._target = np.where(level > 0, np.clip(height, 0.0, 1.0), 0.0)
        self._at = now

    def at(self, now: float) -> Optional[Tuple[float, ...]]:
        """Heights of the bars 0..1, bass first; None — no word about the music."""
        dt = self._clock.tick(now)
        if now - self._at > self.FRESH_S:
            return None
        way = self._target - self._shown
        self._shown = self._shown + way * np.where(way > 0, _share(self.RISE, dt), _share(self.FALL, dt))
        return tuple(float(v) for v in self._shown)


__all__ = ['Lips', 'MouthTrack', 'MusicLevels']
