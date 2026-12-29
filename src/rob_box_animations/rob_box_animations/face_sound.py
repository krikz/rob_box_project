"""What the face hears: a voice becomes the shape of the lips, music — the bars of the equaliser. No ROS.

Time is epoch seconds, as everywhere in ``face_director``. Both are tied to the clock, not to the frame rate: a dropped
frame is caught up with, not drawn late.
"""
from __future__ import annotations

import math
from typing import Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

import numpy as np

from .face.voice import VoiceLine, VoiceNow

#: The step the shares below are given for: a frame of the face.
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


class MouthTrack:
    """Voice of the replies by the envelope of the real TTS audio (§5.5.4): lips, phrases, accents.

    A streamed reply (#3930) sends its chunks faster than they sound, each with its own ``t0`` ahead of the clock.
    So the track forgets a chunk by the playback clock ``now`` (it has sounded ``KEEP_S`` ago), never by the ``t0``
    of the newest chunk or by a count: those would throw out the chunks that sound now (#4144)."""

    KEEP_S = 1.0                  # a chunk is kept this long after its end: a late tick still finds its window
    MAX_AHEAD_S = 900.0           # memory guard: a chunk starting later than this ahead of now is no reply (bad t0)

    def __init__(self) -> None:
        self._chunks: List[tuple] = []
        self._loudest: Dict[str, float] = {}
        self._line = VoiceLine((), (), ())

    def add(self, speech_id: str, t0: float, frame_ms: int, levels: Iterable[float], vowels: Iterable[int],
            now: float) -> None:
        """A chunk of a reply sounding from ``t0``; ``now`` is the clock by which sounded chunks are forgotten."""
        lv = np.fromiter(levels, dtype=float)
        if not lv.size or t0 > now + self.MAX_AHEAD_S:
            return
        frame_s = max(1, int(frame_ms)) / 1000.0
        hints = np.zeros(lv.size, dtype=int)
        known = list(vowels)[:lv.size]
        hints[:len(known)] = known
        self._chunks = [c for c in self._chunks if c[2] > now - self.KEEP_S]
        self._chunks.append((speech_id, t0, t0 + lv.size * frame_s, t0 + (np.arange(lv.size) + 0.5) * frame_s, lv, hints))
        self._loudest[speech_id] = max(self._loudest.get(speech_id, 1e-3), float(lv.max()))
        self._draw()

    def cancel(self, speech_id: str = '') -> None:
        """Speech cancelled: drop its envelope; the mouth is shut at once (≤ 80 ms, A25)."""
        self._chunks = [c for c in self._chunks if speech_id and c[0] != speech_id]
        self._draw()

    def _draw(self) -> None:
        """One line of the chunks. Where they overlap, the newest is right: a streamed reply hears its last vowels
        better with the next words. Loudness is counted from the loudest window of the whole reply."""
        at, share, hint = np.zeros(0), np.zeros(0), np.zeros(0, dtype=int)
        for speech_id, t0, t1, middles, lv, hints in self._chunks:
            stays = (at < t0) | (at >= t1)
            at = np.concatenate([at[stays], middles])
            share = np.concatenate([share[stays], lv / self._loudest[speech_id]])
            hint = np.concatenate([hint[stays], hints])
        self._loudest = {c[0]: self._loudest[c[0]] for c in self._chunks}
        order = np.argsort(at, kind='stable')
        self._line = VoiceLine(at[order], share[order], hint[order])

    def until(self) -> float:
        return max((c[2] for c in self._chunks), default=-math.inf)

    def pose(self, now: float) -> Tuple[float, float]:
        """(openness 0..1, width 0..1) of the lips."""
        return self._line.lips(now)

    def voice(self, now: float) -> VoiceNow:
        """Phrase and accent of the moment, for the eyes."""
        return self._line.moment(now)


class MusicLevels:
    """Bands of the playing music from ``/voice/music/levels``: eight bytes, bass first, 0 is -54 dB and quieter, 255 is
    -6 dB and louder, about 15 times a second.

    Tracks differ in loudness, in tilt and in how much they are squeezed, so a band is shown against its own average and
    its own swing: a quiet song and a flat loud one move the mouth alike. Between the messages the bars glide."""

    FRESH_S = 0.6                       # silent for longer: nobody measures, the bars go by the beat
    AVERAGE_S = 6.0
    USUAL, SWING = 0.28, 0.30           # height of an average band; what its usual swing adds to it
    SWING_DB, LEAST_DB = 5.0, 2.0       # the swing before the track is known; a steadier band is not blown up
    RISE, FALL = 0.85, 0.34             # shares of the way per 40 ms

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


class BeatClock:
    """Beats of the playing track as they are heard, by the player's snapshot (``dj`` of ``/voice/music/state``).

    A track of the robot's own engine has a steady grid: the moment of its first beat (``beat_at``) and ``bpm``. A
    recording has a list of its beats (``beats_ms`` from ``beat_at``): nobody knows its tempo, and it drifts; every
    ``pass_s`` it may play again. A player that says neither (an older one) is counted from the moment it put the track
    on its clock (``started_at``)."""

    def __init__(self, dj: Optional[Mapping[str, object]] = None) -> None:
        dj = dj or {}
        heard, started = _number(dj.get('beat_at')), _number(dj.get('started_at'))
        self._first, self._pass = started if heard is None else heard, _number(dj.get('pass_s')) or math.inf
        marks = dj.get('beats_ms')
        steady = isinstance(marks, list) and len(marks) > 1 and all(_number(at) is not None for at in marks)
        self._marks = np.array(marks, dtype=float) / 1000.0 if steady else None
        self.bpm = _number(dj.get('bpm'))
        if self._marks is not None:
            self.bpm = 60.0 / max(float(np.median(np.diff(self._marks))), 1e-3)

    def beats(self, now: float, bpm: float) -> Optional[float]:
        """Beats since the first one, negative before it; ``bpm`` — for a track that has not told its tempo."""
        if self._first is None:
            return None
        gone = now - self._first
        if self._marks is None:
            return gone * (self.bpm or bpm) / 60.0
        gone = gone % self._pass if gone > self._pass else gone
        at = min(max(int(np.searchsorted(self._marks, gone, side='right')) - 1, 0), self._marks.size - 2)
        return at + float((gone - self._marks[at]) / max(self._marks[at + 1] - self._marks[at], 1e-3))


def _number(value: object) -> Optional[float]:
    known = isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
    return float(value) if known else None


__all__ = ['BeatClock', 'MouthTrack', 'MusicLevels']
