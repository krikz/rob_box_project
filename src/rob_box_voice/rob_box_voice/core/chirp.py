"""Редкий писк - у датчика дыма садится батарейка (#7608).

Он пищит коротко, раз в полминуты-минуту, неделями, и найти его на слух трудно: пока подойдёшь, уже тихо. Имени модель
(:mod:`.sound_tags`) такому почти не даёт: писк в десятую секунды тонет в её трёхсекундном окне. Здесь его выдаёт другое: чистый тон,
каждый раз тот же, через ровные промежутки. Речь, птица и телефон так не умеют.

:func:`beeps` находит в отрезке короткие чистые тоны, :class:`Metronome` ждёт, пока один из них повторится ровно. Звук здесь не
хранится: только когда и какой тон.
"""

from __future__ import annotations

from typing import List, NamedTuple, Sequence, Tuple

import numpy as np

from rob_box_voice.core.sound_direction import RATE

#: Как его зовут в теме ``/audio/heard``, рядом с именами :mod:`.sound_tags`.
NAME = "chirp"
#: Кадр 32 мс, шаг 16 мс: писк в пять сотых секунды - уже несколько кадров, а тон в них узкий.
FRAME, HOP = 512, 256
#: Где пищат датчики и бытовая техника, Гц; и где слушаем, нет ли рядом с тоном чего ещё: у голоса над тоном - целая гребёнка таких же.
BAND_HZ, ALL_HZ = (1500.0, 6500.0), (250.0, 7500.0)
#: Во сколько раз тон громче того, что на его частоте обычно.
OVER_TIME = 20.0
#: Какая доля всего, что в этот миг громче обычного во столько раз, приходится на сам тон.
PURE, LOUDER = 0.6, 5.0
#: Сколько частот занимает тон, размазанный окном: столько в обе стороны.
WIDE = 2
#: Высота за время писка не гуляет больше, Гц: голос и птица скользят.
STEADY_HZ = 12.0
#: Писк - не короче и не длиннее, с. Короче - щелчок, длиннее - свисток чайника; эхо тянет его дольше, чем он звучал.
SHORTEST_S, LONGEST_S = 0.04, 0.9
#: Тот же тон - в пределах этой доли.
SAME_TONE = 0.006
#: «Пип-пип» - один писк, если между ними не больше, с.
TOGETHER_S = 3.0
#: Писк ровный, если проходит от и до, с, а промежутки расходятся не больше чем на эту долю и ещё столько секунд.
EVERY_S, UNEVEN, UNEVEN_S = (15.0, 120.0), 0.01, 0.4
#: Сколько раз он должен повториться и сколько раз подряд может потеряться: робот говорил или проехала машина.
TIMES, LOST = 4, 1


class Beep(NamedTuple):
    """Короткий чистый тон: когда начался, с, и какой, Гц."""

    at: float
    hz: float


def beeps(clip: np.ndarray, began: float) -> List[Beep]:
    """Короткие чистые тоны в отрезке ``[отсчёт, микрофон]``, который начался в ``began``."""
    power = _power(clip)
    usual = np.median(power, axis=0)
    low, high = _bins(BAND_HZ)
    best = low + (power[:, low:high] / usual[low:high]).argmax(axis=1)
    every = np.arange(len(power))
    beside = best[:, None] + np.arange(-WIDE, WIDE + 1)
    tone = np.maximum(power[every[:, None], beside] - usual[beside], 0.0).sum(axis=1)
    start, end = _bins(ALL_HZ)
    fresh = np.where(power > LOUDER * usual, power - usual, 0.0)[:, start:end].sum(axis=1)
    clean = (power[every, best] > OVER_TIME * usual[best]) & (tone > PURE * fresh)
    found = []
    for first, last in _runs(clean, best):
        if not SHORTEST_S <= (last - first) * HOP / RATE <= LONGEST_S:
            continue
        pitches = [_pitch(power[number], best[number]) for number in range(first, last)]
        loudness = power[np.arange(first, last), best[first:last]]
        loud = [pitch for pitch, level in zip(pitches, loudness) if level > 0.1 * loudness.max()]
        if max(loud) - min(loud) <= STEADY_HZ:
            found.append(Beep(began + first * HOP / RATE, pitches[int(loudness.argmax())]))
    return found


def _bins(limits: Tuple[float, float]) -> Tuple[int, int]:
    return round(limits[0] * FRAME / RATE), round(limits[1] * FRAME / RATE)


def _power(clip: np.ndarray) -> np.ndarray:
    """Мощность ``[кадр, частота]``, среднее микрофонов."""
    sound = clip.T.astype(np.float32) / 32768.0
    frames = np.lib.stride_tricks.sliding_window_view(sound, FRAME, axis=1)[:, ::HOP]
    spectra = np.fft.rfft(frames * np.hanning(FRAME + 1)[:-1].astype(np.float32), axis=2)
    return np.square(np.abs(spectra)).mean(axis=0) + 1e-9


def _runs(sounds: np.ndarray, best: np.ndarray) -> List[Tuple[int, int]]:
    """Кадры подряд, где звучит один и тот же тон: с какого и по какой."""
    edges = [0] + [
        number
        for number in range(1, len(sounds))
        if sounds[number] != sounds[number - 1] or abs(int(best[number]) - int(best[number - 1])) > 1
    ] + [len(sounds)]
    return [(first, last) for first, last in zip(edges, edges[1:]) if sounds[first]]


def _pitch(row: np.ndarray, peak: int) -> float:
    """Частота тона точнее шага спектра: вершина параболы через три соседние."""
    left, middle, right = np.log(row[peak - 1 : peak + 2])
    return float(peak + 0.5 * (left - right) / min(left - 2.0 * middle + right, -1e-9)) * RATE / FRAME


class Metronome:
    """Помнит тоны последних минут и говорит, когда один из них повторяется ровно."""

    def __init__(self) -> None:
        self._beeps: List[Beep] = []

    def hear(self, fresh: Sequence[Beep]) -> float:
        """Тоны следующего отрезка. Один из них - ровный редкий писк: раз в сколько секунд; нет - 0."""
        every = 0.0
        for beep in fresh:
            oldest = beep.at - EVERY_S[1] * TIMES * (LOST + 1)
            self._beeps = [old for old in self._beeps if oldest <= old.at < beep.at] + [beep]
            every = _every(_apart([old.at for old in self._beeps if abs(old.hz / beep.hz - 1.0) <= SAME_TONE])) or every
        return every


def _apart(moments: Sequence[float]) -> List[float]:
    """Моменты писков; «пип-пип» - один."""
    return [at for at, before in zip(moments, [float("-inf"), *moments]) if at - before > TOGETHER_S]


def _every(moments: Sequence[float]) -> float:
    """Раз в сколько секунд пищит, если последние разы шли ровно; нет - 0."""
    gaps = np.diff(moments[-TIMES:])
    if len(gaps) < TIMES - 1 or not EVERY_S[0] <= gaps.min() <= EVERY_S[1]:
        return 0.0
    steps = np.round(gaps / gaps.min())
    even = np.abs(gaps - steps * gaps.min()) <= UNEVEN * gaps + UNEVEN_S
    return float(gaps.sum() / steps.sum()) if even.all() and steps.max() <= LOST + 1 else 0.0


__all__ = ["NAME", "Beep", "Metronome", "beeps"]
