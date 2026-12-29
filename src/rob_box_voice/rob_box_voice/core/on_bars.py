"""Куплет MiniMax ровно на тактах (A19, ADR-0150 §5.6.3): строка начинается с такта, фраза внутри неё — с восьмой.

Паузы ``<#x#>``, которыми строки разведены по сетке (``rob_box_dialog.plan.rap_pauses``), сервис держит неточно, и с
каждой строкой куплет отставал от бита сильнее: четвёртая вступала на 0,7–1,6 с мимо такта (замер 29.12.2026, девять
куплетов ``speech-2.8-hd``, 96–133 удара в минуту). Между строками в записи тишина, поэтому поправить их можно в ней
самой: лишнюю тишину убрать, недостающую добавить. Голос не растягивается и не режется — Шифу выбрал естественную речь
(О11).

На долю ставится удар строки — её первая громкая гласная, а не тишина и шорох согласных перед ней. Чистый numpy, без ROS
и без часов.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, NamedTuple, Optional, Sequence, Tuple

import numpy as np

#: Шаг и окно громкости, секунд.
HOP_S, SPAN_S = 0.005, 0.02
#: Полоса, в которой гласная громче шипящих и звонких согласных, Гц; ниже второго числа — гул записи, не голос.
VOWEL_HZ, FLOOR_HZ = (200.0, 2500.0), 150.0
#: Тише самого громкого места на столько — тишина; короче :data:`PAUSE_S` она — смычка внутри слова.
SILENCE_DB, PAUSE_S = -45.0, 0.10
#: Удар фразы: громкость впервые дошла до стольких дБ от самой громкой гласной первой секунды — но не позже
#: :data:`STRIKE_MAX_S` от начала.
STRIKE_DB, STRIKE_LOOK_S, STRIKE_MAX_S = -9.0, 1.0, 0.35
#: Слог слышат ударом чуть позже, чем он начался (P-центр, 20–60 мс): на долю ставится это место.
P_CENTER_S = 0.03
#: Тишина между фразами строки и между строками — не короче.
PHRASE_GAP_S, LINE_GAP_S = 0.08, 0.12
#: Отдых после строки вышел бы длиннее — следующая встаёт на полтакта раньше.
REST_MAX_S = 2.0
#: Запас вокруг фразы и спад на его краях; тишина в конце куплета: следующий включается чуть раньше своего такта.
BEFORE_S, AFTER_S, FADE_S, TAIL_S = 0.02, 0.08, 0.005, 0.2
#: Удар записи ищем в стольких секундах от её начала.
OPENING_S = 3.0


class Phrase(NamedTuple):
    """Голос между двумя паузами, секунды записи."""

    begin: float
    strike: float
    end: float

    @property
    def lead(self) -> float:
        """Согласные перед ударом."""
        return self.strike - self.begin

    @property
    def body(self) -> float:
        """От удара до конца."""
        return self.end - self.strike


class Laid(NamedTuple):
    """Куплет на тактах: запись, на какой её секунде такт и сколько тактов занимает каждая строка."""

    sound: np.ndarray
    downbeat_s: float
    bars: Tuple[float, ...]


def _levels(samples: np.ndarray, rate: int) -> Tuple[np.ndarray, np.ndarray]:
    """Громкость записи и её гласных, дБ от самого громкого места, шаг :data:`HOP_S`."""
    hop, span = int(rate * HOP_S), int(rate * SPAN_S)
    count = -(-len(samples) // hop)
    padded = np.zeros(count * hop + 2 * span, dtype=np.float32)
    padded[span // 2: span // 2 + len(samples)] = samples
    frames = padded[(np.arange(count) * hop)[:, None] + np.arange(span)[None]]
    power = np.abs(np.fft.rfft(frames * np.hanning(span).astype(np.float32), axis=1)) ** 2
    heard = np.arange(power.shape[1]) * rate / span
    voice = power[:, heard >= FLOOR_HZ].sum(axis=1)
    vowels = power[:, (heard >= VOWEL_HZ[0]) & (heard <= VOWEL_HZ[1])].sum(axis=1)
    return tuple(10.0 * np.log10(np.maximum(row, 1e-12) / max(float(row.max()), 1e-12)) for row in (voice, vowels))


def phrases(samples: Any, rate: int) -> List[Phrase]:
    """Фразы записи — голос между паузами; в тишине их нет."""
    sound = np.asarray(samples, dtype=np.float32)
    sound = sound[:, 0] if sound.ndim > 1 else sound
    if not sound.size or not np.any(sound):
        return []
    voice, vowels = _levels(sound, rate)
    heard = np.flatnonzero(voice > SILENCE_DB)
    out = []
    for piece in np.split(heard, np.flatnonzero(np.diff(heard) > round(PAUSE_S / HOP_S)) + 1):
        first, stop = int(piece[0]), int(piece[-1]) + 1
        opening = vowels[first: min(stop, first + round(STRIKE_LOOK_S / HOP_S))]
        strike = min(int(np.argmax(opening >= opening.max() + STRIKE_DB)), round(STRIKE_MAX_S / HOP_S))
        out.append(Phrase(first * HOP_S, (first + strike) * HOP_S, stop * HOP_S))
    return out


def downbeat_s(samples: Any, rate: int) -> float:
    """На какой секунде записи её первый удар: на столько раньше доли её надо включить. В тишине — 0."""
    found = phrases(samples[: int(OPENING_S * rate)], rate)
    return found[0].strike + P_CENTER_S if found else 0.0


def split(found: Sequence[Phrase], syllables: Sequence[int]) -> Optional[List[List[Phrase]]]:
    """Фразы записи → строки куплета, в которых ``syllables`` слогов: паузы между строками длиннее пауз внутри, а длина
    строки — по её слогам. Фраз меньше, чем строк, — ``None``: сервис прочёл строки слитно."""
    count = len(syllables)
    if not count or len(found) < count:
        return None
    pace = sum(phrase.end - phrase.begin for phrase in found) / max(1, sum(syllables))
    best: Dict[Tuple[int, int], Tuple[float, List[int]]] = {(0, 0): (0.0, [])}
    for line, size in enumerate(syllables):
        expected = max(1, size) * pace
        for stop in range(line + 1, len(found) - (count - line - 1) + 1):
            ways = [_with_line(best[line, start], found, start, stop, expected)
                    for start in range(line, stop) if (line, start) in best]
            if ways:
                best[line + 1, stop] = max(ways)
    cuts = [*best[count, len(found)][1], len(found)]
    return [list(found[start:stop]) for start, stop in zip(cuts, cuts[1:])]


def _with_line(way: Tuple[float, List[int]], found: Sequence[Phrase], start: int, stop: int,
               expected: float) -> Tuple[float, List[int]]:
    """Разбиение ``way`` и ещё одна строка, фразы ``start`` … ``stop``: насколько оно похоже на правду."""
    score, cuts = way
    sounds = sum(phrase.end - phrase.begin for phrase in found[start:stop])
    score -= ((sounds - expected) / (0.25 * expected + 0.2)) ** 2
    if start:
        score += 2.0 * math.log((found[start].begin - found[start - 1].end) / 0.3)
    return score, [*cuts, start]


def _strikes(line: Sequence[Phrase], step: float, tight: bool) -> List[float]:
    """Удары фраз строки, секунды от её начала: первая — 0, следующая — на ближайшей к своему месту доле ``step``;
    ``tight`` — на первой, куда она влезает."""
    out = [0.0]
    for last, phrase in zip(line, line[1:]):
        nearest = out[-1] + last.body + PHRASE_GAP_S + phrase.lead
        wanted = nearest if tight else out[-1] + phrase.strike - last.strike
        out.append(max(math.ceil(nearest / step - 1e-6), round(wanted / step)) * step)
    return out


def _bars(need_s: float, bar_s: float) -> float:
    """Сколько тактов занимает строка длиной ``need_s``: целое число, а если отдых за ней вышел бы длиннее
    :data:`REST_MAX_S`, — на полтакта меньше."""
    whole = max(1, math.ceil(need_s / bar_s - 1e-6))
    shorter = whole - 0.5
    if whole > 1 and whole * bar_s - need_s > REST_MAX_S and need_s <= shorter * bar_s:
        return shorter
    return float(whole)


def on_bars(samples: Any, rate: int, syllables: Sequence[int], bar_s: float) -> Optional[Laid]:
    """Куплет с ударами строк на тактах ``bar_s``; ``syllables`` — слогов в каждой строке. Строки в записи не
    разделились (:func:`split`) — ``None``."""
    sound = np.asarray(samples, dtype=np.float32)
    lines = split(phrases(sound, rate), syllables)
    if lines is None or bar_s <= 0:
        return None
    places: List[Tuple[Phrase, float]] = []
    bars: List[float] = []
    for line, after in zip(lines, [*lines[1:], None]):
        room = LINE_GAP_S + after[0].lead if after else 0.0
        ways = [(_bars(strikes[-1] + line[-1].body + room, bar_s), tight, strikes)
                for tight, strikes in ((tight, _strikes(line, bar_s / 8, tight)) for tight in (False, True))]
        size, _, strikes = min(ways)
        places += [(phrase, sum(bars) * bar_s + strike) for phrase, strike in zip(line, strikes)]
        bars.append(size)
    zero = lines[0][0].lead + BEFORE_S
    return Laid(_laid(sound, rate, places, zero), zero + P_CENTER_S, tuple(bars))


def _laid(sound: np.ndarray, rate: int, places: Sequence[Tuple[Phrase, float]], zero: float) -> np.ndarray:
    """Фразы на своих местах (удары — секунды от ``zero`` записи), между ними тишина."""
    last, strike = places[-1]
    out = np.zeros(math.ceil((zero + strike + last.body + TAIL_S) * rate), dtype=np.float32)
    for (phrase, strike), after in zip(places, [*places[1:], None]):
        ring = min(AFTER_S, (after[0].begin - phrase.end) / 2) if after else AFTER_S
        piece = sound[max(0, round((phrase.begin - BEFORE_S) * rate)): round((phrase.end + ring) * rate)].copy()
        fade = min(max(1, int(FADE_S * rate)), len(piece) // 2)
        piece[:fade] *= np.linspace(0.0, 1.0, fade, dtype=np.float32)
        piece[len(piece) - fade:] *= np.linspace(1.0, 0.0, fade, dtype=np.float32)
        start = round((zero + strike - phrase.lead - min(BEFORE_S, phrase.begin)) * rate)
        piece = piece[: len(out) - start]
        out[start: start + len(piece)] += piece
    return out


__all__ = ["Laid", "P_CENTER_S", "Phrase", "downbeat_s", "on_bars", "phrases", "split"]
