"""Аккорды под куплет: по трезвучию на каждый шаг — из партитуры, а у рингтона — по самой мелодии."""

from __future__ import annotations

import math

from melody_pack.cut import Verse

#: Чего стоит звук мелодии в аккорде и вне его против того, что записано в партитуре.
_SUNG, _FOREIGN = 0.35, -0.25
#: Держать прежний аккорд дешевле, чем менять: чехарда на слух хуже одной неточной ступени.
_STAYS = 0.12
#: Ступени от тоники, которых ждёшь, когда аккордов не записали: ``(мажорное трезвучие, минорное)``.
_EXPECTED = {
    False: {0: (0.4, -0.6), 5: (0.32, -0.5), 7: (0.35, -0.5), 9: (-0.6, 0.22), 2: (-0.5, 0.18), 4: (-0.6, 0.02)},
    True: {0: (-0.6, 0.4), 5: (-0.3, 0.3), 7: (0.32, 0.05), 8: (0.25, -0.6), 3: (0.24, -0.6), 10: (0.25, -0.6)},
}
#: С тоники куплет начинается и на ней кончается — чаще, чем на любом другом аккорде.
_HOME = 0.25
#: Ход на кварту вверх — «доминанта в тонику» — самый частый.
_LEADS = 0.06


def triad_of(tones: tuple) -> tuple:
    """Аккорд партитуры → ``(ступень, минор)`` трезвучия, которым его сыграет колонка. Уменьшённый — доминанта без
    основного тона, а в квинте без терции лад не слышен: ``None``."""
    root, steps = tones[0], {(tone - tones[0]) % 12 for tone in tones}
    if 4 in steps:
        return root, False
    if 3 in steps:
        return ((root - 4) % 12, False) if 6 in steps and 7 not in steps else (root, True)
    return root, None


def _written(chords: tuple, start: float, end: float) -> dict:
    """Сколько времени шага звучит каждое трезвучие партитуры: доля от 0 до 1."""
    out = {}
    for at, beats, tones in chords:
        shared = min(end, at + beats) - max(start, at)
        if shared > 0 and tones:
            root, minor = triad_of(tones)
            for lad in (False, True) if minor is None else (minor,):
                key = root, lad
                out[key] = out.get(key, 0.0) + shared / (end - start) * (0.7 if minor is None else 1.0)
    return out


def _suits(notes: list, start: float, end: float, root: int, minor: bool) -> float:
    """Как мелодия шага ложится на трезвучие. Нота на начале шага весит вдвое."""
    inside = {root, (root + 4 - minor) % 12, (root + 7) % 12}
    points = whole = 0.0
    for midi, at, beats in notes:
        shared = min(end, at + beats) - max(start, at)
        if shared > 0.05:
            weight = shared * (2.0 if at - start < 0.05 else 1.0)
            whole += weight
            points += weight * (_SUNG if midi % 12 in inside else _FOREIGN)
    return points / whole if whole else 0.0


def _move(old: tuple, new: tuple) -> float:
    return _STAYS * (old == new) + _LEADS * ((old[0] - new[0]) % 12 == 7)


def chords_of(verse: Verse, slot: float) -> str:
    """Буква трезвучия на каждые ``slot`` долей после затакта: «A»–«L» — мажор от до, строчные — минор."""
    steps = max(1, math.ceil((verse.beats - verse.pickup) / slot - 1e-6))
    triads = [(root, minor) for minor in (False, True) for root in range(12)]
    expected = _EXPECTED[verse.minor]
    best, way = {triad: 0.0 for triad in triads}, []
    for step in range(steps):
        start = verse.pickup + step * slot
        end = min(start + slot, verse.beats)
        written, points = _written(verse.chords, start, end), {}
        trusted = min(1.0, sum(written.values()))
        for root, minor in triads:
            usual = expected.get((root - verse.tonic) % 12, (-0.6, -0.6))[minor]
            home = step in (0, steps - 1) and (root, minor) == (verse.tonic, verse.minor)
            points[root, minor] = (
                written.get((root, minor), 0.0)
                + _suits(verse.notes, start, end, root, minor) * (2.0 - trusted)
                + usual * (1.0 - 0.8 * trusted)
                + _HOME * home
            )
        before, now = {}, {}
        for triad in triads:
            leads = {old: value + _move(old, triad) for old, value in best.items()}
            before[triad] = max(leads, key=leads.get)
            now[triad] = leads[before[triad]] + points[triad]
        best = now
        way.append(before)
    triad = max(best, key=best.get)
    out = [triad]
    for before in reversed(way[1:]):
        triad = before[triad]
        out.append(triad)
    return "".join(chr(ord("a" if minor else "A") + root) for root, minor in reversed(out))
