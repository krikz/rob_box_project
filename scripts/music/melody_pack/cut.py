"""Из темы — куплет: доли, которые можно отбить, целые такты, фразы и конец там, где мелодия кончается сама."""

from __future__ import annotations

import math
import statistics
from dataclasses import dataclass

from melody_pack.versions import Piece, Theme, agreement
from rob_box_music import knowledge, tonality

#: Делений в доле — сетка записи колонки (``station_library.GRID``).
GRID = 24
#: Сколько поём: за это время узнают и не успевают устать.
SHORTEST_S, BEST_S, LONGEST_S = 15.0, 26.0, 42.0
#: Ноту короче голос не выговорит — это украшение, а паузу короче не слышно.
ORNAMENT_S, UNHEARD_S = 0.07, 0.15
#: Дольше мелодия молчать не должна: проигрыш выбрасываем целыми тактами.
SILENCE_S = 1.5
#: Нота дольше — просто гул: допеваем и молчим.
HELD_S = 4.0
#: У скольких версий пьесы пробуем куплет.
TRIED = 6
#: Обычная нота мелодии, секунд: быстрее не выговорить, медленнее не узнать. Второе — когда темпа в источнике нет.
PACES = {True: (0.16, 0.75), False: (0.2, 0.55)}
#: Насколько последняя нота рингтона похожа на тонику. Проверено на 132 рингтонах, у которых есть согласные партитуры:
#: на слух тональность верна в 71 случае из 100, без этой добавки — в 68.
_ENDS_HOME = 0.2
#: Быстрее этого не отбивают, долей в минуту: восьмые в 6/8 — тогда четвертями с точкой, такт на три — тогда целиком.
EIGHTHS_BPM, THREES_BPM = 222, 330


@dataclass(frozen=True)
class Verse:
    """Куплет. Время — в долях от его начала."""

    notes: tuple  # (MIDI, начало, длина)
    chords: tuple  # (начало, длина, ступени с корнем первым)
    beats: float  # длина: целое число тактов
    bpm: float
    per_bar: float
    pickup: float  # затакт: доли до первой тактовой черты
    tonic: int
    minor: bool
    sure: bool = True  # такты известны, а не угаданы: без этого ударные не ставим

    @property
    def second(self) -> float:
        """Секунд в доле."""
        return 60 / self.bpm

    @property
    def heights(self) -> list:
        return [midi for midi, _at, _beats in self.notes]


def _scaled(events, factor: float, start: float = 0.0) -> list:
    """Те же ноты или аккорды в долях другой длины, от доли ``start``."""
    return [(what, (at - start) * factor, beats * factor) for what, at, beats in events]


# ------------------------------------------------------------------ такты

#: Вес места в такте: на сильных долях ноты начинаются чаще и звучат дольше.
_ACCENTS = {4: (1.0, 0.45, 0.7, 0.45), 3: (1.0, 0.4, 0.4)}


def _accent(place: float, per_bar: int) -> float:
    """Насколько сильно это место такта, если доля целая, половинная или ещё мельче."""
    nearest = round(place)
    if abs(place - nearest) < 0.05:
        return _ACCENTS[per_bar][nearest % per_bar]
    if abs(place * 2 - round(place * 2)) < 0.1:
        return 0.12
    return -0.1 if abs(place * 4 - round(place * 4)) < 0.15 or abs(place * 3 - round(place * 3)) < 0.15 else -0.4


def _bars_by_ear(notes: list, bpm: float) -> tuple:
    """Такты рингтона — их в нём не записали: ``(нот. долей в доле, долей в такте, начало первого такта, уверенность)``.

    Долгие ноты стоят на сильных долях, доля звучит 0,4–0,9 с — из всех раскладок берём ту, где это вернее всего."""
    lengths = [b[1] - a[1] for a, b in zip(notes, notes[1:])] + [notes[-1][2]]
    found = []
    for unit in (0.5, 0.75, 1.0, 1.5, 2.0, 3.0, 4.0):
        second = unit * 60 / bpm
        if not 0.4 <= second <= 0.9:
            continue
        weights = [min(length / unit, 2.0) ** 0.8 for length in lengths]
        for per_bar in (4, 3):
            for step in range(2 * per_bar):
                phase = step / 2
                heard = sum(
                    weight * _accent(((at / unit) - phase) % per_bar, per_bar)
                    for weight, (_midi, at, _beats) in zip(weights, notes)
                ) / sum(weights)
                usual = 0.06 * (per_bar == 4) + 0.05 * (step == 0) - 0.12 * abs(math.log2(second / 0.56))
                found.append((heard + usual, unit, per_bar, phase * unit))
    found.sort(reverse=True)
    if not found:
        return 1.0, 4, 0.0, 0.0
    best = found[0]
    rival = max((row[0] for row in found if row[1:] != best[1:]), default=0.0)
    return (*best[1:], best[0] - rival)


# ------------------------------------------------------------------ ровный ход


def _paced(theme: Theme) -> float:
    """Темп, в котором тему выговорят и узнают: партитуру, набранную вдвое медленнее, ускоряем."""
    notes = theme.line.notes[theme.start :][:48]
    usual = statistics.median(b[1] - a[1] for a, b in zip(notes, notes[1:])) * 60 / theme.bpm
    fast, slow = PACES[theme.line.marked or theme.bpm != theme.line.bpm]
    if usual > slow:
        return theme.bpm * min(2.4, usual / (0.75 * slow))
    return theme.bpm * max(0.6, usual / fast) if usual < fast else theme.bpm


def _by_ear(notes: list, finished: bool) -> tuple:
    """``(ступень тоники, минор)`` на слух. Законченная мелодия кончается дома чаще, чем где-либо ещё."""
    last = notes[-1][0] % 12 if finished else -1
    ranked = [
        (one.score + _ENDS_HOME * (knowledge.ROOTS.index(one.root) == last), one)
        for one in tonality.detect_key_ranked([midi for midi, _at, _b in notes], [beats for _m, _at, beats in notes])
    ]
    best = max(ranked, key=lambda pair: pair[0])[1]
    return knowledge.ROOTS.index(best.root), best.scale != "major"


def _key(line, notes: list) -> tuple:
    """Тональность из партитуры, а если мелодия в неё не укладывается — на слух. Рингтон слушаем целиком."""
    if line.tonic < 0:
        return _by_ear(list(line.notes), True)
    heard = _by_ear(notes, False)

    def inside(tonic: int, minor: bool) -> float:
        steps = {0, 2, 3, 5, 7, 8, 10, 11} if minor else {0, 2, 4, 5, 7, 9, 11}
        return sum(beats for midi, _at, beats in notes if (midi - tonic) % 12 in steps)

    return heard if inside(*heard) > 1.05 * inside(line.tonic, line.minor) else (line.tonic, line.minor)


def _counted(line, bpm: float) -> float:
    """Сколько долей, которые отбивают, в четверти партитуры."""
    factor = 1.0
    if line.pulse == 1.5:
        factor = 2.0 if bpm * 2 <= EIGHTHS_BPM else 2 / 3
    size = round(line.per_bar * factor, 6)
    if bpm * factor <= THREES_BPM or math.log2(size).is_integer():
        return factor
    return factor / 3 if size % 3 == 0 else factor / 2


def _even(theme: Theme) -> Verse:
    """Тема целиком, от своей первой ноты, в долях, которые отбивают. Затакт — это меньше полтакта до тактовой черты."""
    line, sure, bpm = theme.line, True, _paced(theme)
    notes = line.notes[theme.start :]
    first = notes[0][1]
    if line.per_bar:
        factor, size, place = _counted(line, bpm), line.per_bar, first % line.per_bar
        place = place if size - place > 0.05 else 0.0
    else:
        unit, size, phase, margin = _bars_by_ear(_scaled(notes, 1.0, first), bpm)
        factor, size, sure = 1 / unit, size * unit, margin >= 0.04
        place = (size - phase) % size
    twofold = math.log2(round(size * factor, 6)).is_integer()
    while twofold and bpm * factor < 72:
        factor *= 2
    while twofold and bpm * factor >= 144:
        factor /= 2
    size *= factor
    bar = 4.0 if twofold else size
    while bar < 3:
        bar *= 2
    size = min(size, bar)
    place = place * factor % size
    early = place >= size / 2
    start = first if early else first - place / factor
    tonic, minor = _key(line, notes[:64])
    return Verse(
        notes=tuple(_scaled(notes, factor, start)), chords=tuple(_scaled_chords(line.chords, factor, start)),
        beats=0.0, bpm=bpm * factor, per_bar=bar, pickup=size - place if early else 0.0, tonic=tonic, minor=minor,
        sure=sure,
    )  # fmt: skip


def _scaled_chords(chords, factor: float, start: float) -> list:
    return [((at - start) * factor, beats * factor, tones) for at, beats, tones in chords if at + beats > start]


def _smooth(verse: Verse) -> Verse:
    """Ноты по сетке: без украшений, без неслышных пауз и без долгих проигрышей."""
    second, out, chords, gone = verse.second, [], list(verse.chords), 0.0
    for midi, at, beats in verse.notes:
        at -= gone
        if out:
            before, began, lasted = out[-1]
            silence = (at - began - lasted) * second
            spare = (
                math.floor((at - began - lasted - 0.4 / second) / verse.per_bar + 1e-6) if silence > SILENCE_S else 0
            )
            if spare > 0:
                skipped = spare * verse.per_bar
                chords = _without(chords, began + lasted, skipped)
                gone, at = gone + skipped, at - skipped
            if (at - began) * second < ORNAMENT_S:
                out[-1] = (midi, began, at + beats - began)
                continue
            if (at - began - lasted) * second <= UNHEARD_S:
                out[-1] = (before, began, at - began)
        out.append((midi, at, beats))
    notes = [(midi, round(at * GRID) / GRID, max(1, round(beats * GRID)) / GRID) for midi, at, beats in out]
    notes = [
        (midi, at, min(beats, after - at, HELD_S / second))
        for (midi, at, beats), after in zip(notes, [at for _m, at, _b in notes[1:]] + [math.inf])
        if after > at
    ]
    return _changed(verse, notes=tuple(notes), chords=tuple(chords))


def _without(chords: list, start: float, skipped: float) -> list:
    """Аккорды без вырезанного проигрыша: он начинался на доле ``start``."""
    kept = [chord for chord in chords if chord[0] < start]
    return kept + [(at - skipped, beats, tones) for at, beats, tones in chords if at >= start + skipped]


def _changed(verse: Verse, **fields) -> Verse:
    return Verse(**{**verse.__dict__, **fields})


# ------------------------------------------------------------------ где кончить


def _ending(verse: Verse, bars: int) -> float:
    """Насколько хорош конец после ``bars`` тактов: долгая нота, вдох, тоника, и дальше мелодия начинает сначала."""
    end, second = bars * verse.per_bar, verse.second
    inside = [note for note in verse.notes if note[1] < end - 1e-6]
    after = [note for note in verse.notes if note[1] >= end - 1e-6]
    if len(inside) < 8:
        return -math.inf
    usual = statistics.median(b[1] - a[1] for a, b in zip(inside, inside[1:]))
    midi, at, beats = inside[-1]
    ringing = (after[0][1] if after else math.inf) - at
    points = 0.35 * (ringing >= 1.9 * usual) + 0.15 * ((ringing - beats) * second >= 0.25)
    points -= 0.4 * (at + beats > end + 0.05 and (end - at) * second < 0.4)
    points += {0: 0.3, 4: 0.2}.get(bars % 8, 0.1 * (bars % 2 == 0))
    points -= 0.4 * (_since_rest(inside, second) <= 2)
    near = (midi - verse.tonic) % 12
    points += 0.25 if near == 0 else 0.1 * (near in (3 if verse.minor else 4, 7))
    points -= 0.015 * abs(bars * verse.per_bar * second - BEST_S)
    again = [(note[0], round(note[1] - end, 2)) for note in after[:6]]
    return points + 0.3 * (again == [(note[0], round(note[1], 2)) for note in verse.notes[:6]])


def _since_rest(notes: list, second: float) -> int:
    """Сколько нот после последнего вдоха: одна-две — обрывок следующей фразы."""
    count = 1
    for (_m, at, beats), (_midi, following, _b) in zip(reversed(notes[:-1]), reversed(notes[1:])):
        if (following - at - beats) * second >= 0.5:
            return count
        count += 1
    return count


def _finished(verse: Verse) -> Verse:
    """Куплет кончается на границе такта, где мелодия кончает фразу."""
    last = verse.notes[-1][1] + verse.notes[-1][2]
    bar = verse.per_bar * verse.second
    whole = max(1, math.ceil(last / verse.per_bar - 0.05))
    most = max(1, min(whole, int(LONGEST_S / bar)))
    least = min(most, math.ceil(SHORTEST_S / bar))
    bars = whole if whole <= least else max(range(least, most + 1), key=lambda count: _ending(verse, count))
    end = bars * verse.per_bar
    notes = tuple((midi, at, min(beats, end - at)) for midi, at, beats in verse.notes if at < end - 1e-6)
    return _changed(verse, notes=notes, beats=end)


# ------------------------------------------------------------------ голос и фразы

#: Полутонов от самой низкой ноты до самой высокой, которые берёт голос колонки.
SPAN = 22


def _folded(verse: Verse) -> Verse:
    """Мелодия в размахе голоса: то, что из него выпало, — октавой ближе."""
    heights = sorted(verse.heights)
    if heights[-1] - heights[0] <= SPAN:
        return verse
    middle = heights[len(heights) // 2]
    low = max(middle - SPAN // 2, min(heights))
    notes = []
    for midi, at, beats in verse.notes:
        while midi > low + SPAN:
            midi -= 12
        while midi < low:
            midi += 12
        notes.append((midi, at, beats))
    return _changed(verse, notes=tuple(notes))


def _breath(verse: Verse, i: int, usual: float) -> float:
    """Насколько естественно вдохнуть перед нотой ``i``: 0…1."""
    (began, lasted), at = verse.notes[i - 1][1:], verse.notes[i][1]
    if (at - began - lasted) * verse.second >= 0.3:
        return 1.0
    if at - began >= 1.9 * usual and (at - began) * verse.second >= 0.45:
        return 0.75
    off = (at - verse.pickup) / verse.per_bar
    bar_line = abs(off - round(off)) < 1e-3 or abs((at / verse.per_bar) - round(at / verse.per_bar)) < 1e-3
    return (0.45 if round(at / verse.per_bar) % 2 == 0 else 0.35) if bar_line else 0.0


def phrases_of(verse: Verse) -> tuple:
    """Куплет фразами ``(MIDI, доли)``: на вдох хватает воздуха, и вдох там, где мелодия сама останавливается."""
    notes, second = verse.notes, verse.second
    starts = [at for _m, at, _b in notes] + [verse.beats]
    usual = statistics.median(b - a for a, b in zip(starts, starts[1:]))
    best = [(0.0, 0)] + [(math.inf, 0)] * len(notes)
    for end in range(1, len(notes) + 1):
        for start in range(max(0, end - 24), end):
            seconds = (starts[end] - starts[start]) * second
            cost = best[start][0] + (1 - _breath(verse, start, usual) if start else 0.0)
            cost += 0.8 * max(0.0, seconds - 5.5) + 0.5 * max(0.0, 2.0 - seconds) + 0.15 * max(0, end - start - 16)
            best[end] = min(best[end], (cost, start))
    cuts, end = [], len(notes)
    while end:
        cuts.append((best[end][1], end))
        end = best[end][1]
    phrases = []
    for first, last in reversed(cuts):
        phrase = [(0, starts[0])] if not first and starts[0] else []
        for i in range(first, last):
            midi, at, beats = notes[i]
            phrase.append((midi, beats))
            if starts[i + 1] - at - beats > 1e-6:
                phrase.append((0, starts[i + 1] - at - beats))
        phrases.append(tuple(phrase))
    return tuple(phrases)


def verse_of(theme: Theme) -> Verse:
    """Куплет из темы: от её начала до ближайшего хорошего конца."""
    return _folded(_finished(_smooth(_even(theme))))


def best_verse(piece: Piece, source: str = "") -> tuple:
    """``(тема, куплет)`` пьесы. Из похожих версий верна та, чей куплет целиком поют и остальные. ``source`` — начало
    имени записи, которую мы выбрали сами."""
    ours = [theme for theme in piece.themes if source and theme.line.source.startswith(source)]
    themes = ours or piece.themes[:TRIED]
    return max(((theme, verse_of(theme)) for theme in themes), key=lambda pair: trust(piece, *pair))


def trust(piece: Piece, theme: Theme, verse: Verse) -> float:
    """Насколько верить куплету: совпал с остальными версиями, не обрывок и кончается там, где мелодия дома. У партитуры
    такты и аккорды записаны, а у рингтона угаданы."""
    home = (verse.notes[-1][0] - verse.tonic) % 12 == 0
    short = max(0.0, SHORTEST_S - verse.beats * verse.second)
    shares = agreement(verse.heights, piece, theme.line.source)
    return theme.points + 2.5 * shares + 0.4 * home + 0.45 * bool(theme.line.per_bar) - 0.15 * short
