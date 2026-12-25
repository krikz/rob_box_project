"""Какая из версий пьесы настоящая, где в ней тема и как быстро она идёт: версии сверяют между собой."""

from __future__ import annotations

import math
import statistics
from collections import Counter, defaultdict
from dataclasses import dataclass

from melody_pack.lines import Line, Place
from rob_box_music.arrange import theme_align

#: Окно темы, нот: начало версии и то, что сразу за ним. Короче десяти — не окно: совпадёт с чем угодно.
WINDOW, SHORTEST = 18, 10
#: В скольких первых нотах голоса тему ищем и с какой годности слышим её вообще.
SEARCHED, HEARD = 420, 0.6
#: Насколько хуже может звучать тема в первый раз, чтобы повтор дальше по пьесе её не перебил.
REPEAT_BETTER = 0.08
#: Голос рингтона в споре, где начинается тема: его набирали на слух с самого узнаваемого места.
RING_WEIGHT = 1.5
#: Во сколько раз темп партитуры может разойтись с темпом остальных версий, прежде чем ему перестают верить.
TEMPO_APART = 1.6
#: Партитуру без единого подтверждения берём, если её смотрели и если она похожа на песню. Когда тему подтвердили
#: другие версии, похожей хватит и вполовину: «Токката» — не песня, а узнают её все.
KNOWN_VIEWS, SINGABLE, CONFIRMED = 1000, 0.5, 0.25


@dataclass(frozen=True)
class Theme:
    """Тема пьесы в одной из версий: линия, нота, с которой её петь, и темп."""

    line: Line
    start: int
    bpm: float
    mark: float  # насколько это похоже на то, что поют: 0…1
    support: float  # сколько других версий её подтвердило
    points: float  # насколько этой версии можно верить


@dataclass(frozen=True)
class Piece:
    """Пьеса: её версии и тема в каждой — от той, которой верим больше."""

    themes: tuple
    lines: tuple
    weight: float  # известность — по всем версиям

    @property
    def sources(self) -> tuple:
        """Версии пьесы, от самой известной."""
        views = {line.source: line.views for line in self.lines}
        return tuple(sorted(views, key=lambda source: (-views[source], source)))


def _heard(heights: list, window: list):
    """Где в голосе окно звучит впервые: ``(годность, нота)``. Повтор не лучше первого раза, если тот почти такой же."""
    best = theme_align.best_match({"": heights}, [window])
    while best and best[0] >= HEARD and best[2] > SHORTEST:
        earlier = theme_align.best_match({"": heights[: best[2] + SHORTEST // 2]}, [window])
        if not earlier or earlier[2] >= best[2] or earlier[0] < best[0] - REPEAT_BETTER:
            break
        best = earlier
    return (best[0], best[2]) if best else (0.0, 0)


def _found(voice: Line, ref: Line):
    """Где в голосе звучит начало другой версии: ``(годность, нота)``. ``None`` — не звучит."""
    fits = []
    for first in (0, WINDOW):
        window = ref.heights[first : first + WINDOW]
        telling = len(window) >= SHORTEST and len(set(window)) >= 4
        fits.append(_heard(voice.heights[:SEARCHED], window) if telling else (0.0, 0))
    (one, place), (two, later) = fits
    together = min(one, two) >= HEARD and abs(later - place - WINDOW) <= 6
    if one >= 0.72 or together:
        return max(one, two), place
    return (two, max(0, later - WINDOW)) if two >= 0.78 else None


def _groups(lines: list, places: dict) -> list:
    """Версии по пьесам: под одним именем живут разные, а версии одной находят друг в друге тему."""
    parent = {line.source: line.source for line in lines}

    def root(source: str) -> str:
        while parent[source] != source:
            source = parent[source]
        return source

    for voice, ref in places:
        parent[root(ref.source)] = root(voice.source)
    groups = defaultdict(list)
    for line in lines:
        groups[root(line.source)].append(line)
    return list(groups.values())


def _place(found: dict) -> int:
    """Нота, с которой голос начинает тему: где начали рингтоны, а без них — где сошлось больше версий."""
    by_ear = sorted(place for ref, (_fit, place) in found.items() if ref.kind == "ring")
    if by_ear:
        return by_ear[len(by_ear) // 2]
    votes = Counter(place for _fit, place in found.values())
    return max(votes, key=lambda at: (sum(n for other, n in votes.items() if abs(other - at) <= 4), -at), default=0)


def _better_start(line: Line, place: int, votes: int) -> int:
    """Начало фразы рядом с найденным местом: после паузы или долгой ноты, на сильной доле. Чем больше версий начали
    тему ровно с этого места, тем дороже от него отойти."""
    notes, dear = line.notes, 0.05 + 0.06 * min(votes, 5)
    if line.kind == "ring":
        return 0
    usual = statistics.median(b[1] - a[1] for a, b in zip(notes, notes[1:]))

    def points(i: int) -> float:
        at, strong = notes[i][1], line.per_bar and notes[i][1] % line.per_bar < 1e-3
        rest = at - notes[i - 1][1] - notes[i - 1][2] if i else math.inf
        wait = at - notes[i - 1][1] if i else math.inf
        return 0.3 * (rest >= 0.4) + 0.2 * (wait >= 1.9 * usual) + 0.15 * bool(strong) - dear * abs(i - place)

    return max(range(max(0, place - 4), max(1, min(len(notes) - 12, place + 5))), key=points)


def _tempo(line: Line, found: dict) -> float:
    """Темп линии: свой, если он указан и похож на общий. Иначе — по тому, как быстро ту же тему ведут остальные."""
    votes, voters = [], set()
    for ref, (_fit, place) in found.items():
        for count in range(4, 17, 2) if ref.marked else ():
            if count < len(ref.notes) and place + count < len(line.notes):
                seconds = (ref.notes[count][1] - ref.notes[0][1]) * 60 / ref.bpm
                votes.append(60 * (line.notes[place + count][1] - line.notes[place][1]) / seconds)
                voters.add(ref.source)
    if not votes or (line.marked and len(voters) < 2):
        return line.bpm
    common = statistics.median(votes)
    return line.bpm if line.marked and 1 / TEMPO_APART < line.bpm / common < TEMPO_APART else common


def singable(notes: list, bpm: float) -> float:
    """Насколько отрезок похож на то, что поют: 0…1. Против — скачки, частокол коротких нот, редкие ноты, дыры."""
    heights = [midi for midi, _at, _beats in notes]
    if len(notes) < 12 or len(set(heights)) < 4:
        return 0.0
    second = 60 / bpm
    steps = [abs(b - a) for a, b in zip(heights, heights[1:])]
    usual = statistics.median((b[1] - a[1]) * second for a, b in zip(notes, notes[1:]))
    whole = notes[-1][1] + notes[-1][2] - notes[0][1]
    leaps, near = (sum(step > 9 for step in steps) / len(steps), sum(step <= 2 for step in steps) / len(steps))
    faults = (
        (0.5, (leaps - 0.05) * 2.5),
        (0.3, 0.45 - near),
        (0.5, (0.16 - usual) * 6),
        (0.4, (usual - 1.2) * 0.4),
        (0.4, 0.45 - sum(beats for _midi, _at, beats in notes) / whole),
    )
    return max(0.0, 1.0 - sum(min(most, max(0.0, fault)) for most, fault in faults))


def _stretch(line: Line, start: int, bpm: float, seconds: float = 40.0) -> list:
    """Ноты темы не дальше ``seconds`` от её начала."""
    end = line.notes[start][1] + seconds * bpm / 60
    return [note for note in line.notes[start:] if note[1] < end]


def _theme(line: Line, found: dict, ours: Place) -> Theme:
    place = _place(found)
    votes = len({ref.source for ref, (_fit, at) in found.items() if at == place})
    start = _better_start(line, place, votes) if len(line.notes) > 12 else 0
    if ours.start is not None:
        start = next((i for i, note in enumerate(line.notes) if note[1] >= ours.start - 1e-3), start)
    bpm = ours.bpm or _tempo(line, found)
    mark = singable(_stretch(line, start, bpm), bpm)
    support = sum(RING_WEIGHT if ref.kind == "ring" else 1.0 for ref in {ref.source: ref for ref in found}.values())
    points = min(support, 6) ** 0.5 * (0.3 + mark) + mark + 0.3 * math.log10(line.views + 10)
    points += 0.4 * (line.kind == "voice") + 0.2 * line.marked
    return Theme(line, start, bpm, round(mark, 3), support, points)


def _worth(theme: Theme, sources: int, sure: dict) -> bool:
    """Эту тему стоит петь: её подтвердили или она сама похожа на песню и известна."""
    if sure.get(theme.line.source, Place()).start is not None:
        return True  # место, с которого её петь, мы нашли сами: такую запись уже прослушали
    if theme.support >= 2 or theme.line.source in sure:
        return theme.mark >= CONFIRMED
    known = sources > 1 or theme.line.kind == "ring" or theme.line.views >= KNOWN_VIEWS
    return known and theme.mark >= SINGABLE


def pieces_of(lines: list, sure: "dict | None" = None) -> list:
    """Пьесы, которые живут под одним именем: сначала наша, потом от самой известной. ``sure`` — записи, за которые
    ручаемся сами, и где в них мелодия (``Place``)."""
    sure = sure or {}
    lines = [line for line in lines if len(line.notes) >= 2]
    places = {}
    for voice in lines:
        for ref in lines:
            if voice.source != ref.source and (hit := _found(voice, ref)):
                places[voice, ref] = hit
    out = []
    for group in _groups(lines, places):
        found = {line: {ref: hit for (voice, ref), hit in places.items() if voice is line} for line in group}
        views = {line.source: line.views for line in group}
        themes = [_theme(line, found[line], sure.get(line.source, Place())) for line in group]
        themes = [theme for theme in themes if _worth(theme, len(views), sure)]
        if themes:
            weight = sum(math.log10(count + 10) for count in views.values())
            out.append(Piece(tuple(sorted(themes, key=lambda theme: -theme.points)), tuple(group), weight))
    return sorted(out, key=lambda piece: (not any(one in sure for one in piece.sources), -piece.weight))


def agreement(heights: list, piece: Piece, source: str) -> float:
    """Какую часть куплета поют и остальные версии: 0…1. Сверяем его весь, окно за окном, а не одно начало."""
    windows = [heights[at : at + WINDOW] for at in range(0, max(1, len(heights) - SHORTEST), WINDOW * 2 // 3)]
    windows = [window for window in windows if len(window) >= SHORTEST and len(set(window)) >= 4]
    others = defaultdict(dict)
    for line in piece.lines:
        if line.source != source:
            others[line.source][line.kind] = line.heights[:SEARCHED]
    heard = [theme_align.best_match(voices, [window]) for voices in others.values() for window in windows]
    return sum(best is not None and best[0] >= 0.72 for best in heard) / len(heard) if heard else 0.0
