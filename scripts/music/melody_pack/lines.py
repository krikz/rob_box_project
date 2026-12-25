"""Линии, из которых выбирают мелодию: ведущий голос и партия пения партитуры, рингтон."""

from __future__ import annotations

from dataclasses import dataclass, replace
from pathlib import Path

from rob_box_music import material
from rob_box_music.arrange import choir, choir_parts
from rob_box_music.rtttl import fix_octaves, parse_rtttl

#: Знак рингтона в имени источника: остальное — файлы партитур.
RING = "ring:"
#: Известность рингтона. Просмотров у него нет, но его набрали на слух и носили в кармане: пьесу знали все.
RING_VIEWS = 20_000
#: Какую часть звучания партий должна сохранить их общая линия, чтобы это была одна мелодия, а не мелодия и бас.
IN_TURN = 0.92


@dataclass(frozen=True)
class Place:
    """Где в записи мелодия, если мы нашли её сами: партия, доля от начала и темп. ``None`` — ищет сборщик."""

    part: "int | None" = None
    start: "float | None" = None
    bpm: "float | None" = None


@dataclass(frozen=True)
class Line:
    """Одноголосная линия. Время — в долях от начала пьесы."""

    source: str  # файл партитуры или ``ring:имя``
    kind: str  # «lead», «voice» — партия со словами, «ring»
    notes: tuple  # (MIDI, начало, длина)
    bpm: float
    marked: bool = True  # темп указан, а не взят по умолчанию
    per_bar: float = 0.0  # долей в такте; 0 — тактов в источнике нет
    pulse: float = 1.0  # доля, которую отбивают: в 6/8 — полторы
    tonic: int = -1  # ступень тоники; −1 — неизвестна
    minor: bool = False
    chords: tuple = ()  # (начало, длина, ступени с корнем первым)
    views: int = RING_VIEWS

    @property
    def key(self) -> str:
        return f"{self.source}#{self.kind}"

    @property
    def heights(self) -> list:
        return [midi for midi, _at, _beats in self.notes]


def one_voice(notes) -> tuple:
    """Линия без наложений: из одновременных нот — верхняя, а длинная кончается там, где начинается следующая."""
    tops = {}
    for midi, at, beats in notes:
        if at not in tops or midi > tops[at][0]:
            tops[at] = (midi, beats)
    starts, out = sorted(tops), []
    for at, following in zip(starts, starts[1:] + [float("inf")]):
        midi, beats = tops[at]
        out.append((int(midi), round(float(at), 4), round(min(float(beats), following - at), 4)))
    return tuple(out)


def _sung(score) -> tuple:
    """Партия пения, которая ведёт мелодию: со словами, почти самая длинная, из таких — самая высокая."""
    worded = [part for part in score.sung if part.verses and len(part.events) >= 16]
    longest = max((len(part.events) for part in worded), default=0)

    def height(part) -> int:
        heights = sorted(event.midi for event in part.events)
        return heights[len(heights) // 2]

    full = [part for part in worded if len(part.events) >= 0.6 * longest]
    return tuple((event.midi, event.beat, event.dur_beats) for event in max(full, key=height).events) if full else ()


def _part_line(part) -> tuple:
    return one_voice([(event.midi, event.beat, event.dur_beats) for event in part.events])


def _hands(score, lead: tuple) -> tuple:
    """Мелодия, которую в лёгких пьесах ведут две руки по очереди: одна рука там — лишь её половина."""
    parts = [_part_line(part) for part in score.voices if part.events]
    whole = one_voice([note for part in parts for note in part])
    lengths = [sum(beats for _midi, _at, beats in notes) for notes in (whole, *parts)]
    in_turn = len(parts) in (2, 3) and lengths[0] >= IN_TURN * sum(lengths[1:])
    return whole if in_turn and len(whole) >= 1.15 * len(lead) else lead


def lines_of_score(path: Path, views: int, part: "int | None" = None) -> list:
    """Ведущий голос партитуры и, если она со словами, партия пения. Или только партия ``part``, если мелодия в ней."""
    score = material.from_json(path.read_text(encoding="utf-8"))
    song = choir.song_of_score(score)
    lead = _hands(score, one_voice(choir_parts.lead_of(song))) if part is None else _part_line(score.voices[part])
    common = {
        "source": path.name, "bpm": float(song.bpm), "marked": score.bpm is not None, "per_bar": float(song.per_bar),
        "pulse": float(song.pulse), "tonic": song.tonic, "minor": song.mode == "minor", "views": views,
        "chords": tuple((float(at), float(beats), tuple(tones)) for at, beats, tones in song.chords),
    }  # fmt: skip
    lines = [Line(kind="lead", notes=lead, **common)]
    sung = one_voice(_sung(score)) if part is None else ()
    return lines + [Line(kind="voice", notes=sung, **common)] * bool(sung)


def _upbeat(notes: tuple, pickup: dict) -> tuple:
    """Мелодия со своим затактом — нотами той партии, которая её ведёт. Вступление чужой партии мелодии не касается."""
    if not notes or notes[0][1] < 0:
        return notes

    def agreed(part: tuple) -> float:
        """Какую часть начала мелодии играет эта партия."""
        played = {(midi, round(at * 4)) for midi, at, _beats in part[1]}
        reach = max((at for _midi, at in played), default=-1)
        opening = [(midi, round(at * 4)) for midi, at, _beats in notes[:12] if round(at * 4) <= reach]
        return sum(note in played for note in opening) / len(opening) if len(opening) >= 3 else 0.0

    best = max(pickup["parts"], key=agreed)
    return one_voice([*map(tuple, best[0]), *notes]) if agreed(best) >= 0.5 else notes


def with_pickup(lines, pickup: "dict | None") -> list:
    """Те же линии партитуры с затактом (``pickups.py``): в материале библиотеки его нет."""
    return [replace(line, notes=_upbeat(line.notes, pickup)) for line in lines] if pickup else list(lines)


def line_of_ring(name: str, rtttl: str, per_bar: float = 0.0) -> Line:
    """Рингтон. Мелодию в нём набрали нотами, но аккордов нет, а такты ``per_bar`` записаны только у наших песен."""
    _title, bpm, sounds = parse_rtttl(fix_octaves(rtttl))
    notes, now = [], 0.0
    for midi, beats in sounds:
        if midi is not None:
            notes.append((midi, now, beats))
        now += beats
    return Line(source=RING + name, kind="ring", notes=one_voice(notes), bpm=float(bpm), per_bar=per_bar)
