"""Аккорды под мелодию, у которой их нет (рингтон, русская песня): по таблицам, посчитанным на партитурах (#5542).

Таблицы — ``data/chord_tables.json``, собирает ``scripts/music/chord_tables.py`` из библиотеки партитур: какие ноты
мелодии звучат при каком аккорде, какой аккорд идёт за каким, чем песня начинается и кончается. Отдельно мажор и минор,
счёт на 4 (окно — полтакта) и на 3 (окно — такт). Всё — от тоники, в сотых долях логарифма вероятности.

Аккорды выбираются сразу на всю песню: самый правдоподобный ряд, а не лучший аккорд каждого окна (алгоритм Витерби).
Раньше их выбирали правила — корень весомее, чужой аккорд и смена штрафуются — и с партитурой совпадали реже: замер
по песням, которых таблицы не видели, печатает тот же скрипт.
"""

from __future__ import annotations

import json
from functools import lru_cache
from importlib.resources import files
from operator import add
from typing import Dict, List, Mapping, NamedTuple, Sequence, Tuple

#: Аккорд: классы высоты ``(корень, терция, квинта)``.
Triad = Tuple[int, int, int]

TABLES_FILE = "chord_tables.json"


class ChordTables(NamedTuple):
    """Таблицы одного лада и счёта; строка — аккорд (:func:`triads` от тоники)."""

    notes: Sequence[Sequence[float]]  # [аккорд][ступень]: доля этой ступени в окне прибавляет столько
    moves: Sequence[Sequence[float]]  # [аккорд][прежний аккорд]
    first: Sequence[float]
    last: Sequence[float]


def triads(tonic: int = 0) -> List[Triad]:
    """24 трезвучия от ``tonic`` вверх по полутонам, мажорное перед минорным, — порядок строк таблиц."""
    return [(root % 12, (root + third) % 12, (root + 7) % 12) for root in range(tonic, tonic + 12) for third in (4, 3)]


def table_key(beats: float, minor: bool) -> str:
    """Ключ таблиц в файле: окно ``beats`` долей (такт вальса — 3, иначе полтакта 4/4) и лад."""
    return f"{3 if beats == 3 else 2}:{'minor' if minor else 'major'}"


@lru_cache(maxsize=None)
def _tables() -> Dict[str, ChordTables]:
    data = json.loads((files("rob_box_mcp_tools.data") / TABLES_FILE).read_text(encoding="utf-8"))
    return {key: tables_of(rows) for key, rows in data["tables"].items()}


def tables_of(rows: Mapping[str, Sequence]) -> ChordTables:
    """Строки файла (``moves`` — [прежний][следующий], как их считают) → таблицы для счёта."""
    return ChordTables(rows["notes"], [list(column) for column in zip(*rows["moves"])], rows["first"], rows["last"])


def likeliest(windows: Sequence[Mapping[int, float]], tonic: int, tables: ChordTables) -> List[Triad]:
    """Самый правдоподобный ряд аккордов под окнами ``windows`` (класс высоты → сколько долей звучит); тоника —
    ``tonic``. Окон без нот здесь нет: под паузой держится прежний аккорд (:func:`held`)."""
    best: List[float] = list(tables.first)
    back: List[List[int]] = []
    for place, window in enumerate(windows):
        if place:
            came = [list(map(add, best, before)) for before in tables.moves]
            best = [max(row) for row in came]
            back.append([row.index(top) for row, top in zip(came, best)])
        heard = [((pitch - tonic) % 12, beats) for pitch, beats in window.items()]
        best = [score + sum(row[step] * beats for step, beats in heard) for score, row in zip(best, tables.notes)]
    ends = list(map(add, best, tables.last))
    path = [ends.index(max(ends))]
    for came_from in reversed(back):
        path.append(came_from[path[-1]])
    chords = triads(tonic)
    return [chords[index] for index in reversed(path)]


def held(windows: Sequence[Mapping[int, float]], tonic: int, minor: bool, tables: ChordTables) -> List[Triad]:
    """Аккорд каждого окна. Окно без нот (затакт, пауза, хвост до конца такта) держит прежний аккорд: так и в
    партитурах (под паузой верных 79–90 % против 54–70 % у ряда, который меняется и в тишине), до первой ноты —
    тоника."""
    sounding = [window for window in windows if window]
    chosen = iter(likeliest(sounding, tonic, tables) if sounding else ())
    out: List[Triad] = []
    chord = triads(tonic)[int(minor)]
    for window in windows:
        chord = next(chosen) if window else chord
        out.append(chord)
    return out


def chords_under(windows: Sequence[Mapping[int, float]], tonic: int, minor: bool, beats: float) -> List[Triad]:
    """Аккорды под мелодией: окна ``windows`` по ``beats`` долей, тоника ``tonic``, лад минорный или мажорный."""
    return held(windows, tonic, minor, _tables()[table_key(beats, minor)])


__all__ = ["TABLES_FILE", "ChordTables", "Triad", "chords_under", "held", "likeliest", "table_key", "tables_of",
           "triads"]
