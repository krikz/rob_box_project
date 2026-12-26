#!/usr/bin/env python3
"""Таблицы аккордов для мелодий без сопровождения (#5542): библиотека партитур → ``data/chord_tables.json`` робота.

По ним ``core/chord_choice.py`` подбирает аккорды рингтону и русской песне.

* **Верный аккорд** окна — трезвучие, в которое ложится сопровождение партитуры без верхнего голоса (:data:`CLEAR`);
  из похожих — тот, чья прима в басу. Окно, где ясного аккорда нет, не учит и не судит. Окно — полтакта на счёт 4,
  такт на счёт 3.
* **Учат песни с ясной тональностью** (:func:`settled`): бас кончается тоникой, а в миноре доминанта мажорная. Песни с
  ладовым минором (вместо мажорной доминанты — минорная или седьмая ступень) портили бы русские: «Катюше» нужен C, а не
  Cm и D#.
* Песни берутся поровну по счёту и ладу, самые просматриваемые (``stats.n_views``): на известных песнях таблицы
  точнее, чем на случайных партитурах.

    python scripts/music/chord_tables.py build scores-<версия>.tar.gz
    python scripts/music/chord_tables.py check scores-<версия>.tar.gz [--titles "katyusha|korobe"]

``check`` — сколько аккордов совпадает с партитурой: каждую пятую часть песен судят таблицы, выученные на остальных;
``--titles`` судит только песни с такими названиями. Архив — ресурсный пак ``score-library``
(``docker/vision/scripts/resource_pack/score_library.lock.json``).
"""

from __future__ import annotations

import argparse
import collections
import json
import math
import pathlib
import re
import sys
import tarfile
from multiprocessing import Pool
from typing import Any, Dict, Iterable, Iterator, List, NamedTuple, Optional, Sequence, Tuple

REPO = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "src" / "rob_box_mcp_tools"))

from rob_box_mcp_tools.core import chord_choice as cc  # noqa: E402

OUT = REPO / "src" / "rob_box_mcp_tools" / "rob_box_mcp_tools" / "data" / cc.TABLES_FILE
#: Размер партитуры → окно в долях.
WINDOWS = {(4, 4): 2.0, (2, 2): 2.0, (2, 4): 2.0, (4, 2): 2.0, (3, 4): 3.0}
PER_GROUP = 4000
#: Песня короче не учит: нот мелодии и окон с ясным аккордом.
MELODY_MIN, CHORDS_MIN = 16, 8
#: Аккорд ясен: в нём столько звучания сопровождения, и звучит оно не меньше стольких долей.
CLEAR, HEARD_MIN = 0.75, 0.5
#: Ступень слышна, если на неё приходится такая доля сопровождения; одна ступень аккорда не называет.
AUDIBLE = 0.08
#: Аккорд с такой долей сопровождения — мимо.
ASTRAY = 0.35
#: Вес нот мелодии против смен аккорда; из 1.5, 2, 2.5 и 3 на :func:`check` лучше всех 2.
NOTE_WEIGHT = 2.0
#: Остаться на аккорде дороже, чем по счёту, на столько (окно в долях → логарифм): самый правдоподобный ряд меняет
#: аккорд реже партитур (на счёт 4 — 0,32 смены на окно против 0,54), и песня топталась бы на тонике.
STAY = {"2": 0.6, "3": 0.3}
#: Аккорд реже этой доли окон не предлагается: таблицы знают его в основном по ошибкам разметки.
RARE = 0.01
#: Числа в файле — сотые доли логарифма вероятности; ``NEVER`` — вместо логарифма нуля.
UNIT, NEVER = 100.0, -5000
STEPS, CHORDS = range(12), range(24)
SCALES = {"major": (0, 2, 4, 5, 7, 9, 11), "minor": (0, 2, 3, 5, 7, 8, 10)}
TRIADS = cc.triads()
#: Доминанта минора: мажорная — и то, чем её заменяет ладовый минор.
DOMINANT, MODAL = TRIADS.index((7, 11, 2)), (TRIADS.index((7, 10, 2)), TRIADS.index((10, 2, 5)))
METER = re.compile(rb'"meter":\s*\[(\d+),\s*(\d+)\]')
MODE = re.compile(rb'"key":\s*\{[^}]*"mode":\s*"(major|minor)"')
VIEWS = re.compile(rb'"n_views":\s*(\d+)')

Weights = List[float]
Row = Tuple[float, bytes, str]  # окно, партитура, имя файла


class Tune(NamedTuple):
    """Песня по окнам, всё — ступенями от тоники: мелодия, сопровождение и его нижний звук."""

    key: str
    title: str
    melody: List[Weights]
    under: List[Weights]
    lowest: List[Optional[int]]

    @property
    def mode(self) -> str:
        return self.key.split(":")[1]


# ── Песни ───────────────────────────────────────────────────────────────────────────────────────────────────────


def picked(archive: pathlib.Path, per_group: int) -> List[Row]:
    """Из всей библиотеки — ``per_group`` самых просматриваемых партитур на счёт и лад."""
    groups: Dict[Tuple[float, bytes], List[Tuple[int, str, bytes]]] = collections.defaultdict(list)
    with tarfile.open(archive, "r|gz") as library:
        for member in library:
            body = library.extractfile(member).read() if member.isfile() else b""
            meter, mode, views = METER.search(body), MODE.search(body), VIEWS.search(body)
            window = WINDOWS.get((int(meter[1]), int(meter[2]))) if meter and mode else None
            if window is None:
                continue
            rows = groups[window, mode[1]]
            rows.append((-int(views[1]) if views else 0, member.name, body))
            if len(rows) > 2 * per_group:
                rows[:] = sorted(rows)[:per_group]
    return [(window, body, name) for (window, _mode), rows in sorted(groups.items())
            for _place, name, body in sorted(rows)[:per_group]]


def shares(notes: Iterable[Tuple[float, float, float]], window: float,
           count: int) -> Iterator[Tuple[int, int, float]]:
    """``(окно, нота, сколько долей она в нём звучит)``."""
    for midi, at, beats in notes:
        for place in range(max(0, int(at // window)), count):
            shared = min(at + beats, (place + 1) * window) - max(at, place * window)
            if shared <= 1e-6:
                break
            yield place, int(midi), shared


def tune_of(row: Row) -> Optional[Tune]:
    """Окна одной партитуры; не песня (мало нот, не читается) — ``None``."""
    from rob_box_music.arrange.choir import song_of_score
    from rob_box_music.material import from_json

    window, body, _name = row
    try:
        song = song_of_score(from_json(body.decode("utf-8")))
    except (KeyError, ValueError):
        return None
    if len(song.melody) < MELODY_MIN or song.mode not in SCALES:
        return None
    count = max(1, math.ceil(max(at + beats for _midi, at, beats in song.melody) / window))
    top = {(round(at, 3), midi) for midi, at, _beats in song.melody}
    accompaniment = {(round(at, 3), midi): (midi, at, beats) for line in (song.bass, *song.lines)
                     for midi, at, beats in line if (round(at, 3), midi) not in top}
    melody, under = [[0.0] * 12 for _ in range(count)], [[0.0] * 12 for _ in range(count)]
    lowest: List[Optional[int]] = [None] * count
    for place, midi, beats in shares(song.melody, window, count):
        melody[place][(midi - song.tonic) % 12] += beats
    for place, midi, beats in shares(accompaniment.values(), window, count):
        under[place][(midi - song.tonic) % 12] += beats
        lowest[place] = midi if lowest[place] is None else min(lowest[place], midi)
    return Tune(cc.table_key(window, song.mode == "minor"), json.loads(body).get("title") or "", melody, under,
                [None if midi is None else (midi - song.tonic) % 12 for midi in lowest])


def tunes(archive: pathlib.Path, per_group: int) -> List[Tune]:
    """Песни с ясной тональностью из ``per_group`` партитур на счёт и лад."""
    with Pool() as pool:
        return [tune for tune in pool.imap(tune_of, picked(archive, per_group), chunksize=20) if tune and settled(tune)]


# ── Верные аккорды и таблицы ────────────────────────────────────────────────────────────────────────────────────


def fits(under: Weights) -> Optional[Weights]:
    """Доля сопровождения окна в каждом трезвучии; ясного аккорда нет — ``None``."""
    mass = sum(under)
    if mass < HEARD_MIN or sum(beats > AUDIBLE * mass for beats in under) < 2:
        return None
    found = [sum(under[step] for step in triad) / mass for triad in TRIADS]
    return found if max(found) >= CLEAR else None


def own(mode: str) -> List[bool]:
    """Построен ли аккорд терциями по ступеням лада; в миноре своя и мажорная доминанта."""
    scale = SCALES[mode]
    built = {frozenset(scale[(degree + step) % 7] for step in (0, 2, 4)) for degree in range(7)}
    return [frozenset(triad) in built or (mode == "minor" and chord == DOMINANT) for chord, triad in enumerate(TRIADS)]


OWN = {mode: own(mode) for mode in SCALES}


def answers(tune: Tune) -> List[Optional[int]]:
    """Верный аккорд каждого окна (номер в :data:`TRIADS`): доля сопровождения, а из близких — с примой в басу, свой в
    ладу, с нотами мелодии."""
    out: List[Optional[int]] = []
    for melody, under, low in zip(tune.melody, tune.under, tune.lowest):
        found = fits(under)
        out.append(None if found is None else max(CHORDS, key=lambda chord: (
            found[chord] + 0.2 * (TRIADS[chord][0] == low) + 0.03 * OWN[tune.mode][chord]
            + 0.01 * sum(melody[step] for step in TRIADS[chord]))))
    return out


def settled(tune: Tune) -> bool:
    """Тональность ясна: бас кончается тоникой, а доминанта минора — мажорная."""
    known = [chord for chord in answers(tune) if chord is not None]
    if len(known) < CHORDS_MIN or [low for low in tune.lowest if low is not None][-1] != 0:
        return False
    return tune.mode == "major" or known.count(DOMINANT) > sum(known.count(chord) for chord in MODAL)


def rows_of(counts: Sequence[Sequence[float]], usual: Sequence[Sequence[float]], strength: float) -> List[List[int]]:
    """Счёт по строкам → сотые доли логарифма вероятности; ``usual`` — чего ждать там, где счёт мал."""
    return [[round(UNIT * math.log((seen + strength * share) / (sum(row) + strength)))
             for seen, share in zip(row, expected)] for row, expected in zip(counts, usual)]


def table(songs: Iterable[Tune], stay: float) -> Dict[str, List]:
    """Таблицы одного счёта и лада: строки — аккорды, ``moves`` — [прежний][следующий]. ``stay`` — :data:`STAY`."""
    notes = [[0.0] * 12 for _ in CHORDS]
    moves = [[0.0] * 24 for _ in CHORDS]
    ends = [[0.0] * 24, [0.0] * 24]
    met: Dict[int, int] = collections.Counter()
    for tune in songs:
        right = answers(tune)
        for melody, chord in zip(tune.melody, right):
            if chord is not None:
                notes[chord] = [seen + beats for seen, beats in zip(notes[chord], melody)]
        for before, after in zip(right, right[1:]):
            if before is not None and after is not None:
                moves[before][after] += 1
        known = [chord for chord in right if chord is not None]
        met.update(known)
        ends[0][known[0]] += 1
        ends[1][known[-1]] += 1
    heard = [sum(row[step] for row in notes) + 1.0 for step in STEPS]
    in_chord = [[0.2 * (step in triad) + 0.4 * heard[step] / sum(heard) for step in STEPS] for triad in TRIADS]
    usual = [[(met[chord] + 0.5) / (sum(met.values()) + 12) for chord in CHORDS]]
    weighed = [[round(NOTE_WEIGHT * value) for value in row] for row in rows_of(notes, in_chord, 24.0)]
    first, last = rows_of(ends, usual * 2, 4.8)
    rare = [met[chord] < RARE * sum(met.values()) for chord in CHORDS]
    moved = [[NEVER if rare[after] else value - round(UNIT * stay) * (after == before)
              for after, value in enumerate(row)] for before, row in enumerate(rows_of(moves, usual * 24, 24.0))]
    return {"notes": weighed, "moves": moved, "last": last,
            "first": [NEVER if rare[chord] else value for chord, value in enumerate(first)]}


def tables(songs: Sequence[Tune]) -> Dict[str, Dict[str, List]]:
    groups: Dict[str, List[Tune]] = collections.defaultdict(list)
    for tune in songs:
        groups[tune.key].append(tune)
    return {key: table(group, STAY[key.split(":")[0]]) for key, group in sorted(groups.items())}


# ── Проверка ────────────────────────────────────────────────────────────────────────────────────────────────────


def judged(tune: Tune, rows: Dict[str, List]) -> Iterator[Tuple[bool, bool]]:
    """``(верный ли аккорд, мимо ли он)`` для каждого окна с ясным аккордом. Терции в сопровождении нет — верны и
    мажорный, и минорный."""
    windows = [{step: beats for step, beats in enumerate(row) if beats} for row in tune.melody]
    chosen = cc.held(windows, 0, tune.mode == "minor", cc.tables_of(rows))
    for chord, under, answer in zip(chosen, tune.under, answers(tune)):
        if answer is None:
            continue
        third = under[TRIADS[answer][1]] > 0.05
        yield chord == TRIADS[answer] or (chord[0] == TRIADS[answer][0] and not third), (
            sum(under[step] for step in chord) < ASTRAY * sum(under))


def check(songs: Sequence[Tune], titles: str = "", parts: int = 5) -> Dict[str, Tuple[int, float, float]]:
    """Ключ таблиц → окон, доля верных аккордов и доля аккордов мимо; судят таблицы, которые песню не видели."""
    seen: Dict[str, List[Tuple[bool, bool]]] = collections.defaultdict(list)
    wanted = re.compile(titles, re.IGNORECASE)
    for part in range(parts):
        learned = tables([tune for place, tune in enumerate(songs) if place % parts != part])
        for tune in songs[part::parts]:
            if wanted.search(tune.title):
                seen[tune.key].extend(judged(tune, learned[tune.key]))
    return {key: (len(pairs), sum(right for right, _astray in pairs) / len(pairs),
                  sum(astray for _right, astray in pairs) / len(pairs)) for key, pairs in sorted(seen.items())}


def dumped(data: Dict[str, Any]) -> str:
    """JSON, где строка таблицы — одна строка файла: правки таблиц видны в сравнении."""
    rows = re.compile(r"\[\s*(-?\d[^\[\]]*?)\s*\]")
    return rows.sub(lambda row: f"[{' '.join(row[1].split())}]", json.dumps(data, ensure_ascii=False, indent=1)) + "\n"


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("action", choices=("build", "check"))
    parser.add_argument("archive", type=pathlib.Path)
    parser.add_argument("--per-group", type=int, default=PER_GROUP, help="партитур на счёт и лад")
    parser.add_argument("--titles", default="", help="check: судить только песни с такими названиями (регулярка)")
    parser.add_argument("--out", type=pathlib.Path, default=OUT)
    args = parser.parse_args(argv)
    songs = tunes(args.archive, args.per_group)
    counted = dict(sorted(collections.Counter(tune.key for tune in songs).items()))
    if args.action == "check":
        for key, (windows, right, astray) in check(songs, args.titles).items():
            print(f"{key}: песен учится {counted[key]}, окон {windows}, верных {right:.1%}, мимо {astray:.1%}")
        return 0
    data = {"provenance": {"script": "scripts/music/chord_tables.py build", "library": args.archive.name,
                           "songs": counted, "unit": "сотые доли логарифма вероятности; аккорды и ступени — от тоники"},
            "tables": tables(songs)}
    args.out.write_text(dumped(data), encoding="utf-8", newline="\n")
    print(f"{args.out}: {counted}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
