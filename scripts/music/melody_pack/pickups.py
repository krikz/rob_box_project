"""Затакты партитур: ноты перед первым полным тактом, быстрым проходом по исходникам.

Материал библиотеки робота хранит затакт с пака 2026.12.26.1 (``ScoreMaterial.pickup``, пишет импортёр
``scripts/music/score_import.py``), в прежних его нет: «Happy Birthday» там начинается со слова «birth». Здесь из
исходных ``.mxl`` достаём только его — для пака мелодий и чтобы знать, какие партитуры перечитать. Без music21 и без
пакетов ядра: разбор идёт там, где лежат исходники, минуты вместо часов.

    python3 pickups.py --root ~/pr6 --selection ~/pr6/selection.jsonl --names names.txt --out pickups.jsonl --jobs 10
"""

from __future__ import annotations

import argparse
import json
import sys
import zipfile
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path
from xml.etree import ElementTree

#: Ступени нот от до.
STEPS = {"C": 0, "D": 2, "E": 4, "F": 5, "G": 7, "A": 9, "B": 11}
#: Сколько тактов после затакта пишем рядом с ним: по ним узнают, какая партия ведёт мелодию.
AFTER_BARS = 4
#: Погрешность длин в четвертях: триоли в целых делениях не всегда сходятся.
NEAR = 1e-3


@dataclass
class Measure:
    """Такт партии. Время — в четвертях от его начала."""

    meter: tuple  # (числитель, знаменатель)
    length: float = 0.0  # докуда дошли ноты и паузы
    notes: list = field(default_factory=list)  # (MIDI, начало, длина, лига пришла, лига ушла)

    @property
    def nominal(self) -> float:
        return self.meter[0] * 4 / self.meter[1]


def _number(node, path: str, default: float = 0.0) -> float:
    text = (node.findtext(path) or "").strip()
    try:
        return float(text) if text else default
    except ValueError:
        return default


def _meter(node, before: tuple) -> tuple:
    """Размер из ``<attributes>``: «3+2» восьмых — это пять."""
    beats, kind = node.findtext("time/beats"), node.findtext("time/beat-type")
    try:
        return (sum(int(part) for part in beats.split("+")), int(kind)) if beats and kind else before
    except ValueError:
        return before


def _midi(note) -> int | None:
    pitch = note.find("pitch")
    if pitch is None or pitch.findtext("step") not in STEPS:
        return None
    return round(STEPS[pitch.findtext("step")] + _number(pitch, "alter") + 12 * (_number(pitch, "octave", 4.0) + 1))


def measures_of(part) -> list:
    """Такты партии MusicXML с их нотами: украшения без длительности пропущены."""
    out, meter, divisions = [], (4, 4), 1.0
    for node in part.iter("measure"):
        measure = Measure(meter)
        now = began = 0.0
        for item in node:
            if item.tag == "attributes":
                divisions = _number(item, "divisions", divisions) or divisions
                measure.meter = meter = _meter(item, meter)
            elif item.tag in ("backup", "forward"):
                now += _number(item, "duration") / divisions * (1 if item.tag == "forward" else -1)
            elif item.tag == "note" and item.find("grace") is None:
                beats = _number(item, "duration") / divisions
                if item.find("chord") is None:
                    began, now = now, now + beats
                    measure.length = max(measure.length, now)
                midi = _midi(item)
                if midi is not None and beats > 0:
                    ties = {tie.get("type") for tie in item.findall("tie")}
                    measure.notes.append((midi, began, beats, "stop" in ties, "start" in ties))
        measure.length = measure.length or measure.nominal
        out.append(measure)
    return out


def _joined(measures: list) -> list:
    """``(номер первого такта, начало, длина, размер)``: такт, разрезанный знаком репризы, — один, как у импортёра."""
    out, cut, start = [], False, 0.0
    for number, measure in enumerate(measures):
        whole = cut and measure.meter == out[-1][3] and abs(out[-1][2] + measure.length - measure.nominal) < NEAR
        if whole:
            out[-1], cut = (*out[-1][:2], measure.nominal, measure.meter), False
        else:
            out.append((number, start, measure.length, measure.meter))
            cut = measure.length < measure.nominal - NEAR
        start += measure.length
    return out


def frame_of(measures: list) -> tuple:
    """``(номер первого полного такта участка, длина затакта перед ним)``; второе — 0, если затакта нет.

    Участок — самый длинный из полных тактов одного размера, из равных ранний: тот же, что берёт импортёр."""
    rows, runs = _joined(measures), []
    for i, (_number_, _start, length, meter) in enumerate(rows):
        nominal = meter[0] * 4 / meter[1]
        full = abs(length - nominal) < NEAR or (i == len(rows) - 1 and 0 < length <= nominal + NEAR)
        if full and runs and runs[-1][-1] == i - 1 and rows[i - 1][3] == meter:
            runs[-1].append(i)
        elif full:
            runs.append([i])
    if not runs:
        return 0, 0.0
    best = max(runs, key=lambda run: (len(run), -run[0]))[0]
    if not best:
        return 0, 0.0
    _first, _start, before, meter = rows[best - 1]
    shortest = min(top * 4 / bottom for top, bottom in (meter, rows[best][3]))
    return rows[best][0], before if before < shortest - NEAR else 0.0


def _held(measures: list, first: int, lengths: list) -> list:
    """Ноты партии с такта ``first``: ``[MIDI, начало, длина]``. Лига ведёт ту же ноту, второй раз её не берут."""
    out, ringing, start = [], {}, 0.0
    for measure, length in zip(measures[first : first + len(lengths)], lengths):
        for midi, at, beats, came, goes in sorted(measure.notes, key=lambda note: note[1]):
            at += start
            note = ringing.pop(midi, None) if came else None
            if note is not None and abs(note[1] + note[2] - at) < NEAR:
                note[2] += beats
            else:
                note = [midi, at, beats]
                out.append(note)
            if goes:
                ringing[midi] = note
        start += length
    return out


def pickup_of(root) -> dict:
    """``{"beats": длина затакта, "parts": [[ноты затакта, ноты после него], …]}`` партитуры; нет затакта — пусто.

    Ноты — ``[MIDI, доля, длина]``, доли от первой тактовой черты участка: у затакта они отрицательные."""
    parts = [measures_of(part) for part in root.findall("part")]
    first, beats = frame_of(parts[0]) if parts and parts[0] else (0, 0.0)
    if not beats:
        return {}
    lengths = [measure.length for measure in parts[0][first - 1 : first + AFTER_BARS]]
    out = []
    for measures in parts:
        notes = [[midi, round(at - beats, 4), round(long, 4)] for midi, at, long in _held(measures, first - 1, lengths)]
        before = [note for note in notes if note[1] < -NEAR]
        if before:
            out.append([before, [note for note in notes if note[1] >= -NEAR]])
    return {"beats": round(beats, 4), "parts": out} if out else {}


def score_root(path: Path):
    """Корень MusicXML из ``.mxl``."""
    with zipfile.ZipFile(path) as pack:
        names = [name for name in pack.namelist() if not name.startswith("META-INF/")]
        try:
            rows = ElementTree.fromstring(pack.read("META-INF/container.xml")).iter("rootfile")
            names = [row.get("full-path") for row in rows if row.get("full-path")] + names
        except (KeyError, ElementTree.ParseError):
            pass
        return ElementTree.fromstring(pack.read(names[0]))


def row_of(job: tuple) -> dict:
    """Строка отчёта об одном файле: ``(имя материала, путь к .mxl)``."""
    name, path = job
    try:
        return {"file": name, **pickup_of(score_root(Path(path)))}
    except (OSError, KeyError, IndexError, zipfile.BadZipFile, ElementTree.ParseError) as broken:
        return {"file": name, "broken": f"{type(broken).__name__}: {broken}"[:200]}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, required=True, help="каталог, от которого записаны пути .mxl")
    parser.add_argument("--selection", type=Path, required=True, help="JSONL с полями stem и mxl")
    parser.add_argument("--names", type=Path, required=True, help="имена материалов, по одному в строке")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=4)
    options = parser.parse_args(argv)
    wanted = {name.strip() for name in options.names.read_text(encoding="utf-8").splitlines() if name.strip()}
    jobs = []
    with options.selection.open(encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            name = f"pdmx_{row['stem']}.json"
            if name in wanted:
                jobs.append((name, str(options.root / row["mxl"])))
    found = broken = 0
    with options.out.open("w", encoding="utf-8", newline="\n") as stream, ProcessPoolExecutor(options.jobs) as pool:
        for row in pool.map(row_of, jobs, chunksize=16):
            broken += "broken" in row
            if "parts" in row or "broken" in row:
                found += "parts" in row
                stream.write(json.dumps(row, separators=(",", ":"), ensure_ascii=False) + "\n")
    print(f"файлов {len(jobs)}, с затактом {found}, не разобрано {broken}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
