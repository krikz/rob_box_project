#!/usr/bin/env python3
"""Своё ухо робота против облака по журналу: сколько обращений ухо услышало бы само (``core/own_ear.py``).

    python scripts/dialog/ear_report.py --since 2026-12-29T00:00:00Z --until 2027-01-05T00:00:00Z   # из Loki мастерской
    python scripts/dialog/ear_report.py <журнал voice-assistant>
    python scripts/dialog/ear_report.py ... --show    # ещё и сами промахи с текстом: на экран, не в репозиторий

Ухо в тени слушает ту же фразу, что и облако, и пишет, насколько слышно имя. Здесь фразы сводятся по id: что записало
облако (имя с краю - звали; слова без имени; слов нет) и что слышало ухо. Доля в строке «звали» - сколько обращений
робот не потерял бы, отправляй он в облако только услышанное; доля в двух других - сколько чужого всё равно ушло бы.

Эхо собственной речи робота (``core/echo_window.py``) в счёт не идёт. Только чтение.
"""

from __future__ import annotations

import argparse
import re
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence

import yaml

REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO / "scripts" / "dialog"), str(REPO / "scripts" / "observability")]
import logparse  # noqa: E402
from ride_report import moment  # noqa: E402

WAKE_WORDS = REPO / "docker" / "sound" / "config" / "wake_words.yaml"
#: Имя ищем в стольких словах с каждого края фразы: «в саду жил робот…» посреди рассказа - не обращение.
EDGE_WORDS = 3
SURE = (0.5, 0.7, 0.8, 0.9)
CALLED, OTHER, SILENT = "звали", "слова без имени", "слов нет"
LINES = r"Получена фраза|\[ear\]|ПРИНЯТО|ОТКЛОНЕНО|\[echo\] фраза"
PHRASE = re.compile(r"Получена фраза: [\d.]+с .*id=(?P<id>\w+)")
EAR = re.compile(r"\[ear\] (?P<id>\w+) .*?\brobot=(?P<score>[\d.]+)@")
TAKEN = re.compile(r"ПРИНЯТО \((?P<source>\w+)\): (?P<text>.*)$")


@dataclass
class Phrase:
    """Фраза: ``text`` - слова облака (``None`` - ответа нет или это эхо), ``heard`` - насколько ухо слышало имя."""

    text: Optional[str] = None
    heard: Optional[float] = None


def wake_words(path: Path = WAKE_WORDS) -> List[str]:
    """Имена робота из профиля; рискованные выключены там же."""
    rows = yaml.safe_load(path.read_text(encoding="utf-8"))["personality"]
    return [row for row in rows if isinstance(row, str)]


def kind(text: str, names: Sequence[str]) -> str:
    words = re.findall(r"\w+", text.lower())
    if not words:
        return SILENT
    edges = [" ".join(words[:EDGE_WORDS]), " ".join(words[-EDGE_WORDS:])]
    return CALLED if any(re.search(rf"\b{re.escape(name)}\b", edge) for name in names for edge in edges) else OTHER


def phrases(lines: Sequence[logparse.LogLine]) -> List[Phrase]:
    """Фразы ReSpeaker, которые слышали оба. ``stt_node`` разбирает их по одной: ответ облака - до следующей фразы."""
    found: Dict[str, Phrase] = {}
    current = None
    for line in lines:
        started, ear, taken = PHRASE.search(line.msg), EAR.search(line.msg), TAKEN.search(line.msg)
        if started:
            current = found.setdefault(started["id"], Phrase())
        elif ear:
            found.setdefault(ear["id"], Phrase()).heard = float(ear["score"])
        elif current is None:
            continue
        elif taken:
            current.text = taken["text"] if taken["source"] == "respeaker" else None
        elif "ОТКЛОНЕНО" in line.msg:
            current.text = ""
        elif "[echo] фраза" in line.msg:
            current = None
    return [phrase for phrase in found.values() if phrase.text is not None and phrase.heard is not None]


def render(heard: Sequence[Phrase], names: Sequence[str], show: bool = False) -> str:
    if not heard:
        return "фраз, которые слышали и облако, и ухо, в журнале нет"
    groups: Dict[str, List[Phrase]] = {CALLED: [], OTHER: [], SILENT: []}
    for phrase in heard:
        groups[kind(phrase.text or "", names)].append(phrase)
    out = [f"Фраз {len(heard)}.", "", "| имя слышно не ниже | " + " | ".join(f"{sure:g}" for sure in SURE) + " |",
           "|---|" + "---|" * len(SURE)]
    for title, group in groups.items():
        cells = [f"{sum(phrase.heard >= sure for phrase in group) / len(group):.0%}" if group else "-" for sure in SURE]
        out.append(f"| {title}, {len(group)} | " + " | ".join(cells) + " |")
    kept = [sum(phrase.heard >= sure for phrase in heard) for sure in SURE]
    out.append(f"| ушло бы в облако из {len(heard)} | " + " | ".join(map(str, kept)) + " |")
    if show:
        missed = sorted((item for item in groups[CALLED] if item.heard < SURE[0]), key=lambda item: item.heard)
        out += ["", f"Обращения, которых ухо не слышало ({len(missed)}):"]
        out += [f"  {phrase.heard:.2f} «{phrase.text}»" for phrase in missed]
    return "\n".join(out)


def from_loki(since: str, until: str) -> List[logparse.LogLine]:
    import log_watch  # noqa: PLC0415 - сеть нужна только здесь

    rows = log_watch.fetch_lines(moment(since), moment(until), line_filter=LINES)
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "voice-assistant.log"
        path.write_text("\n".join(rows), encoding="utf-8")
        return logparse.read_lines(path)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("log", nargs="?", type=Path, help="журнал voice-assistant (docker logs)")
    ap.add_argument("--since", help="начало окна Loki, UTC: 2026-12-29T00:00:00Z")
    ap.add_argument("--until", help="конец окна Loki, UTC")
    ap.add_argument("--show", action="store_true", help="показать обращения, которых ухо не слышало")
    args = ap.parse_args(argv)
    if args.log is None and not (args.since and args.until):
        ap.error("нужен файл журнала или --since и --until")
    sys.stdout.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    lines = logparse.read_lines(args.log) if args.log is not None else from_loki(args.since, args.until)
    print(render(phrases(lines), wake_words(), args.show))
    return 0


if __name__ == "__main__":
    sys.exit(main())
