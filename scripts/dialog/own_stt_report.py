#!/usr/bin/env python3
"""Своё распознавание робота против облака по журналу: кто услышал обращение и где слова разошлись (``core/own_stt.py``).

    python scripts/dialog/own_stt_report.py --since 2026-12-29T00:00:00Z --until 2027-01-05T00:00:00Z   # из Loki мастерской
    python scripts/dialog/own_stt_report.py <журнал voice-assistant>
    python scripts/dialog/own_stt_report.py ... --show    # ещё и сами расхождения с текстом: на экран, не в репозиторий

Каждую фразу, которая ушла в облако, рядом разбирает своё распознавание. Здесь ответы сводятся по id фразы. Кто из двоих
прав, журнал не знает: таблица показывает, сколько обращений слышит только один и насколько слова расходятся, а судить о
правоте - по расхождениям (``--show``) и по экзамену с известным текстом (``docs/dialog/own_stt.md``).

Эхо собственной речи робота (``core/echo_window.py``) в счёт не идёт. Только чтение.
"""

from __future__ import annotations

import argparse
import re
import statistics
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
LINES = r"Получена фраза|\[own\]|ПРИНЯТО|ОТКЛОНЕНО|\[echo\] фраза"
PHRASE = re.compile(r"Получена фраза: [\d.]+с .*id=(?P<id>\w+)")
OWN = re.compile(r"\[own\] (?P<id>\w+) (?P<quote>['\"])(?P<text>.*)(?P=quote) \| [\d.]+ с звука за (?P<ms>\d+) мс")
TAKEN = re.compile(r"ПРИНЯТО \((?P<source>\w+)\): (?P<text>.*)$")


@dataclass
class Phrase:
    """Фраза: ``cloud`` - слова облака (``None`` - ответа нет или это эхо), ``own`` - свои, ``ms`` - за сколько."""

    cloud: Optional[str] = None
    own: Optional[str] = None
    ms: int = 0


def wake_words(path: Path = WAKE_WORDS) -> List[str]:
    """Имена робота из профиля; рискованные выключены там же."""
    rows = yaml.safe_load(path.read_text(encoding="utf-8"))["personality"]
    return [row for row in rows if isinstance(row, str)]


def words(text: str) -> List[str]:
    return re.findall(r"\w+", text.lower().replace("ё", "е"))


def called(text: str, names: Sequence[str]) -> bool:
    """Зовут робота: имя с краю фразы."""
    heard = words(text)
    edges = [" ".join(heard[:EDGE_WORDS]), " ".join(heard[-EDGE_WORDS:])]
    return any(re.search(rf"\b{re.escape(name)}\b", edge) for name in names for edge in edges)


def distance(left: Sequence[str], right: Sequence[str]) -> int:
    """Сколько слов поправить, чтобы одна фраза стала другой."""
    row = list(range(len(right) + 1))
    for number, word in enumerate(left, 1):
        above, row[0] = row[0], number
        for column, other in enumerate(right, 1):
            above, row[column] = row[column], min(row[column] + 1, row[column - 1] + 1, above + (word != other))
    return row[-1]


def phrases(lines: Sequence[logparse.LogLine]) -> List[Phrase]:
    """Фразы ReSpeaker, которые слышали оба. ``stt_node`` разбирает их по одной: ответ облака - до следующей фразы."""
    found: Dict[str, Phrase] = {}
    current = None
    for line in lines:
        started, own, taken = PHRASE.search(line.msg), OWN.search(line.msg), TAKEN.search(line.msg)
        if started:
            current = found.setdefault(started["id"], Phrase())
        elif own:
            heard = found.setdefault(own["id"], Phrase())
            heard.own, heard.ms = own["text"], int(own["ms"])
        elif current is None:
            continue
        elif taken:
            current.cloud = taken["text"] if taken["source"] == "respeaker" else None
        elif "ОТКЛОНЕНО" in line.msg:
            current.cloud = ""
        elif "[echo] фраза" in line.msg:
            current = None
    return [phrase for phrase in found.values() if phrase.cloud is not None and phrase.own is not None]


def render(heard: Sequence[Phrase], names: Sequence[str], show: bool = False) -> str:
    if not heard:
        return "фраз, которые слышали и облако, и своё распознавание, в журнале нет"
    both = [item for item in heard if called(item.cloud, names) and called(item.own, names)]
    lost = [item for item in heard if called(item.cloud, names) and not called(item.own, names)]
    found = [item for item in heard if called(item.own, names) and not called(item.cloud, names)]
    spoken = [item for item in heard if words(item.cloud) and words(item.own)]
    apart = sum(distance(words(item.cloud), words(item.own)) for item in spoken)
    total = sum(len(words(item.cloud)) for item in spoken)
    spent = sorted(item.ms for item in heard)
    out = [
        f"Фраз {len(heard)}, слова услышали оба - в {len(spoken)}.",
        "",
        "| обращения к роботу | |",
        "|---|---|",
        f"| услышали оба | {len(both)} |",
        f"| только облако | {len(lost)} |",
        f"| только своё | {len(found)} |",
        "",
        f"Слово в слово - {sum(words(item.cloud) == words(item.own) for item in spoken)} из {len(spoken)}, "
        f"разошлись {apart / total:.0%} слов." if total else "Слов у обоих разом нет.",
        f"Облако слов не услышало, своё услышало - {sum(not words(item.cloud) and bool(words(item.own)) for item in heard)}, "
        f"наоборот - {sum(bool(words(item.cloud)) and not words(item.own) for item in heard)}.",
        f"Своё считает {statistics.median(spent):.0f} мс, девять из десяти - до {spent[(len(spent) * 9 - 1) // 10]} мс.",
    ]
    if show:
        groups = {
            "Обращения, которых своё не слышало": lost,
            "Обращения, которых не слышало облако": found,
            "Звали, а слова разошлись": [item for item in both if words(item.cloud) != words(item.own)],
        }
        for title, group in groups.items():
            out += ["", f"{title} ({len(group)}):"]
            out += [f"  облако «{item.cloud}» | своё «{item.own}»" for item in group]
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
    ap.add_argument("--show", action="store_true", help="показать, где облако и своё распознавание разошлись")
    args = ap.parse_args(argv)
    if args.log is None and not (args.since and args.until):
        ap.error("нужен файл журнала или --since и --until")
    sys.stdout.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    lines = logparse.read_lines(args.log) if args.log is not None else from_loki(args.since, args.until)
    print(render(phrases(lines), wake_words(), args.show))
    return 0


if __name__ == "__main__":
    sys.exit(main())
