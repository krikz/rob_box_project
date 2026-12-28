#!/usr/bin/env python3
"""Сравнение Яндекса и распознавания на роботе без расшифровок (``core/own_stt.py``).

    python scripts/dialog/own_stt_report.py --since 2026-12-29T00:00:00Z --until 2027-01-05T00:00:00Z
    python scripts/dialog/own_stt_report.py <журнал voice-assistant>

Одна строка на пару, после отсева эха. Только микрофон и один ответ Яндекса, включая пустой. В журнале нет эталона:
расхождения не говорят, кто прав. Точность оценивается на записях с известным текстом (``docs/dialog/own_stt.md``).
"""

from __future__ import annotations

import argparse
import re
import statistics
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Optional, Sequence

REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO / "scripts" / "dialog"), str(REPO / "scripts" / "observability")]
from ride_report import moment  # noqa: E402

LINES = r"\[own-pair\] cloud_call="
PAIR = re.compile(
    r"(?:\[stt_node[-\d]*\] \[INFO\] \[[\d.]+\] \[[^\]]+\]: )?👂 "
    + LINES + r"([01]) own_call=([01]) cloud_words=(\d+) own_words=(\d+) edits=(\d+) ms=(\d+)"
)


@dataclass(frozen=True)
class Pair:
    cloud_call: int
    own_call: int
    cloud_words: int
    own_words: int
    edits: int
    ms: int


def pairs(lines: Iterable[str]) -> list[Pair]:
    """Доверяем лишь целой строке пары, не собираем её из соседних сообщений в журнале."""
    heard = []
    for line in lines:
        match = PAIR.fullmatch(line.strip())
        if match:
            heard.append(Pair(*map(int, match.groups())))
    return heard


def render(heard: Sequence[Pair]) -> str:
    if not heard:
        return "Пар ответов Яндекса и своего распознавания в журнале нет."
    both = sum(item.cloud_call and item.own_call for item in heard)
    lost = sum(item.cloud_call and not item.own_call for item in heard)
    found = sum(item.own_call and not item.cloud_call for item in heard)
    spoken = [item for item in heard if item.cloud_words and item.own_words]
    edits = sum(item.edits for item in spoken)
    total = sum(item.cloud_words for item in spoken)
    spent = sorted(item.ms for item in heard)
    out = [
        f"Пар {len(heard)}, слова услышали оба — в {len(spoken)}.",
        "",
        "| Обращение к роботу | Фраз |",
        "|---|---|",
        f"| услышали оба | {both} |",
        f"| только Яндекс | {lost} |",
        f"| только своё | {found} |",
        "",
        f"Слово в слово — {sum(item.edits == 0 for item in spoken)} из {len(spoken)}. "
        f"Правок на 100 слов Яндекса — {100 * edits / total:.1f}." if total else "Слов у обоих разом нет.",
        f"Только своё вернуло слова — {sum(not i.cloud_words and bool(i.own_words) for i in heard)}, "
        f"только Яндекс — {sum(bool(i.cloud_words) and not i.own_words for i in heard)}.",
        f"Время декодирования на плате: медиана {statistics.median(spent):.0f} мс, "
        f"девять из десяти — до {spent[(len(spent) * 9 - 1) // 10]} мс.",
        "Это расхождения, не ошибки: эталона нет.",
    ]
    return "\n".join(out)


def from_loki(since: str, until: str) -> list[str]:
    import log_watch  # noqa: PLC0415 - сеть нужна только здесь

    return log_watch.fetch_lines(moment(since), moment(until), line_filter=LINES)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("log", nargs="?", type=Path, help="журнал voice-assistant (docker logs)")
    ap.add_argument("--since", help="начало окна Loki, UTC: 2026-12-29T00:00:00Z")
    ap.add_argument("--until", help="конец окна Loki, UTC")
    args = ap.parse_args(argv)
    if args.log is None and not (args.since and args.until):
        ap.error("нужен файл журнала или --since и --until")
    sys.stdout.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    if args.log is not None:
        with args.log.open(encoding="utf-8", errors="replace") as lines:
            heard = pairs(lines)
    else:
        heard = pairs(from_loki(args.since, args.until))
    print(render(heard))
    return 0


if __name__ == "__main__":
    sys.exit(main())
