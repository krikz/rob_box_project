#!/usr/bin/env python3
"""Сравнение Яндекса и распознавания на роботе без расшифровок (``core/own_stt.py``).

    python scripts/dialog/own_stt_report.py --since 2026-12-29T00:00:00Z --until 2027-01-05T00:00:00Z
    python scripts/dialog/own_stt_report.py <журнал voice-assistant>

Одна строка на пару, после отсева эха. Только микрофон и один ответ Яндекса, включая пустой. В журнале нет эталона:
расхождения не говорят, кто прав. Точность оценивается на записях с известным текстом (``docs/dialog/own_stt.md``).

Отдельной строкой - имя знакомого от своего распознавания (``core/own_names.py``, строки ``[own-name]``): сколько раз
ждали разбор, сколько слов заменили и сколько раз он не успел. Тоже только числа.
"""

from __future__ import annotations

import argparse
import re
import statistics
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Optional, Sequence

REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO / "scripts" / "dialog"), str(REPO / "scripts" / "observability")]
from ride_report import moment  # noqa: E402

LINES = r"\[own-pair\] cloud_call="
#: Строки, которые отчёт берёт из Loki: пары и имена знакомых.
WANTED = r"\[own-(?:pair|name)\] "
_NODE = r"(?:\[stt_node[-\d]*\] \[INFO\] \[[\d.]+\] \[[^\]]+\]: )?👂 "
PAIR = re.compile(
    _NODE + LINES + r"([01]) own_call=([01]) cloud_words=(\d+) own_words=(\d+) edits=(\d+) ms=(\d+)"
)
NAME = re.compile(
    _NODE + r"\[own-name\] (?:имён от своего распознавания: (\d+), ждал (\d+) мс"
    r"|слово похоже на имя знакомого, своё не успело: ждал (\d+) мс)"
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


@dataclass(frozen=True)
class NameTry:
    """Ожидание своего разбора ради имени знакомого: ``changed`` - заменено слов, ``None`` - разбор не успел."""

    changed: Optional[int]
    waited_ms: int


def names(lines: Iterable[str]) -> List[NameTry]:
    """Целые строки ``[own-name]``: числа, без слов."""
    tried = []
    for line in lines:
        match = NAME.fullmatch(line.strip())
        if match:
            changed, waited, late = match.groups()
            tried.append(NameTry(int(changed), int(waited)) if late is None else NameTry(None, int(late)))
    return tried


def render_names(tried: Sequence[NameTry]) -> str:
    if not tried:
        return "Имя знакомого у своего распознавания не спрашивали ни разу."
    waited = sorted(item.waited_ms for item in tried)
    done = [item for item in tried if item.changed is not None]
    return (
        f"Имя знакомого: ждали своё распознавание {len(tried)} раз (медиана {statistics.median(waited):.0f} мс, "
        f"дольше всех {waited[-1]} мс); заменено слов — {sum(item.changed or 0 for item in done)} "
        f"в {sum(bool(item.changed) for item in done)} фразах; не успело — {len(tried) - len(done)}."
    )


def render(heard: Sequence[Pair], tried: Sequence[NameTry] = ()) -> str:
    if not heard:
        return "Пар ответов Яндекса и своего распознавания в журнале нет.\n" + render_names(tried)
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
        "",
        render_names(tried),
    ]
    return "\n".join(out)


def from_loki(since: str, until: str) -> list[str]:
    import log_watch  # noqa: PLC0415 - сеть нужна только здесь

    return log_watch.fetch_lines(moment(since), moment(until), line_filter=WANTED)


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
        with args.log.open(encoding="utf-8", errors="replace") as stream:
            lines = list(stream)
    else:
        lines = from_loki(args.since, args.until)
    print(render(pairs(lines), names(lines)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
