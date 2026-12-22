#!/usr/bin/env python3
"""Сводка профиля py-spy (формат raw, запись с `--threads`): где процесс тратит ядро (#6925).

    python3 scripts/diagnostics/pyspy_summary.py <профиль.txt> --seconds 30 --rate 50 [--top 12]

Строка профиля — стек кадров через «;» (корень первым) и число снимков. Проценты — доля ОДНОГО ядра:
снимков / (seconds · rate) · 100, как в разборе #6925. Без `--idle` py-spy пишет только активные снимки, поэтому
«всего» — это сколько ядра процесс занят в Python (нативные потоки без Python-стека сюда не попадают).

Таблицы: по потокам (кадр `thread (…)`), листья — своё время функции, «включительно» — функция где угодно в стеке
(один раз на стек). Номер строки из имени функции убирается: строки одной функции складываются.
"""

from __future__ import annotations

import argparse
import re
import sys
from collections import Counter
from pathlib import Path

LINE = re.compile(r"^(?P<stack>.+) (?P<count>\d+)$")
LINE_NUMBER = re.compile(r":\d+\)$")


def is_meta(frame: str) -> bool:
    """Кадр потока или процесса, который py-spy кладёт в корень стека (`--threads`, `--subprocesses`)."""
    return frame.startswith(("thread (", "process "))


def function_of(frame: str) -> str:
    """`handle (rclpy/executors.py:712)` → `handle (rclpy/executors.py)`."""
    return LINE_NUMBER.sub(")", frame)


def parse(lines: list[str]) -> list[tuple[list[str], int]]:
    stacks = []
    for raw in lines:
        match = LINE.match(raw.rstrip("\n"))
        if match:
            stacks.append((match.group("stack").split(";"), int(match.group("count"))))
    return stacks


def summarize(stacks: list[tuple[list[str], int]], seconds: float, rate: float, top: int = 12) -> str:
    budget = seconds * rate

    def share(count: int) -> str:
        return f"{count * 100 / budget:.1f}"

    total = sum(count for _, count in stacks)
    threads: Counter[str] = Counter()
    leaves: Counter[str] = Counter()
    inclusive: Counter[str] = Counter()
    for frames, count in stacks:
        thread = next((frame for frame in frames if frame.startswith("thread (")), "поток не записан")
        threads[thread] += count
        code = [function_of(frame) for frame in frames if not is_meta(frame)]
        if code:
            leaves[code[-1]] += count
        for function in set(code):
            inclusive[function] += count
    out = [
        f"окно {seconds:g} с × {rate:g} Гц = {budget:.0f} снимков; "
        f"всего активных {share(total)} % ядра ({total} снимков)",
        "",
    ]
    for title, counter in (("поток", threads), ("лист — своё время", leaves), ("включительно", inclusive)):
        out += [f"| {title} | % ядра |", "|---|---|"]
        out += [f"| `{name[:150]}` | {share(count)} |" for name, count in counter.most_common(top)]
        out.append("")
    return "\n".join(out)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("profile", type=Path)
    parser.add_argument("--seconds", type=float, required=True)
    parser.add_argument("--rate", type=float, required=True)
    parser.add_argument("--top", type=int, default=12)
    args = parser.parse_args(argv)
    if args.seconds <= 0 or args.rate <= 0:
        parser.error("--seconds и --rate — больше нуля")
    stacks = parse(args.profile.read_text(encoding="utf-8", errors="replace").splitlines())
    if not stacks:
        print(f"pyspy_summary: в {args.profile} нет строк профиля", file=sys.stderr)
        return 1
    print(summarize(stacks, args.seconds, args.rate, args.top))
    return 0


if __name__ == "__main__":
    sys.exit(main())
