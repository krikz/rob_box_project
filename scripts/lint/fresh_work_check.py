#!/usr/bin/env python3
"""Сторож слияния: PR не снимает молча чужую свежую работу.

26.12.2026 ветку #7230 собрали одним коммитом с дерева, где #7227 ещё не было, и её слияние удалило #7227 целиком,
11 тысяч строк. Для Git это намеренная правка, конфликта нет, и CI был зелёным: тесты ушли вместе с кодом.

Сторож берёт коммиты develop за :data:`DAYS` дней и считает, сколько добавленных ими строк PR убирает. Убирает заметную
часть чужого коммита (:func:`_noticeable`) - отказ, пока в заголовке или теле PR не сказано прямо: «снимает #7227»,
«откатывает #7227», «заменяет #7227». Строка, которая переехала в другое место этого же PR, снятой не считается.

    python scripts/lint/fresh_work_check.py --merged refs/remotes/pull/merge

``--merged`` - слияние PR с develop, его первый родитель - develop. Текст PR - в переменной ``FRESH_WORK_TEXT``.
"""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Set, Tuple

DAYS = 4
#: Снято столько строк и такая доля коммита - это уже не правка по соседству; почти целиком - и у маленького коммита.
LOST_MIN, LOST_SHARE = 40, 0.3
WHOLE_MIN, WHOLE_SHARE = 12, 0.9
_NUMBER_RE = re.compile(r"\(#(\d+)\)\s*$|^Merge pull request #(\d+)")
_SAID_RE = re.compile(r"(?:снима|откат|замен|revert)\w*[^\n#]{0,40}#(\d+)", re.IGNORECASE)
#: Строки по файлам: ``путь -> строки``.
Lines = Dict[str, List[str]]


@dataclass(frozen=True)
class Lost:
    """Что PR снимает у одного коммита: ``number`` - номер его PR (нет - короткий sha)."""

    number: str
    title: str
    lines: int
    added: int
    files: Tuple[str, ...]


def git(cwd: Path, *args: str, told: str = "") -> str:
    done = subprocess.run(["git", "-c", "core.quotepath=off", *args], cwd=cwd, input=told.encode("utf-8"), check=True,
                          capture_output=True)
    return done.stdout.decode("utf-8", errors="replace")


def _exists(cwd: Path, ref: str) -> bool:
    asked = ["git", "rev-parse", "--verify", "--quiet", f"{ref}^{{commit}}"]
    return subprocess.run(asked, cwd=cwd, capture_output=True, check=False).returncode == 0


def _lines(cwd: Path, before: str, after: str) -> Tuple[Lines, Lines]:
    """Содержательные строки, которые переход ``before`` -> ``after`` добавил и убрал."""
    added: Lines = defaultdict(list)
    removed: Lines = defaultdict(list)
    path, header = "", False
    diff = git(cwd, "diff", "--unified=0", "--no-color", "--no-renames", "--no-ext-diff", before, after)
    for line in diff.splitlines():
        if line.startswith("diff --git "):
            path, header = "", True
        elif header and line.startswith(("--- a/", "+++ b/")):
            path = line[6:].rstrip("\t")
        elif line.startswith("@@"):
            header = False
        elif not header and line[:1] in ("+", "-") and sum(map(str.isalnum, line)) > 2:
            (added if line[0] == "+" else removed)[path].append(line[1:].strip())
    return added, removed


def _recent(cwd: Path, develop: str, days: int, paths: List[str]) -> List[Tuple[str, str]]:
    """Коммиты develop за ``days`` дней, которые трогали файлы ``paths``: sha и заголовок."""
    if not paths:
        return []
    log = git(cwd, "log", "--first-parent", f"--since={days} days ago", "--format=%H%x09%s", "--stdin",
              told="\n".join((develop, "--", *paths, "")))
    return [(sha, title) for sha, _tab, title in (row.partition("\t") for row in log.splitlines())]


def _noticeable(lost: int, added: int) -> bool:
    share = lost / added if added else 0.0
    return lost >= LOST_MIN and share >= LOST_SHARE or lost >= WHOLE_MIN and share >= WHOLE_SHARE


def lost_work(cwd: Path, develop: str, merged: str, days: int = DAYS) -> List[Lost]:
    """Коммиты ``develop`` за ``days`` дней, у которых слияние ``merged`` снимает заметную часть строк."""
    brought, taken = _lines(cwd, develop, merged)
    moved: Set[str] = {line for lines in brought.values() for line in lines}
    gone = {path: left for path, lines in taken.items() if (left := set(lines) - moved)}
    found = []
    for sha, title in _recent(cwd, develop, days, sorted(gone)):
        if not _exists(cwd, f"{sha}^1"):  # край неполной истории: сравнить не с чем
            continue
        added, _removed = _lines(cwd, f"{sha}^1", sha)
        counted = {path: sum(line in gone.get(path, ()) for line in lines) for path, lines in added.items()}
        lost = {path: count for path, count in counted.items() if count}
        count, total = sum(lost.values()), sum(map(len, added.values()))
        if _noticeable(count, total):
            named = _NUMBER_RE.search(title)
            number = (named[1] or named[2]) if named else sha[:9]
            found.append(Lost(number, title, count, total, tuple(sorted(lost, key=lambda path: -lost[path]))))
    return found


def said_in(text: str) -> Set[str]:
    """Номера PR, о снятии которых в тексте сказано прямо."""
    return set(_SAID_RE.findall(text))


def main() -> int:
    parser = argparse.ArgumentParser(description="PR не снимает молча чужую свежую работу")
    parser.add_argument("--merged", default="HEAD", help="слияние PR с develop (первый родитель - develop)")
    parser.add_argument("--days", type=int, default=DAYS)
    parser.add_argument("--repo", type=Path, default=Path("."))
    options = parser.parse_args()
    said = said_in(os.environ.get("FRESH_WORK_TEXT", ""))
    lost = lost_work(options.repo, f"{options.merged}^1", options.merged, options.days)
    silent = [work for work in lost if work.number not in said]
    for work in lost:
        mark = "FAIL" if work in silent else "ok, сказано в PR"
        print(f"[{mark}] снимает {work.lines} из {work.added} строк #{work.number}: {work.title}")
        print("".join(f"    {path}\n" for path in work.files[:8]), end="")
    if silent:
        numbers = ", ".join(f"«снимает #{work.number}»" for work in silent)
        print("\nНе нарочно - значит, ветка собрана со старого дерева: проверь `git diff --stat origin/develop...HEAD`."
              f"\nНарочно - скажи об этом в теле PR ({numbers}) и перезапусти задание.")
        return 1
    print("fresh_work_check: OK - чужая работа последних дней на месте")
    return 0


if __name__ == "__main__":
    sys.exit(main())
