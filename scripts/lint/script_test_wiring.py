#!/usr/bin/env python3
"""Сторож «тест написан, но CI его не запускает» (issue #5176, ADR-0057).

Судит все ``test_*.py`` и ``test_*.sh`` репозитория вне ``src/``. Тест подключён, если его запускает команда
``run:`` какого-нибудь файла ``.github/``:

* он назван путём от корня репозитория или модулем (``python -m unittest scripts.lint.test_x``);
* либо это ``.py``, ``pytest`` идёт каталогом, где он лежит, и ``--ignore`` его не убирает.

Имя в комментарии, в ``paths:``, в аргументах shellcheck и в ``echo`` тест не запускает. Когда запускается сам
workflow, сторож не смотрит.

Тест, который CI нарочно не запускает, записан в ``script_test_wiring_allow.json``: путь и причина. Запись без
причины, о несуществующем файле и о тесте, который CI уже запускает, — ошибка.

Тесты пакетов ``src/`` запускает ``G: Run Tests``; их сверяет ``scripts/ci/validate_test_packages.py``.

    python scripts/lint/script_test_wiring.py
"""

from __future__ import annotations

import json
import re
import subprocess
import sys
from pathlib import Path, PurePosixPath
from typing import Iterable, Iterator, Mapping, NamedTuple, Sequence

import yaml

REPO = Path(__file__).resolve().parents[2]
ALLOW = Path(__file__).with_name("script_test_wiring_allow.json")
TEST_FILE = re.compile(r"(?!src/)(.*/)?test_[^/]*\.(py|sh)")
#: Команды, которые называют файл, но не запускают его.
NOT_RUNNING = ("shellcheck", "echo", "printf")


class Step(NamedTuple):
    """Слова команд одного шага, слова его команд с pytest и пути ключей ``--ignore``."""

    words: set[str]
    pytest_words: set[str]
    ignored: set[str]

    def runs(self, test: str) -> bool:
        if test in self.words:
            return True
        if not test.endswith(".py"):
            return False
        folders = {str(folder) for folder in PurePosixPath(test).parents} - {"."}
        by_folder = folders & self.pytest_words and not (folders | {test}) & self.ignored
        return test[:-3].replace("/", ".") in self.words or bool(by_folder)


def read_step(script: str) -> Step:
    """Разобрать текст ``run:``: комментарии убрать, продолжения строк склеить, команды разрезать на слова."""
    text = re.sub(r"(^|[ \t])#.*", "", script, flags=re.MULTILINE)
    text = re.sub(r"--ignore\s+", "--ignore=", text.replace("\\\n", " "))
    step = Step(set(), set(), set())
    for command in re.split(r"&&|\|\||[;|\n]", text):
        words = [word.strip("\"'(){}").removeprefix("./").rstrip("/") for word in command.split()]
        words = [word for word in words if word]
        if not words or words[0] in NOT_RUNNING:
            continue
        step.words.update(words)
        step.ignored.update(word.removeprefix("--ignore=") for word in words if word.startswith("--ignore="))
        if "pytest" in words:
            step.pytest_words.update(words)
    return step


def run_scripts(node: object) -> Iterator[str]:
    """Все тексты ``run:`` разобранного YAML — и workflow, и составных действий."""
    if isinstance(node, dict):
        for key, value in node.items():
            if key == "run" and isinstance(value, str):
                yield value
            else:
                yield from run_scripts(value)
    elif isinstance(node, list):
        for item in node:
            yield from run_scripts(item)


def problems(tests: Iterable[str], steps: Sequence[Step], allow: Mapping[str, str]) -> list[str]:
    """Тесты, которые никто не запускает, и негодные записи allowlist; пустой список — всё в порядке."""
    tests = set(tests)
    started = {test for test in tests if any(step.runs(test) for step in steps)}
    found = [f"{test}: CI его не запускает" for test in sorted(tests - started - set(allow))]
    for test, reason in sorted(allow.items()):
        if not reason.strip():
            found.append(f"{test}: в {ALLOW.name} нет причины")
        elif test not in tests:
            found.append(f"{test}: лишняя запись в {ALLOW.name}, такого теста нет")
        elif test in started:
            found.append(f"{test}: лишняя запись в {ALLOW.name}, CI его запускает")
    return found


def main() -> int:
    listing = subprocess.run(
        ["git", "-C", str(REPO), "ls-files", "-z"], check=True, capture_output=True, encoding="utf-8"
    )
    tests = [path for path in listing.stdout.split("\0") if TEST_FILE.fullmatch(path)]
    steps = [
        read_step(script)
        for path in sorted((REPO / ".github").rglob("*.y*ml"))
        for script in run_scripts(yaml.safe_load(path.read_text(encoding="utf-8")))
    ]
    allow = json.loads(ALLOW.read_text(encoding="utf-8"))
    found = problems(tests, steps, allow)
    if found:
        print("FAIL: тесты вне src/ и CI (issue #5176):", *found, sep="\n  - ", file=sys.stderr)
        print(
            f"Назови тест в команде workflow либо запиши путь и причину в scripts/lint/{ALLOW.name}.", file=sys.stderr
        )
        return 1
    print(f"OK: тестов вне src/ — {len(tests)}, CI запускает {len(tests) - len(allow)}, с причиной нет — {len(allow)}.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
