#!/usr/bin/env python3
"""Выровнять доли каталога tests/unit по времени: подобрать добавку SHARD_SALT по журналам CI.

    python scripts/ci/unit_shard_balance.py 156144025911 156144026005
    python scripts/ci/unit_shard_balance.py --logs shard1.log shard2.log

Зачем. Доля файла считается от хеша его пути (tests/unit/conftest.py): файлы делятся поровну, секунды - нет.
Добавка к пути перед хешем меняет раскладку целиком; скрипт перебирает добавки и называет те, с которыми самая
долгая доля короче всего.

Откуда время. Доля идёт в несколько потоков pytest-xdist с ключом -v: строка `[gw2] [ 40%] PASSED tests/unit/...::тест`
в журнале GitHub несёт метку времени конца теста. Время теста - от конца прежнего теста того же потока; первый тест
потока считается от строки `4 workers [N items]`. Сумма по файлу не зависит от того, в какой доле файл шёл; задание
доли короче своей суммы во столько раз, сколько потоков.

Аргументы - id заданий «Offline Unit Tests — tests/unit K/N» одного запуска, в любом порядке; журналы читает
`gh api`. С ключом --logs журналы берутся из файлов.

Что делать с ответом: вписать добавку в SHARD_SALT (tests/unit/conftest.py), поправить закреплённые доли в
tests/unit/test_unit_tree_shards.py и сверить журналы долей нового запуска с прежним: набор тестов и итоги те же.
"""

from __future__ import annotations

import argparse
import importlib.util
import re
import subprocess
import sys
from datetime import datetime
from pathlib import Path
from typing import Callable

ROOT = Path(__file__).resolve().parents[2]
CONFTEST = ROOT / "tests" / "unit" / "conftest.py"
REPO = "krikz/rob_box_project"
STAMP = r"(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d(?:\.\d+)?)Z"
TEST_LINE = re.compile(
    rf"^{STAMP} \[(gw\d+)\] \[ *\d+%\] (?:PASSED|FAILED|SKIPPED|ERROR|XFAIL|XPASS) (tests/unit/\S+?)::"
)
WORKERS_READY = re.compile(rf"^{STAMP} \d+ workers \[\d+ items\]")


def _moment(text: str) -> datetime:
    head, _, fraction = text.partition(".")
    return datetime.fromisoformat(f"{head}.{(fraction + '000000')[:6]}")


def file_seconds(log: str) -> dict[str, float]:
    """Секунды по файлам из журнала одной доли. Строки до `N workers [M items]` и чужие шаги не считаются."""
    seconds: dict[str, float] = {}
    ready: datetime | None = None
    ended: dict[str, datetime] = {}
    for line in log.splitlines():
        workers = WORKERS_READY.match(line)
        if workers:
            ready, ended = _moment(workers.group(1)), {}
            continue
        found = TEST_LINE.match(line)
        if not found or ready is None:
            continue
        now, worker, path = _moment(found.group(1)), found.group(2), found.group(3)
        seconds[path] = seconds.get(path, 0.0) + (now - ended.get(worker, ready)).total_seconds()
        ended[worker] = now
    return seconds


def load_conftest():
    """Модуль tests/unit/conftest.py: счёт доли берётся у него, второй формулы в скрипте нет."""
    spec = importlib.util.spec_from_file_location("unit_tree_conftest", CONFTEST)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    try:
        spec.loader.exec_module(module)
    except ModuleNotFoundError as error:
        place = CONFTEST.relative_to(ROOT).as_posix()
        raise SystemExit(f"{place} не импортируется ({error}): скрипту нужен pytest") from error
    return module


def shard_sums(seconds: dict[str, float], total: int, salt: str, shard_number: Callable[..., int]) -> list[float]:
    sums = [0.0] * total
    for path, value in seconds.items():
        sums[shard_number(path, total, salt) - 1] += value
    return sums


def best_salts(
    seconds: dict[str, float], total: int, tries: int, shard_number: Callable[..., int]
) -> list[tuple[float, str, list[float]]]:
    """Добавки `0:` … `tries-1:` по возрастанию самой долгой доли: (секунды самой долгой, добавка, доли)."""
    found = []
    for number in range(tries):
        salt = f"{number}:"
        sums = shard_sums(seconds, total, salt, shard_number)
        found.append((max(sums), salt, sums))
    return sorted(found)


def job_log(job_id: str) -> str:
    done = subprocess.run(  # noqa: S603, S607
        ["gh", "api", f"repos/{REPO}/actions/jobs/{job_id}/logs"], capture_output=True, timeout=300
    )
    if done.returncode != 0:
        raise SystemExit(f"журнал задания {job_id}: {done.stderr.decode('utf-8', 'replace')[:300]}")
    return done.stdout.decode("utf-8", "replace")


def _row(sums: list[float]) -> str:
    return ", ".join(f"{value:.0f}" for value in sums)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Подобрать добавку SHARD_SALT: самая долгая доля tests/unit короче всего"
    )
    parser.add_argument("jobs", nargs="*", help="id заданий долей одного запуска")
    parser.add_argument("--logs", nargs="+", type=Path, help="журналы долей из файлов вместо gh api")
    parser.add_argument("--total", type=int, default=2, help="число долей")
    parser.add_argument("--tries", type=int, default=400, help="сколько добавок перебрать")
    args = parser.parse_args(argv)
    if bool(args.jobs) == bool(args.logs):
        parser.error("нужны либо id заданий, либо --logs с файлами журналов")
    logs = (
        [path.read_text(encoding="utf-8", errors="replace") for path in args.logs]
        if args.logs
        else map(job_log, args.jobs)
    )

    seconds: dict[str, float] = {}
    for log in logs:
        for path, value in file_seconds(log).items():
            seconds[path] = seconds.get(path, 0.0) + value
    if not seconds:
        print(
            "в журналах нет строк тестов tests/unit с итогом: это журналы заданий долей с ключом -v?", file=sys.stderr
        )
        return 1

    conftest = load_conftest()
    everything = sum(seconds.values())
    even = everything / args.total
    print(f"файлов {len(seconds)}, тестов на {everything:.0f} с, поровну на {args.total} долей: {even:.0f} с")
    print("самые долгие файлы:")
    for path, value in sorted(seconds.items(), key=lambda pair: -pair[1])[:8]:
        print(f"  {value:6.1f} с  {path}")
    now = shard_sums(seconds, args.total, conftest.SHARD_SALT, conftest.shard_number)
    print(f"сейчас, добавка {conftest.SHARD_SALT!r}: доли {_row(now)} с, самая долгая {max(now):.0f} с")
    print("лучшие добавки:")
    for worst, salt, sums in best_salts(seconds, args.total, args.tries, conftest.shard_number)[:5]:
        print(f"  {salt!r}: доли {_row(sums)} с, самая долгая {worst:.0f} с")
    return 0


if __name__ == "__main__":
    sys.exit(main())
