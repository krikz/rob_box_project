#!/usr/bin/env python3
"""process_guard — сторож обязательных процессов контейнера (#5255).

``ros2 launch`` не завершается, когда умирает один из его узлов: контейнер остаётся ``Up``, а работа стоит.
28.11.2026 так девять суток простояла одометрия: ``icp_odometry`` упал на утверждении апстрима rtabmap_ros,
``rtabmap`` и сам launch остались жить, healthcheck у контейнера не было.

Сторож запускается стартовым скриптом рядом с launch и раз в ``--interval`` секунд сверяет имена процессов
контейнера со списком обязательных. Пропал обязательный процесс — сторож пишет, какой именно, и выходит с кодом 1;
стартовый скрипт гасит launch и выходит, ``restart: unless-stopped`` поднимает контейнер заново.

Имена процессов читаются из ``/proc/<pid>/comm``. ROS-узел сторож не создаёт и граф не трогает: проба стоит
одно чтение каталога (#5242 — пробы, которые создают узел, раскачивают граф у всех участников).

Имя — это ``comm`` процесса: имя исполняемого файла, обрезанное ядром до 15 символов (``led_matrix_driver`` виден
как ``led_matrix_driv``). Для узлов на Python ``comm`` — ``python3``, им нужен другой признак жизни.

Использование::

    process_guard.py run rtabmap icp_odometry      # сторож: работает, пока все обязательные на месте
    process_guard.py check rtabmap icp_odometry    # разовая проверка: код 0 — все на месте, 1 — кого-то нет
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path
from typing import Callable, Iterable, List, Sequence, Set

PROC = Path("/proc")

#: Ядро Linux хранит в ``comm`` не больше 15 символов имени.
COMM_LIMIT = 15

#: Сколько ждать появления всех обязательных процессов после старта контейнера.
DEFAULT_GRACE_S = 60.0
#: Пауза между сверками.
DEFAULT_INTERVAL_S = 2.0
#: Сколько сверок подряд процесс должен отсутствовать, чтобы это стало отказом.
DEFAULT_MISSES = 2


def comm_name(name: str) -> str:
    """Имя процесса в том виде, в каком его хранит ядро."""
    return name[:COMM_LIMIT]


def running_names(proc: Path = PROC) -> Set[str]:
    """Имена (``comm``) всех процессов, видимых в ``proc``."""
    names: Set[str] = set()
    for entry in proc.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            names.add((entry / "comm").read_text(encoding="utf-8", errors="replace").strip())
        except OSError:
            continue  # процесс завершился между чтением каталога и файла
    return names


def missing(required: Sequence[str], running: Iterable[str]) -> List[str]:
    """Обязательные процессы, которых нет среди запущенных; порядок — как в ``required``."""
    alive = set(running)
    return [name for name in required if comm_name(name) not in alive]


def watch(
    required: Sequence[str],
    interval_s: float = DEFAULT_INTERVAL_S,
    grace_s: float = DEFAULT_GRACE_S,
    misses_to_fail: int = DEFAULT_MISSES,
    snapshot: Callable[[], Iterable[str]] = running_names,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> List[str]:
    """Следить за обязательными процессами; вернуть список пропавших, когда отказ подтверждён.

    Пока все обязательные процессы ни разу не были видны вместе, их отсутствие прощается в течение ``grace_s``:
    launch поднимает узлы не мгновенно. После этого отказ — ``misses_to_fail`` сверок подряд без процесса:
    одна сверка может попасть между чтением каталога и файла.
    """
    started = clock()
    seen_all = False
    streak = 0
    while True:
        absent = missing(required, snapshot())
        if not absent:
            seen_all = True
            streak = 0
        elif seen_all or clock() - started >= grace_s:
            streak += 1
            if streak >= misses_to_fail:
                return absent
        sleep(interval_s)


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Сторож обязательных процессов контейнера")
    commands = parser.add_subparsers(dest="command", required=True)
    run = commands.add_parser("run", help="работать, пока все обязательные процессы живы")
    run.add_argument("--interval", type=float, default=DEFAULT_INTERVAL_S, help="пауза между сверками, с")
    run.add_argument("--grace", type=float, default=DEFAULT_GRACE_S, help="срок на появление процессов, с")
    run.add_argument("--misses", type=int, default=DEFAULT_MISSES, help="сверок подряд без процесса до отказа")
    run.add_argument("required", nargs="+", help="имена обязательных процессов")
    check = commands.add_parser("check", help="разовая проверка для healthcheck")
    check.add_argument("required", nargs="+", help="имена обязательных процессов")
    return parser


def main(argv: Sequence[str]) -> int:
    args = _parser().parse_args(list(argv))
    if args.command == "check":
        absent = missing(args.required, running_names())
        if absent:
            print(f"[process_guard] нет обязательных процессов: {', '.join(absent)}", file=sys.stderr)
            return 1
        return 0
    print(
        f"[process_guard] сторож процессов: {', '.join(args.required)}; сверка раз в {args.interval:g} с, "
        f"срок на старт {args.grace:g} с",
        file=sys.stderr,
        flush=True,
    )
    absent = watch(args.required, interval_s=args.interval, grace_s=args.grace, misses_to_fail=args.misses)
    print(
        f"[process_guard] нет обязательных процессов: {', '.join(absent)} — выхожу, контейнер перезапустится",
        file=sys.stderr,
        flush=True,
    )
    return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
