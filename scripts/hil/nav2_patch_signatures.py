#!/usr/bin/env python3
"""Подписи бед шести доработок Nav2 в журнале контейнера ``nav2`` (#6302, раздел 5 первого испытания).

Раздел 5 ``docs/runbooks/lyrical-first-trial.md`` спрашивает про каждую доработку ``docker/main/nav2/*.patch`` одно:
воспроизводится ли на Nav2 1.5.4 беда, ради которой она сделана. Этот счётчик отвечает по журналу любого прогона
стенда — отдельной сцены не нужно. В образе робота стоят патчи набора ``light`` (``docker/main/nav2/Dockerfile``), в
образе чистого сима — те же с #4560: у правленого кода подписи его беды — нули, а ``stuck_fast`` — срабатывания правки.
Разбор кода 1.5.4 и откуда каждая подпись — ``docs/research/2026-12-20-nav2-1.5.4-patch-bugs.md``.

Что считается (тексты строк — из исходников Nav2 1.5.4, тег ``c98a7dba``; у Humble 1.1.20 те же, кроме
текста очистки карты — ловятся оба):

* ``aborts`` / ``swallowed`` — ``controller_progress_abort`` (#4694). Срыв ``FollowPath``
  (``[follow_path] [ActionServer] Aborting handle``), после которого ``controller_server`` за
  ``SWALLOW_WINDOW_S`` снова пишет ``Received a goal, begin computing control effort.`` — без очистки карты
  (``Received request to clear entirely``) и без новой цели навигатора (``Begin navigating``) между ними.
  Так ``SimpleActionServer::work()`` берёт ожидающую цель после ``terminate_current``: дерево срыва не видит,
  восстановления нет. ``double_abort`` — два срыва подряд в одну миллисекунду: так выглядит правка
  (``terminate_all`` снимает и ожидающую цель).
* ``stock_progress`` / ``stock_progress_30s`` — ``controller_stuck_against`` (#5003, #5512, #5551). Штатный
  срыв ``Failed to make progress`` (ровно этот текст) и сколько ``FollowPath`` до него шёл; ``_30s`` — шёл не
  меньше ``STOCK_PROGRESS_LONG_S``: корпус простоял срок чекера (``movement_time_allowance`` 30 с).
  ``stuck_fast`` — срывы правки (``Failed to make progress: stuck against obstacle…``), ``patience`` —
  штатный быстрый срыв ``Controller patience exceeded``.
* ``extraction_exhausted`` / ``plan_from_potential`` — ``navfn_gradient_origin`` (#4682):
  ``[PathCalc] Path extraction exhausted`` и ``Failed to create a plan from potential when a legal potential
  was found``.
* ``backups`` / ``backup_instant_collision`` — ``costmap_publish_on_clear`` (#5101) и
  ``behavior_costmap_freshness`` (#5003): отъезд (``Running backup``), который за
  ``INSTANT_COLLISION_S`` кончился своей проверкой столкновения (``Collision Ahead - Exiting DriveOnHeading``)
  — колёса не успели получить ни одной команды. ``backup_since_clear_min`` — наименьший промежуток от очистки
  local costmap до старта отъезда: дерево ждёт 1 с (``CostmapRefills``), за это время копия карты у
  ``behavior_server`` обновляется штатно, если costmap публикуется не реже раза в секунду.

``navfn_refuse_unknown_tail`` по журналу не виден (1.5.4 путь не проверяет и ничего не пишет): для него —
``scripts/hil/diagnostics/plan_tail_check.py`` по bag прогона.

    python3 scripts/hil/nav2_patch_signatures.py <nav2.log> [--events]
    # → NAV2_SIGNATURES aborts=… swallowed=… …
    # --events — ещё по строке SIG на каждое найденное событие (время, текст, промежутки)
"""

from __future__ import annotations

import argparse
import re
import sys
from collections.abc import Iterable, Mapping
from pathlib import Path

#: Ожидающая цель принимается в той же нити сразу после срыва: миллисекунды. Восстановление дерева
#: (очистка карты, расчёт пути) занимает больше; окно с запасом, но меньше такта дерева.
SWALLOW_WINDOW_S = 0.25
#: Штатный срыв по прогрессу после такого хода ``FollowPath`` — корпус стоял весь срок чекера (30 с).
STOCK_PROGRESS_LONG_S = 25.0
#: Проверка столкновения отъезда на первом такте: до публикации первой команды (drive_on_heading.hpp).
INSTANT_COLLISION_S = 0.05

#: ``[<секунды эпохи>] [<узел>]: <текст>`` — так пишет rcutils; перед этим может стоять штамп docker logs.
LINE_RE = re.compile(r"\[(\d{9,}\.\d+)\]\s+\[([^\]]+)\]:\s?(.*)$")

ABORT_FOLLOW_PATH = "[follow_path] [ActionServer] Aborting handle"
GOAL_RECEIVED = "Received a goal, begin computing control effort"
CLEAR_ENTIRELY = "Received request to clear entirely"
BEGIN_NAVIGATING = "Begin navigating from current location"
STOCK_PROGRESS_TEXT = "Failed to make progress"
STUCK_FAST_PREFIX = "Failed to make progress: stuck against obstacle"
PATIENCE_TEXT = "Controller patience exceeded"
EXTRACTION_EXHAUSTED = "[PathCalc] Path extraction exhausted"
PLAN_FROM_POTENTIAL = "Failed to create a plan from potential when a legal potential was found"
RUNNING_BACKUP = "Running backup"
BACKUP_DONE = "backup completed successfully"
BACKUP_FAILED = "backup failed"
COLLISION_AHEAD_DOH = "Collision Ahead - Exiting DriveOnHeading"


def parse_lines(lines: Iterable[str]) -> list[tuple[float, str, str]]:
    """Строки журнала → (секунды, узел, текст). Строки без штампа rcutils пропускаются."""
    events = []
    for line in lines:
        match = LINE_RE.search(line.rstrip("\r\n"))
        if match:
            events.append((float(match.group(1)), match.group(2), match.group(3)))
    events.sort(key=lambda event: event[0])
    return events


def _abort_signatures(events, details):
    aborts = swallowed = double_abort = 0
    for index, (stamp, _node, message) in enumerate(events):
        if ABORT_FOLLOW_PATH not in message:
            continue
        aborts += 1
        for later_stamp, _later_node, later in events[index + 1:]:
            if ABORT_FOLLOW_PATH in later:
                if later_stamp - stamp <= 0.001:
                    double_abort += 1
                break
            if CLEAR_ENTIRELY in later or BEGIN_NAVIGATING in later:
                break
            if GOAL_RECEIVED in later:
                gap = later_stamp - stamp
                if gap <= SWALLOW_WINDOW_S:
                    swallowed += 1
                    details.append(f"SIG abort_swallowed t={stamp:.3f} next_goal_after={gap:.3f}s msg='{message}'")
                break
    return aborts, swallowed, double_abort


def _progress_signatures(events, details):
    stock = stock_long = stuck_fast = patience = 0
    goal_started = None
    for stamp, node, message in events:
        if node != "controller_server":
            continue
        if GOAL_RECEIVED in message:
            goal_started = stamp
        elif message.strip() == STOCK_PROGRESS_TEXT:
            stock += 1
            ran = stamp - goal_started if goal_started is not None else None
            if ran is not None and ran >= STOCK_PROGRESS_LONG_S:
                stock_long += 1
            ran_text = f"{ran:.2f}s" if ran is not None else "unknown"
            details.append(f"SIG stock_progress t={stamp:.3f} follow_path_ran={ran_text}")
        elif message.startswith(STUCK_FAST_PREFIX):
            stuck_fast += 1
        elif PATIENCE_TEXT in message:
            patience += 1
    return stock, stock_long, stuck_fast, patience


def _backup_signatures(events, details):
    backups = instant = 0
    since_clear = []
    last_local_clear = None
    for index, (stamp, node, message) in enumerate(events):
        if CLEAR_ENTIRELY in message and "local_costmap" in (node + " " + message):
            last_local_clear = stamp
            continue
        if RUNNING_BACKUP not in message:
            continue
        backups += 1
        if last_local_clear is not None:
            since_clear.append(stamp - last_local_clear)
        for later_stamp, _later_node, later in events[index + 1:]:
            if BACKUP_DONE in later or RUNNING_BACKUP in later:
                break
            if COLLISION_AHEAD_DOH in later or BACKUP_FAILED in later:
                gap = later_stamp - stamp
                if COLLISION_AHEAD_DOH in later and gap <= INSTANT_COLLISION_S:
                    instant += 1
                    clear_text = f"{stamp - last_local_clear:.3f}s" if last_local_clear is not None else "none"
                    details.append(
                        f"SIG backup_instant_collision t={stamp:.3f} after={gap:.3f}s since_local_clear={clear_text}"
                    )
                break
    return backups, instant, (min(since_clear) if since_clear else None)


def scan(lines: Iterable[str]) -> tuple[dict[str, object], list[str]]:
    """Счётчики подписей и строки событий ``SIG …`` (для ``--events``)."""
    events = parse_lines(lines)
    details: list[str] = []
    aborts, swallowed, double_abort = _abort_signatures(events, details)
    stock, stock_long, stuck_fast, patience = _progress_signatures(events, details)
    backups, instant, since_clear_min = _backup_signatures(events, details)
    counts: dict[str, object] = {
        "aborts": aborts,
        "swallowed": swallowed,
        "double_abort": double_abort,
        "stock_progress": stock,
        "stock_progress_30s": stock_long,
        "stuck_fast": stuck_fast,
        "patience": patience,
        "extraction_exhausted": sum(EXTRACTION_EXHAUSTED in message for _s, _n, message in events),
        "plan_from_potential": sum(PLAN_FROM_POTENTIAL in message for _s, _n, message in events),
        "backups": backups,
        "backup_instant_collision": instant,
        "backup_since_clear_min": since_clear_min,
    }
    return counts, details


def format_summary(counts: Mapping[str, object]) -> str:
    """Одна строка ``NAV2_SIGNATURES key=value …`` в порядке ``scan``."""
    parts = []
    for key, value in counts.items():
        if value is None:
            parts.append(f"{key}=none")
        elif isinstance(value, float):
            parts.append(f"{key}={value:.3f}")
        else:
            parts.append(f"{key}={value}")
    return "NAV2_SIGNATURES " + " ".join(parts)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log", type=Path, help="журнал контейнера nav2 (docker logs nav2 > nav2.log)")
    parser.add_argument("--events", action="store_true", help="печатать строку SIG на каждое событие")
    args = parser.parse_args(argv)
    lines = args.log.read_text(encoding="utf-8", errors="replace").splitlines()
    counts, details = scan(lines)
    if args.events:
        for line in details:
            print(line)
    print(format_summary(counts))
    return 0


if __name__ == "__main__":
    sys.exit(main())
