#!/usr/bin/env python3
"""Вердикт ступеней 4–7 раздела 4.5 по записи scripts/hil/ladder/run_nav_steps.sh.

    python3 scripts/hil/ladder/nav_steps_verdict.py <каталог записи>

Строка на ступень: «[N] что: PASS|INFO|FAIL — подробности»; код выхода 1, если есть FAIL. Номера и нормы — runbook
``docs/runbooks/lyrical-first-trial.md`` §4.5; ступени 2 и 10 считаются заодно: журналы те же.

Прежние стенды (наборы №2, №3, №6, №7 и №8, 20–22.12.2026, мир ``polygon``): обе цели взяты, пропусков такта за две
цели 11–29 — это 1,6–4,1 % тактов, доля ядра у ``controller_server`` 22,8–29,6 %.
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path
from typing import Dict, List, NamedTuple, Optional

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from nav2_loop_skips import count_loop_skips  # noqa: E402

#: Такт controller_server, пока в журнале нет строки с настоящим.
CONTROLLER_HZ = 20.0
RATE_RE = re.compile(r"Control loop missed its desired rate of ([\d.]+)\s*Hz")
#: Пропущено не больше — как на прежних стендах (худший — 4,1 %).
SKIPS_USUAL = 0.05
#: «Каждый такт» из runbook: пропущен каждый второй и чаще.
SKIPS_BROKEN = 0.5
#: Доля ядра на Humble, маршрут этажа, 16.12.2026. Выше — не отказ: решает владелец.
HUMBLE_CORE_SHARE = 0.31
#: Ступень 2: этих строк в журнале nav2 быть не должно.
NAV2_TROUBLE = ("Transform timeout", "Extrapolation Error", "Segmentation fault", "process has died")
#: Ступень 10: сторож счёл обычную цель сиротой.
ORPHAN = "#4458 сирота"


class Goal(NamedTuple):
    status: str
    seconds: float


class Processes(NamedTuple):
    """Процессы Nav2 на Main в один миг. Номер ``absent`` — процесса нет."""

    controller: str
    ticks: Optional[int]
    navigator: str
    at: float
    ticks_per_second: float


class Check(NamedTuple):
    number: str
    what: str
    status: str
    details: str

    def line(self) -> str:
        return f"[{self.number}] {self.what}: {self.status} — {self.details}"


def parse_goal(text: str) -> Goal:
    """Итог цели из строк пробы ``<время> NAV_SENT …`` и ``<время> NAV_RESULT … status=…``."""
    stamps: Dict[str, float] = {}
    status = "итога нет"
    for line in text.splitlines():
        parts = line.split()
        if len(parts) < 2 or parts[1] not in ("NAV_SENT", "NAV_RESULT", "ERROR"):
            continue
        stamps[parts[1]] = float(parts[0])
        if parts[1] != "NAV_SENT":
            status = parts[-1].partition("=")[2]
    seconds = stamps["NAV_RESULT"] - stamps["NAV_SENT"] if {"NAV_SENT", "NAV_RESULT"} <= set(stamps) else 0.0
    return Goal(status, seconds)


def parse_processes(text: str) -> Processes:
    rows = {parts[0]: parts[1:] for parts in (line.split() for line in text.splitlines()) if len(parts) > 1}
    controller = rows["controller_server"]
    ticks = int(controller[1]) if len(controller) > 1 else None
    at, ticks_per_second = rows["clock"]
    return Processes(controller[0], ticks, rows["bt_navigator"][0], float(at), float(ticks_per_second))


def _goal_check(number: str, what: str, goal: Goal, trouble: str = "") -> Check:
    if trouble:
        return Check(number, what, "FAIL", trouble)
    if goal.status != "SUCCEEDED":
        return Check(number, what, "FAIL", f"не взята: {goal.status}")
    return Check(number, what, "PASS", f"взята за {goal.seconds:.1f} с")


def _navigator_trouble(before: Processes, after: Processes) -> str:
    if after.navigator == before.navigator != "absent":
        return ""
    return f"bt_navigator не пережил цели: был процесс {before.navigator}, стал {after.navigator}"


def _skips_check(nav2_log: str, driving_s: float) -> Check:
    what = "пропуски такта"
    if driving_s <= 0:
        return Check("6", what, "FAIL", "робот не ехал — считать не из чего")
    rate = RATE_RE.search(nav2_log)
    ticks = driving_s * (float(rate.group(1)) if rate else CONTROLLER_HZ)
    skipped = count_loop_skips(nav2_log)["controller"]
    share = skipped / ticks
    details = f"{skipped} из {ticks:.0f} тактов, {share:.1%}"
    if share >= SKIPS_BROKEN:
        return Check("6", what, "FAIL", f"{details}: контроллер не успевает")
    if share > SKIPS_USUAL:
        return Check("6", what, "INFO", f"{details}: на прежних стендах не больше 4,1 %")
    return Check("6", what, "PASS", details)


def _core_check(before: Processes, after: Processes) -> Check:
    what = "доля ядра controller_server"
    if after.controller != before.controller or before.ticks is None or after.ticks is None:
        return Check("7", what, "FAIL", f"процесс сменился: был {before.controller}, стал {after.controller}")
    share = (after.ticks - before.ticks) / before.ticks_per_second / (after.at - before.at)
    details = f"{share:.1%} за {after.at - before.at:.0f} с"
    if share > HUMBLE_CORE_SHARE:
        return Check("7", what, "INFO", f"{details}: на Humble было 31 % — решает владелец")
    return Check("7", what, "PASS", details)


def _lines_check(number: str, what: str, log: str, markers) -> Check:
    found = [line for line in log.splitlines() if any(marker in line for marker in markers)]
    if found:
        return Check(number, what, "FAIL", f"строк {len(found)}, первая: {found[0][:200]}")
    return Check(number, what, "PASS", "строк нет")


def evaluate(
    first: Goal, second: Goal, before: Processes, after: Processes, nav2_log: str, watchdog_log: str
) -> List[Check]:
    return [
        _lines_check("2", "TF и падения в журнале nav2", nav2_log, NAV2_TROUBLE),
        _goal_check("4", "цель по прямой", first),
        _goal_check("5", "вторая цель подряд", second, _navigator_trouble(before, after)),
        _skips_check(nav2_log, first.seconds + second.seconds),
        _core_check(before, after),
        _lines_check("10", "сторож не счёл цели сиротами", watchdog_log, (ORPHAN,)),
    ]


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("record", type=Path, help="каталог записи run_nav_steps.sh")
    record = parser.parse_args(argv).record

    def read(name: str) -> str:
        return (record / name).read_text(encoding="utf-8", errors="replace")

    checks = evaluate(
        parse_goal(read("goal_1.txt")),
        parse_goal(read("goal_2.txt")),
        parse_processes(read("processes_before.txt")),
        parse_processes(read("processes_after.txt")),
        read("nav2.log"),
        read("watchdog.log"),
    )
    failed = sum(check.status == "FAIL" for check in checks)
    print("\n".join(check.line() for check in checks))
    print(f"Итог: FAIL — {failed}")
    return 1 if failed else 0


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    raise SystemExit(main())
