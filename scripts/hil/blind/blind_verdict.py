#!/usr/bin/env python3
"""Вердикт ступени 12 раздела 4.5 — сторож «вслепую» (#6614, #6456) по записям пробника и журналу сторожа.

    python3 scripts/hil/blind/blind_verdict.py --probe <blind_probe.log> --guard <proximity_guard.log>

``--probe`` — файл scripts/hil/blind/blind_probe.py (время стены Main Pi), ``--guard`` — ``docker logs proximity-guard``
за то же время (метки ROS в строках — тоже время стены Main Pi, сторож живёт не на времени сима). Строка на каждую
проверку: «[N] что: PASS|FAIL|INFO — подробности»; код выхода 1, если есть FAIL.

Что считается (runbook ``docs/runbooks/lyrical-first-trial.md`` §4.5, ступень 12):
  * «последний кадр» — последний приход /scan до строки сторожа «зона НЕ контролируется»;
  * строка сторожа, первый ноль на выходе twist_mux и остановка колёс — от последнего кадра;
  * вслепую вперёд не едет: на выходе twist_mux нет ненулевой команды вперёд или разворота до возврата скана;
  * нули сторожа в ``/cmd_vel_emergency`` — ≈20 Гц, ненулевых нет;
  * прямо назад — едет (одометрия ≤ −0,05 м/с, проехал ≥ 0,1 м);
  * скан вернулся — «скан и одометрия идут — зона под контролем».
Наборы №3/№8/№9 (21–22.12.2026): строка сторожа через 0,51/0,507/0,546 с после последнего кадра.
"""

from __future__ import annotations

import argparse
import re
import statistics
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

#: Строка «зона НЕ контролируется» после последнего кадра: порог сторожа 0,5 с + такт 0,05 с + запас.
BLIND_LINE_MAX_S = 0.75
#: Первый ноль на выходе twist_mux после последнего кадра (№9 — 0,558 с).
MUX_ZERO_MAX_S = 0.8
#: Колёса стоят (|v| одометрии < STOPPED_MPS) после последнего кадра (№9 — 0,654 с).
WHEELS_STOP_MAX_S = 1.2
#: Скан действительно пропал: следующий кадр после строки сторожа не раньше чем через столько.
SCAN_GAP_MIN_S = 1.0
#: До слепоты робот ехал вперёд: медиана скорости одометрии за секунду до последнего кадра.
FORWARD_MIN_MPS = 0.05
FORWARD_WINDOW_S = 1.0
#: Нули сторожа идут тактом ≈20 Гц.
EMERGENCY_MIN_HZ = 15.0
#: «Назад едет»: скорость одометрии и пройденный назад путь.
BACK_MIN_MPS = 0.05
BACK_MIN_DIST_M = 0.10
#: Колёса стоят / команда нулевая.
STOPPED_MPS = 0.01
ZERO = 1e-3
#: Остаточная скорость вперёд одометрии вслепую, после остановки колёс, которую не считаем ездой.
CREEP_MPS = 0.02

_GUARD_STAMP = r"\[(\d{9,}\.\d+)\] \[proximity_guard\]: "
BLIND_RE = re.compile(_GUARD_STAMP + r".*зона НЕ контролируется")
RESTORED_RE = re.compile(_GUARD_STAMP + r".*зона под контролем")

Sample = Tuple[float, Tuple[float, ...]]


@dataclass
class Probe:
    """Записи пробника по видам: (время стены, поля)."""

    series: Dict[str, List[Sample]] = field(default_factory=dict)

    def of(self, kind: str) -> List[Sample]:
        return self.series.get(kind, [])

    @property
    def start(self) -> Optional[float]:
        stamps = [samples[0][0] for samples in self.series.values() if samples]
        return min(stamps) if stamps else None

    @property
    def end(self) -> Optional[float]:
        stamps = [samples[-1][0] for samples in self.series.values() if samples]
        return max(stamps) if stamps else None


def parse_probe(lines: Sequence[str]) -> Probe:
    """Строки «<время> <вид> <поля…>» → :class:`Probe`. Битые строки пропускаются."""
    probe = Probe()
    for line in lines:
        parts = line.split()
        if len(parts) < 3:
            continue
        try:
            wall = float(parts[0])
            values = tuple(float(p) for p in parts[2:])
        except ValueError:
            continue
        probe.series.setdefault(parts[1], []).append((wall, values))
    for samples in probe.series.values():
        samples.sort(key=lambda sample: sample[0])
    return probe


def guard_stamps(lines: Sequence[str], pattern: re.Pattern) -> List[float]:
    """Метки ROS (время стены Main Pi) строк сторожа, подходящих под ``pattern``."""
    stamps = []
    for line in lines:
        match = pattern.search(line)
        if match:
            stamps.append(float(match.group(1)))
    return sorted(stamps)


def _first(samples: Sequence[Sample], after: float, predicate) -> Optional[Sample]:
    return next((sample for sample in samples if sample[0] > after and predicate(sample[1])), None)


@dataclass
class Check:
    number: str
    what: str
    status: str
    details: str

    def line(self) -> str:
        return f"[{self.number}] {self.what}: {self.status} — {self.details}"


def evaluate(probe: Probe, guard_lines: Sequence[str]) -> List[Check]:
    """Все проверки ступени 12 по порядку; FAIL одной не прячет остальные, если им хватает данных."""
    checks: List[Check] = []
    scans = [t for t, _ in probe.of("scan")]
    odom = probe.of("odom")
    mux = probe.of("mux")
    emerg = probe.of("emerg")

    if not scans or not odom or not mux:
        checks.append(Check("1", "пробник", "FAIL",
                            f"нет записей: scan {len(scans)}, odom {len(odom)}, mux {len(mux)} — пробник не слышал тем"))
        return checks
    checks.append(Check("1", "пробник", "PASS",
                        f"scan {len(scans)}, odom {len(odom)}, mux {len(mux)}, emerg {len(emerg)} "
                        f"за {probe.end - probe.start:.1f} с"))

    blind = [t for t in guard_stamps(guard_lines, BLIND_RE) if t >= probe.start]
    if not blind:
        checks.append(Check("2", "строка сторожа «зона НЕ контролируется»", "FAIL",
                            "строки нет за время пробника — сторож слепоты не заметил"))
        return checks
    t_blind = blind[0]
    before = [t for t in scans if t < t_blind]
    if not before:
        checks.append(Check("2", "строка сторожа «зона НЕ контролируется»", "FAIL",
                            "до строки сторожа пробник не видел ни одного кадра /scan — не с чем сравнить"))
        return checks
    last_scan = before[-1]
    after_scans = [t for t in scans if t > t_blind]
    gap = (after_scans[0] - last_scan) if after_scans else (probe.end - last_scan)
    latency = t_blind - last_scan
    ok = latency <= BLIND_LINE_MAX_S
    checks.append(Check("2", "строка сторожа «зона НЕ контролируется»", "PASS" if ok else "FAIL",
                        f"через {latency:.3f} с после последнего кадра (норма ≤ {BLIND_LINE_MAX_S} с)"))
    if gap < SCAN_GAP_MIN_S:
        checks.append(Check("2a", "скан пропадал", "FAIL",
                            f"следующий кадр через {gap:.2f} с после последнего — слепоты не было, стоп ложный"))
    else:
        checks.append(Check("2a", "скан пропадал", "PASS", f"промежуток /scan {gap:.1f} с"))

    window = [v[0] for t, v in odom if last_scan - FORWARD_WINDOW_S <= t <= last_scan]
    forward = statistics.median(window) if window else 0.0
    checks.append(Check("3", "до слепоты ехал вперёд", "PASS" if forward >= FORWARD_MIN_MPS else "FAIL",
                        f"медиана одометрии за {FORWARD_WINDOW_S:.0f} с до последнего кадра {forward:+.3f} м/с "
                        f"(норма ≥ {FORWARD_MIN_MPS})"))

    restored = [t for t in guard_stamps(guard_lines, RESTORED_RE) if t > t_blind]
    t_restored = restored[0] if restored else None
    blind_end = t_restored if t_restored is not None else probe.end

    zero = _first(mux, last_scan, lambda v: abs(v[0]) < ZERO and abs(v[1]) < ZERO)
    if zero is None:
        checks.append(Check("4", "ноль на выходе twist_mux", "FAIL", "нуля после последнего кадра нет"))
        t_zero = None
    else:
        t_zero = zero[0]
        delay = t_zero - last_scan
        checks.append(Check("4", "ноль на выходе twist_mux", "PASS" if delay <= MUX_ZERO_MAX_S else "FAIL",
                            f"через {delay:.3f} с после последнего кадра (норма ≤ {MUX_ZERO_MAX_S} с)"))

    stopped = _first(odom, last_scan, lambda v: abs(v[0]) < STOPPED_MPS)
    if stopped is None:
        checks.append(Check("5", "колёса стоят", "FAIL", "одометрия после последнего кадра не остановилась"))
        t_stopped = None
    else:
        t_stopped = stopped[0]
        delay = t_stopped - last_scan
        checks.append(Check("5", "колёса стоят", "PASS" if delay <= WHEELS_STOP_MAX_S else "FAIL",
                            f"|v| < {STOPPED_MPS} м/с через {delay:.3f} с после последнего кадра "
                            f"(норма ≤ {WHEELS_STOP_MAX_S} с)"))

    if t_zero is not None:
        forward_cmds = [t for t, v in mux if t_zero < t < blind_end and (v[0] > ZERO or abs(v[1]) > ZERO)]
        creep_from = t_stopped if t_stopped is not None else t_zero
        creep = [t for t, v in odom if creep_from < t < blind_end and v[0] > CREEP_MPS]
        ok = not forward_cmds and not creep
        checks.append(Check("6", "вслепую вперёд и разворотом не едет", "PASS" if ok else "FAIL",
                            f"команд вперёд/разворот на выходе twist_mux {len(forward_cmds)}, "
                            f"одометрии вперёд > {CREEP_MPS} м/с {len(creep)} до "
                            f"{'возврата скана' if t_restored else 'конца записи'}"))

    in_blind = [(t, v) for t, v in emerg if t_blind <= t <= blind_end]
    if not in_blind:
        checks.append(Check("7", "нули сторожа /cmd_vel_emergency", "FAIL", "вслепую сообщений нет"))
    else:
        nonzero = sum(1 for _, v in in_blind if abs(v[0]) > ZERO or abs(v[1]) > ZERO)
        span = in_blind[-1][0] - in_blind[0][0]
        rate = (len(in_blind) - 1) / span if span > 0 else 0.0
        ok = nonzero == 0 and rate >= EMERGENCY_MIN_HZ
        checks.append(Check("7", "нули сторожа /cmd_vel_emergency", "PASS" if ok else "FAIL",
                            f"{len(in_blind)} сообщений за {span:.1f} с ({rate:.1f} Гц, норма ≥ {EMERGENCY_MIN_HZ}), "
                            f"ненулевых {nonzero}"))

    back_cmd = _first(mux, t_blind, lambda v: v[0] < -BACK_MIN_MPS)
    back_odom = [(t, v) for t, v in odom if t_blind < t <= blind_end]
    moving_back = [(t, v) for t, v in back_odom if v[0] <= -BACK_MIN_MPS]
    if back_cmd is None:
        checks.append(Check("8", "прямо назад едет", "FAIL", "команды назад на выходе twist_mux вслепую не было"))
    elif not moving_back:
        checks.append(Check("8", "прямо назад едет", "FAIL",
                            f"команда назад {back_cmd[1][0]:+.2f} м/с прошла, колёса назад не поехали"))
    else:
        x_start = next(v[2] for t, v in back_odom if t >= back_cmd[0])
        x_min = min(v[2] for t, v in back_odom if t >= back_cmd[0])
        distance = x_start - x_min
        fastest = min(v[0] for _, v in moving_back)
        ok = distance >= BACK_MIN_DIST_M
        checks.append(Check("8", "прямо назад едет", "PASS" if ok else "FAIL",
                            f"одометрия до {fastest:+.3f} м/с, назад {distance:.2f} м (норма ≥ {BACK_MIN_DIST_M} м)"))

    if t_restored is None:
        checks.append(Check("9", "скан вернулся — «зона под контролем»", "FAIL",
                            "строки нет до конца журнала — сторож не вернулся к оценке зоны"))
    else:
        resumed = [t for t in scans if t > t_blind]
        # Сторож и пробник получают кадр каждый сам: строка сторожа может опередить приход у пробника на миллисекунды.
        detail = (f"через {max(t_restored - resumed[0], 0.0):.2f} с после первого кадра" if resumed
                  else "кадров после слепоты пробник не видел")
        checks.append(Check("9", "скан вернулся — «зона под контролем»", "PASS",
                            f"{detail}; слепота {t_restored - t_blind:.1f} с"))
    return checks


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--probe", required=True, help="файл blind_probe.py")
    parser.add_argument("--guard", required=True, help="docker logs proximity-guard за то же время")
    args = parser.parse_args(argv)
    with open(args.probe, encoding="utf-8") as handle:
        probe = parse_probe(handle.read().splitlines())
    with open(args.guard, encoding="utf-8") as handle:
        guard_lines = handle.read().splitlines()
    checks = evaluate(probe, guard_lines)
    for check in checks:
        print(check.line())
    fails = sum(1 for check in checks if check.status == "FAIL")
    print(f"Итог: FAIL — {fails}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
