#!/usr/bin/env python3
"""Замеры остановки для пробы Э1 (docs/runbooks/quest-site-probe.md, раздел 4): разбор записи тем.

Запись делает scripts/quest/probe_recorder.py на Main Pi (запуск — scripts/quest/probe_record.sh). Этот файл
считает по записи времена остановки. Нужна только стандартная библиотека:

    python3 scripts/quest/probe_stop_times.py запись.csv --cut 1796972400.123
    python3 scripts/quest/probe_stop_times.py запись.csv

--cut — отметка `date +%s.%N`, снятая на Main Pi перед обрывом (раздел 4.2). Без --cut отсчёт идёт от последней
ненулевой команды консоли в записи (раздел 4.3: момент, когда пропал шлем, на Main Pi не виден).

Что считается (секунды от точки отсчёта; отрицательное число — «до неё»):
  консоль                       последнее сообщение /cmd_vel_quest: любое и ненулевое;
  выход twist_mux               последнее ненулевое сообщение и первое нулевое после него. twist_mux сам ноль
                                не шлёт: он пересылает сообщения входа. Нулевое сообщение на выходе значит, что
                                ноль прислал один из входов; без него колёса останавливает срок контроллера шасси;
  колёса встали                 начало отрезка, где скорость колёс в /joint_states держится нулевой SETTLE_S;
  аварийный стоп                первое сообщение /cmd_vel_emergency после точки отсчёта, их число и частота;
  другой вход взял управление   ненулевые сообщения на выходе twist_mux позже, чем срок входа консоли после
                                её последнего сообщения. Так выглядит цель Nav2, которая поехала после обрыва.

Скорость робота берётся из /joint_states, а не из /odom. /odom считает icp_odometry по лидару: на подставке
корпус не движется, а у стоящего робота в нём шум до 0,08 м/с и 0,12 рад/с (замер 11.12.2026, 15 с).
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

HEADER = ("wall_s", "topic", "v1", "v2")

QUEST = "/cmd_vel_quest"
EMERGENCY = "/cmd_vel_emergency"
NAVIGATION = "/cmd_vel"
MUX_OUT = "/diff_drive_controller/cmd_vel_unstamped"
WHEELS = "/joint_states"

TWIST, JOINTS = "twist", "joints"
#: Темы записи: имя -> (вид сообщения, что это). Этот же список читает рекордер.
#: Для Twist v1 = linear.x (м/с), v2 = angular.z (рад/с). Для /joint_states v1 и v2 — скорость левого и правого
#: борта (рад/с): из колёс борта берётся то, что вращается быстрее.
TOPICS = {
    QUEST: (TWIST, "вход консоли"),
    EMERGENCY: (TWIST, "вход аварийного стопа"),
    NAVIGATION: (TWIST, "вход навигации"),
    MUX_OUT: (TWIST, "выход twist_mux"),
    WHEELS: (JOINTS, "колёса: скорость по датчикам моторов"),
}
#: Колёса бортов: имена joint из docker/main/config/controllers/controller_manager.yaml.
LEFT_WHEELS = ("left_front_wheel_joint", "left_rear_wheel_joint")
RIGHT_WHEELS = ("right_front_wheel_joint", "right_rear_wheel_joint")

#: Меньше этого — ноль. Команды: м/с и рад/с.
ZERO_TWIST = 0.01
#: Колёса, рад/с. При радиусе колеса 0,1143 м это 0,011 м/с. У стоящего робота в /joint_states ровно 0
#: (замер 11.12.2026: 750 сообщений за 15 с).
ZERO_WHEEL = 0.1
#: Сколько секунд скорость должна держаться нулевой, чтобы считать, что колёса встали.
SETTLE_S = 0.3
#: Окно перед точкой отсчёта, в котором колёса обязаны вращаться, иначе замер ничего не говорит.
MOVING_WINDOW_S = 1.0
#: Срок входа консоли в twist_mux (docker/main/config/twist_mux/twist_mux.yaml).
QUEST_TIMEOUT_S = 0.5

Sample = tuple[float, float, float]


class RecordError(ValueError):
    """Запись нельзя разобрать."""


def read_rows(path: Path) -> list[tuple[float, str, float, float]]:
    with path.open(encoding="utf-8", newline="") as source:
        reader = csv.reader(source)
        header = next(reader, None)
        if tuple(header or ()) != HEADER:
            raise RecordError(f"{path}: первая строка {header}, нужна {list(HEADER)}")
        lines = list(enumerate(reader, start=2))
    rows = []
    for position, (number, row) in enumerate(lines):
        if len(row) != len(HEADER):
            if position == len(lines) - 1:
                # Последняя строка оборвана: запись забрали, пока рекордер писал.
                continue
            raise RecordError(f"{path}: строка {number}: полей {len(row)}, нужно {len(HEADER)}")
        try:
            moment, first, second = float(row[0]), float(row[2]), float(row[3])
        except ValueError as error:
            raise RecordError(f"{path}: строка {number}: {error}") from error
        if not (math.isfinite(moment) and math.isfinite(first) and math.isfinite(second)):
            raise RecordError(f"{path}: строка {number}: не число {row}")
        rows.append((moment, row[1], first, second))
    return sorted(rows)


def _moving(sample: Sample, zero: float) -> bool:
    return abs(sample[1]) > zero or abs(sample[2]) > zero


def _stopped_at(samples: list[Sample], start: float, zero: float) -> float | None:
    """Начало первого после start отрезка, где скорость держится нулевой SETTLE_S. Отрезок без конца не годится."""
    candidate = None
    for sample in samples:
        if sample[0] < start:
            continue
        if _moving(sample, zero):
            candidate = None
        elif candidate is None:
            candidate = sample[0]
        if candidate is not None and sample[0] - candidate >= SETTLE_S:
            return candidate
    return None


def stop_times(rows: list[tuple[float, str, float, float]], cut: float | None = None) -> dict:
    by_topic: dict[str, list[Sample]] = {topic: [] for topic in TOPICS}
    for moment, topic, first, second in rows:
        if topic in by_topic:
            by_topic[topic].append((moment, first, second))

    quest = by_topic[QUEST]
    quest_commands = [sample[0] for sample in quest if _moving(sample, ZERO_TWIST)]
    if cut is None:
        if not quest_commands:
            raise RecordError(f"в записи нет ненулевых сообщений {QUEST}: точку отсчёта задайте через --cut")
        reference, reference_kind = quest_commands[-1], "last_quest_command"
    else:
        reference, reference_kind = cut, "cut"

    def offset(moment: float | None) -> float | None:
        return None if moment is None else round(moment - reference, 3)

    mux = by_topic[MUX_OUT]
    mux_commands = [sample[0] for sample in mux if _moving(sample, ZERO_TWIST)]
    mux_last_command = mux_commands[-1] if mux_commands else None
    mux_zero_after = None
    if mux_last_command is not None:
        mux_zero_after = next((sample[0] for sample in mux if sample[0] > mux_last_command), None)

    emergency = [sample[0] for sample in by_topic[EMERGENCY] if sample[0] >= reference]
    emergency_rate = None
    first_second = [moment for moment in emergency if moment - emergency[0] <= 1.0]
    if len(first_second) >= 2:
        emergency_rate = round((len(first_second) - 1) / (first_second[-1] - first_second[0]), 1)

    takeover = None
    navigation_commands = None
    if quest:
        expired = quest[-1][0] + QUEST_TIMEOUT_S
        takeover = sum(1 for moment in mux_commands if moment > expired)
        navigation_commands = sum(
            1 for sample in by_topic[NAVIGATION] if sample[0] > expired and _moving(sample, ZERO_TWIST)
        )

    wheels = by_topic[WHEELS]
    wheels_before = [sample for sample in wheels if reference - MOVING_WINDOW_S <= sample[0] <= reference]
    return {
        "reference": reference_kind,
        "reference_s": reference,
        "messages": {topic: len(samples) for topic, samples in by_topic.items()},
        "wheels_moved_before": any(_moving(sample, ZERO_WHEEL) for sample in wheels_before),
        "last_quest_s": offset(quest[-1][0] if quest else None),
        "last_quest_command_s": offset(quest_commands[-1] if quest_commands else None),
        "mux_last_command_s": offset(mux_last_command),
        "mux_zero_after_s": offset(mux_zero_after),
        "wheels_stopped_s": offset(_stopped_at(wheels, reference, ZERO_WHEEL)),
        "first_emergency_s": offset(emergency[0] if emergency else None),
        "emergency_messages": len(emergency),
        "emergency_rate_hz": emergency_rate,
        "mux_commands_after_quest_expired": takeover,
        "navigation_commands_after_quest_expired": navigation_commands,
    }


def describe(result: dict) -> str:
    def seconds(value: float | None) -> str:
        return "нет в записи" if value is None else f"{value:+.3f} с"

    kinds = {"cut": "отметка --cut", "last_quest_command": "последняя ненулевая команда консоли"}
    zero_after = result["mux_zero_after_s"]
    lines = [
        f"точка отсчёта:                 {result['reference_s']:.3f} ({kinds[result['reference']]})",
        f"сообщений в записи:            {result['messages']}",
        f"консоль, последнее сообщение:  {seconds(result['last_quest_s'])}"
        f" (ненулевое: {seconds(result['last_quest_command_s'])})",
        f"выход twist_mux, ненулевое:    {seconds(result['mux_last_command_s'])}",
        "выход twist_mux, ноль после:   "
        + ("нет: колёса останавливает срок контроллера" if zero_after is None else seconds(zero_after)),
        f"колёса встали:                 {seconds(result['wheels_stopped_s'])}",
        f"аварийный стоп, первое:        {seconds(result['first_emergency_s'])}",
        f"аварийный стоп, сообщений:     {result['emergency_messages']}"
        + ("" if result["emergency_rate_hz"] is None else f", {result['emergency_rate_hz']} Гц за первую секунду"),
    ]
    takeover = result["mux_commands_after_quest_expired"]
    if takeover:
        lines.append(
            f"ДРУГОЙ ВХОД ВЗЯЛ УПРАВЛЕНИЕ: после срока входа консоли на выходе twist_mux ненулевых сообщений {takeover}"
            f" (ненулевых {NAVIGATION} за то же время: {result['navigation_commands_after_quest_expired']})."
        )
    if not result["messages"][WHEELS]:
        lines.append(f"ЗАМЕР НЕ ГОДЕН: в записи нет {WHEELS} — скорость колёс неизвестна.")
    elif not result["wheels_moved_before"]:
        lines.append(f"ЗАМЕР НЕ ГОДЕН: за {MOVING_WINDOW_S:g} с до точки отсчёта колёса не вращались.")
    elif result["wheels_stopped_s"] is None:
        lines.append(f"Колёса не встали до конца записи (нулевая скорость дольше {SETTLE_S:g} с не найдена).")
    return "\n".join(lines)


def main(arguments: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Времена остановки по записи тем (проба Э1 Quest).")
    parser.add_argument("record", type=Path, help="CSV рекордера")
    parser.add_argument("--cut", type=float, help="отметка date +%%s.%%N перед обрывом, по часам Main Pi")
    parser.add_argument("--json", action="store_true", help="напечатать результат ещё и строкой JSON")
    options = parser.parse_args(arguments)
    try:
        result = stop_times(read_rows(options.record), options.cut)
    except (OSError, RecordError) as error:
        print(f"probe_stop_times: {error}", file=sys.stderr)
        return 2
    print(describe(result))
    if options.json:
        print(json.dumps(result, ensure_ascii=False))
    return 0 if result["wheels_moved_before"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
