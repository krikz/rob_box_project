#!/usr/bin/env python3
"""Телеметрия моторов из журнала CAN: графики по колёсам и таблица по ступеням команды (#4283).

Вход — журнал ``candump -l`` (строки ``(1797865600.927151) can0 00000931#0000000000000000``), можно ``.gz``.
Снять на Main Pi (только чтение шины, ничего не шлёт)::

    timeout 60 candump -L can0 > /tmp/can_$(date -u +%H%M)Z.log

Разбор на ПК::

    python scripts/diagnostics/vesc_can_plot.py can_1506Z.log.gz --png wheels.png --csv steps.csv

Что берётся с шины (расширенный id = (пакет << 8) | id VESC, числа big-endian, как в прошивке VESC):

- статус 1 (пакет 9): eRPM, ток мотора (×10), duty (×1000);
- статус 4 (пакет 16): температура ключей и мотора (×10), ток от батареи (×10);
- статус 5 (пакет 27): напряжение питания (×10);
- команда SET_DUTY (пакет 0): duty (×100000) — то, что послал ``vesc_nexus``.

Какое колесо за каким id, число полюсов и передаточное число — из блока ``<ros2_control>``
``src/rob_box_description/urdf/rob_box_ros2_control.xacro`` (его читает драйвер), радиус колеса — из
``docker/main/config/controllers/controller_manager.yaml``. Скорость колеса, м/с:
eRPM / (полюса / 2) / 60 / gear_ratio · 2π · радиус.

Таблица ступеней: отсчёты статуса 1 делятся по последней команде duty этого VESC (с точностью 0,001), первые
``--settle`` секунд после смены команды отбрасываются (разгон). Для каждой ступени и колеса — средняя скорость,
средний ток мотора, пик модуля тока, средний ток от батареи. Ток мотора VESC шлёт «по направлению вращения»:
на ходу назад он тоже положителен, поэтому среднее — это нагрузка, а не шум около нуля (на записи 21.12 15:06Z
колёса в воздухе: 0,1–0,2 А у трёх и 0,8–1,3 А у тугого заднего левого в обе стороны). Matplotlib нужен только
для ``--png``.
"""

from __future__ import annotations

import argparse
import csv
import datetime
import gzip
import math
import pathlib
import re
import struct
import sys
from dataclasses import dataclass, field

REPO = pathlib.Path(__file__).resolve().parents[2]
XACRO = REPO / "src/rob_box_description/urdf/rob_box_ros2_control.xacro"
CONTROLLERS = REPO / "docker/main/config/controllers/controller_manager.yaml"

SET_DUTY = 0
STATUS_1 = 9
STATUS_4 = 16
STATUS_5 = 27

LOG_LINE = re.compile(r"^\((?P<stamp>\d+\.\d+)\)\s+\S+\s+(?P<ident>[0-9A-Fa-f]+)#(?P<data>[0-9A-Fa-f]*)\s*$")
JOINT_BLOCK = re.compile(r'<joint name="(?P<name>[^"]+)">(?P<body>.*?)</joint>', re.DOTALL)
PARAM = re.compile(r'<param name="(?P<name>[^"]+)">(?P<value>[^<]+)</param>')
WHEEL_RADIUS = re.compile(r"^\s*wheel_radius:\s*(?P<value>[0-9.]+)", re.MULTILINE)


@dataclass(frozen=True)
class Wheel:
    """Колесо, как его видит драйвер: имя сустава, id VESC, полюса мотора."""

    joint: str
    can_id: int
    poles: int


@dataclass(frozen=True)
class Drive:
    """Параметры пересчёта eRPM в скорость колеса."""

    wheels: tuple
    gear_ratio: float
    wheel_radius: float

    def speed(self, wheel: Wheel, erpm: float) -> float:
        wheel_rps = erpm / (wheel.poles / 2.0) / 60.0 / self.gear_ratio
        return wheel_rps * 2.0 * math.pi * self.wheel_radius

    def by_can_id(self) -> dict:
        return {wheel.can_id: wheel for wheel in self.wheels}


@dataclass
class Series:
    """Отсчёты одного VESC по времени."""

    status1: list = field(default_factory=list)  # (t, erpm, current_a, duty)
    status4: list = field(default_factory=list)  # (t, temp_fet_c, temp_motor_c, current_in_a)
    status5: list = field(default_factory=list)  # (t, voltage_v)
    commands: list = field(default_factory=list)  # (t, duty)


def load_drive(xacro_path: pathlib.Path = XACRO, controllers_path: pathlib.Path = CONTROLLERS) -> Drive:
    """Колёса и передаточное число из xacro, радиус — из конфига контроллеров."""
    text = xacro_path.read_text(encoding="utf-8")
    hardware = text.split("<hardware>", 1)[1].split("</hardware>", 1)[0]
    hardware_params = {match["name"]: match["value"].strip() for match in PARAM.finditer(hardware)}
    wheels = []
    for block in JOINT_BLOCK.finditer(text):
        params = {match["name"]: match["value"].strip() for match in PARAM.finditer(block["body"])}
        if "can_id" in params:
            wheels.append(Wheel(block["name"], int(params["can_id"]), int(params["poles"])))
    radius_match = WHEEL_RADIUS.search(controllers_path.read_text(encoding="utf-8"))
    if not wheels or radius_match is None:
        raise ValueError("в xacro нет колёс с can_id или в конфиге контроллеров нет wheel_radius")
    return Drive(tuple(wheels), float(hardware_params["gear_ratio"]), float(radius_match["value"]))


def parse_line(line: str):
    """Строка candump -l -> (время, id VESC, пакет, байты) или None."""
    match = LOG_LINE.match(line.strip())
    if match is None or len(match["data"]) % 2:
        return None
    ident = int(match["ident"], 16)
    return float(match["stamp"]), ident & 0xFF, (ident >> 8) & 0xFF, bytes.fromhex(match["data"])


def decode(packet: int, data: bytes):
    """Байты кадра -> числа по пакету; None для пакетов, которые здесь не нужны, и коротких кадров."""
    if packet == STATUS_1 and len(data) >= 8:
        erpm, current, duty = struct.unpack(">ihh", data[:8])
        return erpm, current / 10.0, duty / 1000.0
    if packet == STATUS_4 and len(data) >= 6:
        temp_fet, temp_motor, current_in = struct.unpack(">hhh", data[:6])
        return temp_fet / 10.0, temp_motor / 10.0, current_in / 10.0
    if packet == STATUS_5 and len(data) >= 6:
        _, voltage = struct.unpack(">ih", data[:6])
        return (voltage / 10.0,)
    if packet == SET_DUTY and len(data) >= 4:
        return (struct.unpack(">i", data[:4])[0] / 100000.0,)
    return None


def open_log(path: pathlib.Path):
    if path.suffix == ".gz":
        return gzip.open(path, "rt", encoding="utf-8", errors="replace")
    return open(path, encoding="utf-8", errors="replace")


def read_log(lines, can_ids, start: float = 0.0, end: float = math.inf) -> dict:
    """Отсчёты по id VESC из строк журнала; кадры чужих id и вне окна [start, end] пропускаются."""
    series = {can_id: Series() for can_id in can_ids}
    targets = {STATUS_1: "status1", STATUS_4: "status4", STATUS_5: "status5", SET_DUTY: "commands"}
    for line in lines:
        parsed = parse_line(line)
        if parsed is None:
            continue
        stamp, can_id, packet, data = parsed
        if can_id not in series or packet not in targets or not start <= stamp <= end:
            continue
        values = decode(packet, data)
        if values is not None:
            getattr(series[can_id], targets[packet]).append((stamp, *values))
    return series


def step_table(series: dict, drive: Drive, settle: float = 0.5) -> list:
    """Строки таблицы ступеней: по команде duty и колесу — средние после разгона."""
    rows = []
    for can_id, data in series.items():
        wheel = drive.by_can_id()[can_id]
        for duty, samples, current_in in _steps(data, settle):
            if not samples:
                continue
            currents = [sample[2] for sample in samples]
            rows.append(
                {
                    "command_duty": duty,
                    "joint": wheel.joint,
                    "can_id": can_id,
                    "samples": len(samples),
                    "speed_mps": sum(drive.speed(wheel, sample[1]) for sample in samples) / len(samples),
                    "current_a": sum(currents) / len(currents),
                    "current_peak_a": max(abs(current) for current in currents),
                    "current_in_a": sum(current_in) / len(current_in) if current_in else float("nan"),
                }
            )
    rows.sort(key=lambda row: (row["command_duty"], row["can_id"]))
    return rows


def _steps(data: Series, settle: float):
    """(duty, отсчёты статуса 1, токи от батареи) для каждой ступени команды этого VESC."""
    if not data.commands:
        return []
    changes = []
    for stamp, duty in data.commands:
        rounded = round(duty, 3)
        if not changes or changes[-1][1] != rounded:
            changes.append((stamp, rounded))
    groups = {}
    for index, (begin, duty) in enumerate(changes):
        finish = changes[index + 1][0] if index + 1 < len(changes) else math.inf
        samples, current_in = groups.setdefault(duty, ([], []))
        samples.extend(sample for sample in data.status1 if begin + settle <= sample[0] < finish)
        current_in.extend(sample[3] for sample in data.status4 if begin + settle <= sample[0] < finish)
    return [(duty, samples, current_in) for duty, (samples, current_in) in sorted(groups.items())]


def write_csv(rows: list, path: pathlib.Path) -> None:
    columns = ["command_duty", "joint", "can_id", "samples", "speed_mps", "current_a", "current_peak_a", "current_in_a"]
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=columns)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: _cell(key, value) for key, value in row.items()})


def _cell(key: str, value):
    """Ячейка CSV: duty — до 0,001, как группировка; nan (нет статуса 4) — пусто."""
    if not isinstance(value, float):
        return value
    if math.isnan(value):
        return ""
    return f"{value:.3f}" if key == "command_duty" else f"{value:.4f}"


def format_table(rows: list) -> str:
    lines = ["duty   колесо                     id  отсч  скорость м/с  ток А  пик А  от бат. А"]
    for row in rows:
        lines.append(
            f"{row['command_duty']:+.3f} {row['joint']:<25} {row['can_id']:>3} {row['samples']:>5}"
            f"  {row['speed_mps']:+11.3f}  {row['current_a']:5.2f}  {row['current_peak_a']:5.1f}"
            f"  {row['current_in_a']:8.2f}"
        )
    return "\n".join(lines)


def plot(series: dict, drive: Drive, path: pathlib.Path, title: str) -> None:
    """Четыре графика по времени: скорость колеса, ток мотора, duty (статус и команда), ток от батареи.

    Ось времени — от первого до последнего движения с запасом 2 с: в журнале обычно долгие простои.
    """
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    starts = [data.status1[0][0] for data in series.values() if data.status1]
    if not starts:
        raise ValueError("в журнале нет кадров статуса 1 для колёс из xacro")
    zero = min(starts)
    figure, axes = plt.subplots(4, 1, figsize=(12, 11), sharex=True)
    wheels = drive.by_can_id()
    for can_id, data in series.items():
        label = f"{wheels[can_id].joint} ({can_id})"
        times = [sample[0] - zero for sample in data.status1]
        line = axes[0].plot(times, [drive.speed(wheels[can_id], sample[1]) for sample in data.status1], label=label)[0]
        axes[1].plot(times, [sample[2] for sample in data.status1], color=line.get_color(), linewidth=0.8)
        axes[2].plot(times, [sample[3] for sample in data.status1], color=line.get_color(), linewidth=0.8)
        axes[2].step(
            [sample[0] - zero for sample in data.commands],
            [sample[1] for sample in data.commands],
            where="post",
            color=line.get_color(),
            linestyle=":",
            linewidth=1.0,
        )
        axes[3].plot(
            [sample[0] - zero for sample in data.status4],
            [sample[3] for sample in data.status4],
            color=line.get_color(),
            linewidth=0.8,
        )
    labels = [
        "скорость колеса, м/с (eRPM)",
        "ток мотора, А",
        "duty: статус — линия, команда — пунктир",
        "ток от батареи, А",
    ]
    for axis, label in zip(axes, labels):
        axis.set_ylabel(label, fontsize=9)
        axis.grid(True, alpha=0.3)
    axes[0].legend(fontsize=8, ncol=4, loc="upper left")
    active = _active_span(series)
    if active is not None:
        axes[-1].set_xlim(active[0] - zero - 2.0, active[1] - zero + 2.0)
    started = datetime.datetime.fromtimestamp(zero, datetime.timezone.utc).strftime("%Y-%m-%d %H:%M:%SZ")
    axes[-1].set_xlabel(f"с от {started}")
    figure.suptitle(title, fontsize=11)
    figure.tight_layout()
    figure.savefig(path, dpi=120)
    plt.close(figure)


def _active_span(series: dict):
    """Первый и последний момент, когда колесо крутилось или была ненулевая команда; None — не было."""
    moments = [sample[0] for data in series.values() for sample in data.status1 if sample[1] != 0]
    moments += [sample[0] for data in series.values() for sample in data.commands if sample[1] != 0]
    return (min(moments), max(moments)) if moments else None


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("log", type=pathlib.Path, help="журнал candump -l (можно .gz)")
    parser.add_argument("--png", type=pathlib.Path, help="куда сохранить графики")
    parser.add_argument("--csv", type=pathlib.Path, help="куда сохранить таблицу ступеней")
    parser.add_argument("--start", type=float, default=0.0, help="начало окна, unix-время")
    parser.add_argument("--end", type=float, default=math.inf, help="конец окна, unix-время")
    parser.add_argument("--settle", type=float, default=0.5, help="сколько секунд после смены команды не считать")
    parser.add_argument("--title", default="", help="подпись графика")
    return parser.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(sys.argv[1:] if argv is None else argv)
    drive = load_drive()
    with open_log(args.log) as handle:
        series = read_log(handle, [wheel.can_id for wheel in drive.wheels], args.start, args.end)
    rows = step_table(series, drive, args.settle)
    print(format_table(rows))
    if args.csv:
        write_csv(rows, args.csv)
    if args.png:
        plot(series, drive, args.png, args.title or args.log.name)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
