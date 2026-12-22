#!/usr/bin/env python3
"""Напряжение батареи с шины CAN: запись, которая переживает обрыв питания, и разбор разряда (#5396, номер 1).

Опыт «снять провод зарядки» кончается тем, что робот гаснет. ``candump > файл`` теряет последние секунды (строки ещё
в памяти), а запись 21.12 в ``/tmp`` пропала целиком. Здесь файл сбрасывается на диск каждые ``--sync`` секунд, и раз
в ``--period`` пишется последний кадр статуса 5 (напряжение питания) каждого VESC, а не только самого частого.

Запись — на хосте Main Pi, без python-can. Шину только слушает, ``ros2-control`` останавливать не нужно::

    nohup setsid python3 vesc_battery_log.py record battery.log > /dev/null 2>&1 < /dev/null &

Разбор: когда сняли провод, сколько робот прожил и как падало напряжение::

    python scripts/diagnostics/vesc_battery_log.py report battery.log

Строки — как у ``candump -L``, их же читает ``vesc_can_plot.py``. Датчики VESC расходятся между собой на 0,1–0,4 В,
поэтому в разборе у каждого вычтен его сдвиг, а время считается по средней кривой.
"""

from __future__ import annotations

import argparse
import datetime
import gzip
import os
import re
import signal
import socket
import statistics
import struct
import sys
import time
from pathlib import Path

CAN_FRAME = struct.Struct("=IB3x8s")
CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_EFF_MASK = 0x1FFFFFFF
STATUS_5 = 27
VESC_IDS = (49, 94, 81, 124)

LOG_LINE = re.compile(r"^\((\d+\.\d+)\)\s+\S+\s+([0-9A-Fa-f]{8})#([0-9A-Fa-f]{12,16})\s*$")


def open_socket(interface: str) -> socket.socket:
    """Сокет, которому ядро отдаёт только статус 5 любых VESC.

    В маске нет бита ошибок (0x20000000): с ним ядро считает фильтр фильтром кадров ошибок, и данных не будет.
    """
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    rule = struct.pack("=II", CAN_EFF_FLAG | (STATUS_5 << 8), CAN_EFF_FLAG | CAN_RTR_FLAG | (CAN_EFF_MASK & ~0xFF))
    sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, rule)
    sock.bind((interface,))
    return sock


def frame_line(raw: bytes, stamp: float, interface: str, ids) -> tuple | None:
    """Кадр SocketCAN -> (id VESC, строка candump -L); None — не статус 5 или чужой VESC."""
    ident, length, data = CAN_FRAME.unpack(raw)
    ident &= CAN_EFF_MASK
    if ident >> 8 != STATUS_5 or ident & 0xFF not in ids or length < 6:
        return None
    return ident & 0xFF, f"({stamp:.6f}) {interface} {ident:08X}#{data[:length].hex().upper()}"


def record(connect, handle, interface: str, ids, period: float, sync: float, seconds: float) -> int:
    """Пишет в ``handle`` по строке на VESC за период, пока не выйдет время; возвращает число строк.

    ``connect`` открывает шину заново: интерфейс CAN может упасть и подняться, запись это переживает.
    """
    started = time.monotonic()
    next_write, next_sync = started + period, started + sync
    latest: dict = {}
    written = 0
    sock = None
    try:
        while time.monotonic() - started < seconds:
            try:
                if sock is None:
                    sock = connect()
                sock.settimeout(max(0.01, next_write - time.monotonic()))
                entry = frame_line(sock.recv(CAN_FRAME.size), time.time(), interface, ids)
                if entry is not None:
                    latest[entry[0]] = entry[1]
            except socket.timeout:
                pass
            except OSError as error:
                print(f"шина {interface}: {error}; открываю заново через секунду", file=sys.stderr, flush=True)
                if sock is not None:
                    sock.close()
                    sock = None
                time.sleep(1.0)
            now = time.monotonic()
            if now >= next_write:
                handle.writelines(line + "\n" for line in latest.values())
                written += len(latest)
                latest = {}
                next_write = now + period
            if now >= next_sync:
                _to_disk(handle)
                next_sync = now + sync
    finally:
        _to_disk(handle)
        if sock is not None:
            sock.close()
    return written


def _to_disk(handle) -> None:
    handle.flush()
    os.fsync(handle.fileno())


def read_voltages(lines) -> dict:
    """Строки журнала -> {id VESC: [(время, вольты)]}; чужие пакеты и мусор (обрыв строки) пропускаются."""
    series: dict = {}
    for line in lines:
        match = LOG_LINE.match(line)
        if match is None:
            continue
        ident = int(match[2], 16)
        if ident >> 8 == STATUS_5:
            volts = struct.unpack_from(">h", bytes.fromhex(match[3]), 4)[0] / 10.0
            series.setdefault(ident & 0xFF, []).append((float(match[1]), volts))
    return series


def average_curve(series: dict, bin_seconds: float = 10.0) -> list:
    """Средняя кривая [(время, вольты)] по корзинам: у каждого VESC вычтен сдвиг его датчика от остальных."""
    bins: dict = {}
    for can_id, samples in series.items():
        for stamp, volts in samples:
            bins.setdefault(int(stamp // bin_seconds), {}).setdefault(can_id, []).append(volts)
    means = {index: {can_id: statistics.fmean(v) for can_id, v in row.items()} for index, row in bins.items()}
    complete = [row for row in means.values() if len(row) == len(series)]
    offsets = {can_id: 0.0 for can_id in series}
    if complete:
        offsets = {
            can_id: statistics.fmean(row[can_id] - statistics.fmean(row.values()) for row in complete)
            for can_id in series
        }
    return [
        ((index + 0.5) * bin_seconds, statistics.fmean(volts - offsets[can_id] for can_id, volts in row.items()))
        for index, row in sorted(means.items())
    ]


def unplugged_at(series: dict, drop: float) -> float | None:
    """Когда сняли провод: с этого момента напряжение до конца записи ниже полки зарядки больше чем на ``drop``.

    Полка — самая высокая минута записи. Просадка от хода колёс сюда не попадает: после неё напряжение возвращается.
    None — в конце записи напряжение у полки: провод не снимали или уже вставили обратно.
    """
    plateau = max(volts for _, volts in average_curve(series, 60.0))
    moment = None
    for stamp, volts in reversed(average_curve(series)):
        if volts >= plateau - drop:
            break
        moment = stamp
    return moment


def format_report(series: dict, drop: float, step_minutes: float, unplugged: float | None = None) -> str:
    """Отчёт словами: границы записи, момент снятия провода, время на батарее, напряжение по шагам."""
    curve = average_curve(series)
    if not curve:
        return "в журнале нет напряжения (статус 5 VESC)"
    begin = min(samples[0][0] for samples in series.values())
    end = max(samples[-1][0] for samples in series.values())
    lines = [f"запись: {_utc(begin)} — {_utc(end)}, VESC {', '.join(str(i) for i in sorted(series))}"]
    moment = unplugged if unplugged is not None else unplugged_at(series, drop)
    if moment is None:
        lines.append(f"в конце записи напряжение у полки зарядки, {curve[-1][1]:.1f} В: провод не снят")
        return "\n".join(lines)
    lines.append(f"провод снят: {_utc(moment)}")
    lines.append(f"последний замер: {_utc(end)}, {curve[-1][1]:.1f} В — на батарее {(end - moment) / 60:.0f} мин")
    lines.append("мин без провода  вольт")
    mark = moment
    while mark <= end:
        window = [volts for stamp, volts in curve if mark <= stamp < mark + 60]
        if window:
            lines.append(f"{(mark - moment) / 60:15.0f}  {statistics.fmean(window):5.2f}")
        mark += step_minutes * 60
    return "\n".join(lines)


def _utc(stamp: float) -> str:
    return datetime.datetime.fromtimestamp(stamp, datetime.timezone.utc).strftime("%Y-%m-%d %H:%M:%SZ")


def _moment(text: str) -> float:
    return datetime.datetime.fromisoformat(text.replace("Z", "+00:00")).timestamp()


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    commands = parser.add_subparsers(dest="command", required=True)
    rec = commands.add_parser("record", help="писать напряжение с шины (на Main Pi)")
    rec.add_argument("log", type=Path, help="файл журнала; существующий дописывается")
    rec.add_argument("--interface", default="can0")
    rec.add_argument("--ids", type=int, nargs="+", default=list(VESC_IDS), help="id VESC колёс")
    rec.add_argument("--period", type=float, default=1.0, help="секунд между строками одного VESC")
    rec.add_argument("--sync", type=float, default=2.0, help="секунд между сбросами на диск")
    rec.add_argument("--hours", type=float, default=48.0, help="когда закончить запись")
    rep = commands.add_parser("report", help="время на батарее и кривая разряда")
    rep.add_argument("log", type=Path, help="журнал record или candump -L (можно .gz)")
    rep.add_argument("--unplugged", type=_moment, help="когда сняли провод, ISO с Z; по умолчанию — по кривой")
    rep.add_argument("--drop", type=float, default=0.15, help="на сколько вольт ниже полки — уже без провода")
    rep.add_argument("--step", type=float, default=5.0, help="шаг таблицы, минут")
    return parser.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(sys.argv[1:] if argv is None else argv)
    if args.command == "record":
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))  # kill — тоже через finally, с fsync
        with open(args.log, "a", encoding="utf-8") as handle:
            record(
                lambda: open_socket(args.interface),
                handle,
                args.interface,
                frozenset(args.ids),
                args.period,
                args.sync,
                args.hours * 3600,
            )
        return 0
    opener = gzip.open if args.log.suffix == ".gz" else open
    with opener(args.log, "rt", encoding="utf-8", errors="replace") as handle:
        series = read_voltages(handle)
    print(format_report(series, args.drop, args.step, args.unplugged))
    return 0 if series else 1


if __name__ == "__main__":
    raise SystemExit(main())
