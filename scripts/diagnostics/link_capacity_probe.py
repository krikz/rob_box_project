#!/usr/bin/env python3
"""Потолок TCP-пути между двумя машинами: сколько проходит под полной нагрузкой (#5711).

Один конец шлёт заданное число секунд, другой считает принятое по секундам. Стандартная библиотека, обычный
пользователь, ничего не ставит и не меняет.

    приёмник:    python3 scripts/diagnostics/link_capacity_probe.py sink 55001
    передатчик:  python3 scripts/diagnostics/link_capacity_probe.py send <адрес приёмника> 55001 --seconds 12

Обратное направление, когда соединение можно открыть только с одной стороны (плата робота стоит за роутером
робота): соединение открывает она, а данные идут к ней.

    отдающий:    python3 scripts/diagnostics/link_capacity_probe.py source 55002 --seconds 8
    забирающий:  python3 scripts/diagnostics/link_capacity_probe.py fetch <адрес отдающего> 55002

Ровная подача: `--pace-mbit N` у `send` и `source` — сокет шлёт не быстрее N Мбит/с (`SO_MAX_PACING_RATE`, root не
нужен). Так отличают потери от всплесков (пачка пакетов приходит в узкое место разом) от потерь самого пути:
13.12.2026 поток, ограниченный 18 Мбит/с, повторял 0,56 % сегментов, а поток без ограничения на той же скорости —
2,35 %. Скорость при ровной подаче читайте у приёмника: отправитель считает отданное в сокет, а часть этого ещё
стоит в буфере.

    python3 scripts/diagnostics/link_capacity_probe.py send <адрес приёмника> 55001 --seconds 10 --pace-mbit 18

На плате робота файл не нужен, скрипт идёт из stdin:

    ssh <плата> 'python3 - send <адрес katana> 55001 --seconds 12' < scripts/diagnostics/link_capacity_probe.py

Нагрузка настоящая: на время пробы путь занят целиком, чужие потоки на нём проседают. Запускайте по заявке, когда
путь никому не нужен. 13.12.2026 встречная проба на 8 с опустила поток шлюза площадки с 17 до 5 Мбит/с.

Что читать в выводе. Приёмник печатает принятое по секундам и среднее: это и есть потолок, если отправитель не
был занят другим. Отправитель перед концом печатает строку `ss -tin` своего сокета: `cwnd` (окно), `retrans:0/N`
(N повторённых сегментов), `data_segs_out`, `rtt`. Доля повторов N / data_segs_out в процентах показывает, теряет ли
путь пакеты под нагрузкой.

Замеры 13.12.2026, Main Pi -> katana через роутер робота (Cudy WR1200E, Wi-Fi 2,4 ГГц, 20 МГц). С робота
36 Мбит/с вместе с потоком шлюза (проба 20,0 + шлюз 16,4), повторов 1,5-2,4 %; обратно тем же радио 66 Мбит/с,
повторов 0,15 %. Сигнал и скорость эфира были высшие. Узким местом оказались всплески: Main Pi отдавала окно TCP
пачкой, роутер ронял её хвост. С ровной отправкой на плате (`tc qdisc replace dev eth0 root fq`) тот же линк дал
56 Мбит/с (проба 39 + шлюз 17), повторов 0,2-0,4 %.
"""

from __future__ import annotations

import argparse
import socket
import subprocess
import sys
import time
from dataclasses import dataclass, field

BLOCK = b"\x5a" * 65536
#: Приёмник закрывает соединение, если данных нет столько секунд: отправитель пропал, ждать нечего.
RECEIVE_IDLE_SECONDS = 15.0
#: Номер опции сокета в Linux (asm-generic/socket.h). В модуле socket она есть не во всех сборках Python.
SO_MAX_PACING_RATE = getattr(socket, "SO_MAX_PACING_RATE", 47)


def megabits(byte_count: int, seconds: float) -> float:
    """Байты за секунды -> Мбит/с. Нулевое время даёт 0, а не деление на ноль."""
    return byte_count * 8 / seconds / 1e6 if seconds > 0 else 0.0


def utc_text(epoch: float) -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(epoch))


@dataclass
class Received:
    """Что принял один конец: всего, за какое время и по секундам от первого байта."""

    peer: str
    started_at: float
    total: int = 0
    elapsed: float = 0.0
    per_second: dict[int, int] = field(default_factory=dict)
    timed_out: bool = False

    def average(self) -> float:
        return megabits(self.total, self.elapsed)

    def lines(self, role: str) -> list[str]:
        out = []
        if self.timed_out:
            out.append(f"{role}: {RECEIVE_IDLE_SECONDS:.0f} с без данных, соединение закрыто")
        out.append(
            f"{role}: другая сторона {self.peer}, начало {utc_text(self.started_at)}, "
            f"принято {self.total} байт за {self.elapsed:.2f} с"
        )
        for second in range(0, max(self.per_second, default=-1) + 1):
            out.append(f"{role}: секунда {second:2d}: {megabits(self.per_second.get(second, 0), 1.0):7.2f} Мбит/с")
        out.append(f"{role}: среднее {self.average():.2f} Мбит/с")
        return out


@dataclass
class Sent:
    """Что отдал один конец в сокет и что сказал `ss` о сокете незадолго до конца."""

    started_at: float
    total: int
    elapsed: float
    seconds: float
    socket_state: str

    def average(self) -> float:
        return megabits(self.total, self.elapsed)

    def lines(self, role: str) -> list[str]:
        return [
            f"{role}: начало {utc_text(self.started_at)}, отдано в сокет {self.total} байт за {self.elapsed:.2f} с "
            f"= {self.average():.2f} Мбит/с",
            f"{role}: сокет на {self.seconds * 0.8:.0f}-й секунде: {self.socket_state}",
        ]


def listen(port: int) -> socket.socket:
    """Слушающий сокет на всех адресах. Порт 0 — любой свободный (так делают тесты)."""
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("0.0.0.0", port))
    server.listen(1)
    return server


def accept_one(server: socket.socket, wait_seconds: float) -> tuple[socket.socket, str] | None:
    """Одно соединение или None, если за wait_seconds никто не пришёл. Слушающий сокет закрывается всегда."""
    server.settimeout(wait_seconds)
    try:
        connection, peer = server.accept()
    except socket.timeout:
        return None
    finally:
        server.close()
    return connection, peer[0]


def receive(connection: socket.socket, peer: str) -> Received:
    """Читать до закрытия соединения другой стороной. Время идёт от входа в функцию до последнего байта."""
    connection.settimeout(RECEIVE_IDLE_SECONDS)
    result = Received(peer=peer, started_at=time.time())
    started = time.monotonic()
    last_data = started
    try:
        while True:
            chunk = connection.recv(262144)
            if not chunk:
                break
            last_data = time.monotonic()
            result.total += len(chunk)
            second = int(last_data - started)
            result.per_second[second] = result.per_second.get(second, 0) + len(chunk)
    except socket.timeout:
        result.timed_out = True
    finally:
        connection.close()
    result.elapsed = last_data - started
    return result


def socket_state(socket_filter: str) -> str:
    """Строка `ss -tin` для сокета пробы: окно, rtt, повторы. Нет `ss` — так и сказать, пробу это не срывает."""
    try:
        completed = subprocess.run(["ss", "-tin", socket_filter], capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired) as error:
        return f"ss недоступен: {error}"
    lines = [line.strip() for line in completed.stdout.splitlines() if line.strip()]
    return " | ".join(lines[1:]) if len(lines) > 1 else "ss: сокет не найден"


def pace(connection: socket.socket, megabits_per_second: float) -> None:
    """Ограничить скорость отправки сокета: ядро само расставляет пакеты во времени. Ноль — без ограничения."""
    if megabits_per_second > 0:
        connection.setsockopt(socket.SOL_SOCKET, SO_MAX_PACING_RATE, int(megabits_per_second * 1e6 / 8))


def send_for(connection: socket.socket, seconds: float, socket_filter: str, pace_mbit: float = 0.0) -> Sent:
    """Слать блоки заданное число секунд. Состояние сокета снимается один раз, на 80 % срока."""
    connection.settimeout(20.0)
    pace(connection, pace_mbit)
    started_at = time.time()
    started = time.monotonic()
    deadline = started + seconds
    total = 0
    state = ""
    try:
        while True:
            now = time.monotonic()
            if now >= deadline:
                break
            total += connection.send(BLOCK)
            if not state and now - started >= seconds * 0.8:
                state = socket_state(socket_filter)
        elapsed = time.monotonic() - started
        connection.shutdown(socket.SHUT_WR)
    finally:
        connection.close()
    return Sent(started_at=started_at, total=total, elapsed=elapsed, seconds=seconds, socket_state=state)


def emit(lines: list[str]) -> None:
    for line in lines:
        print(line, flush=True)


def run_sink(port: int, wait_seconds: float) -> int:
    print(f"sink: жду соединение на порту {port} до {wait_seconds:g} с", flush=True)
    accepted = accept_one(listen(port), wait_seconds)
    if accepted is None:
        print("sink: соединения не было", flush=True)
        return 1
    emit(receive(*accepted).lines("sink"))
    return 0


def run_send(address: str, port: int, seconds: float, pace_mbit: float = 0.0) -> int:
    connection = socket.create_connection((address, port), timeout=10.0)
    if pace_mbit > 0:
        print(f"send: ровная подача, не быстрее {pace_mbit:g} Мбит/с", flush=True)
    emit(send_for(connection, seconds, f"dport = :{port}", pace_mbit).lines("send"))
    return 0


def run_source(port: int, wait_seconds: float, seconds: float, pace_mbit: float = 0.0) -> int:
    print(f"source: жду соединение на порту {port} до {wait_seconds:g} с", flush=True)
    accepted = accept_one(listen(port), wait_seconds)
    if accepted is None:
        print("source: соединения не было", flush=True)
        return 1
    if pace_mbit > 0:
        print(f"source: ровная подача, не быстрее {pace_mbit:g} Мбит/с", flush=True)
    emit(send_for(accepted[0], seconds, f"sport = :{port}", pace_mbit).lines("source"))
    return 0


def run_fetch(address: str, port: int) -> int:
    connection = socket.create_connection((address, port), timeout=10.0)
    emit(receive(connection, address).lines("fetch"))
    return 0


def parse(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Потолок TCP-пути между двумя машинами (#5711).")
    modes = parser.add_subparsers(dest="mode", required=True)
    sink = modes.add_parser("sink", help="принять одно соединение и посчитать принятое")
    sink.add_argument("port", type=int)
    sink.add_argument("--wait", type=float, default=60.0, help="сколько секунд ждать соединение")
    send = modes.add_parser("send", help="слать на приёмник заданное число секунд")
    send.add_argument("address")
    send.add_argument("port", type=int)
    send.add_argument("--seconds", type=float, default=10.0)
    send.add_argument("--pace-mbit", type=float, default=0.0, help="слать не быстрее, Мбит/с; 0 — без ограничения")
    source = modes.add_parser("source", help="принять одно соединение и слать в него")
    source.add_argument("port", type=int)
    source.add_argument("--wait", type=float, default=60.0, help="сколько секунд ждать соединение")
    source.add_argument("--seconds", type=float, default=10.0)
    source.add_argument("--pace-mbit", type=float, default=0.0, help="слать не быстрее, Мбит/с; 0 — без ограничения")
    fetch = modes.add_parser("fetch", help="открыть соединение и посчитать принятое")
    fetch.add_argument("address")
    fetch.add_argument("port", type=int)
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    arguments = parse(argv)
    if arguments.mode == "sink":
        return run_sink(arguments.port, arguments.wait)
    if arguments.mode == "send":
        return run_send(arguments.address, arguments.port, arguments.seconds, arguments.pace_mbit)
    if arguments.mode == "source":
        return run_source(arguments.port, arguments.wait, arguments.seconds, arguments.pace_mbit)
    return run_fetch(arguments.address, arguments.port)


if __name__ == "__main__":
    sys.exit(main())
