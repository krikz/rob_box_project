#!/usr/bin/env python3
"""Эхо-запрос ICMP с меткой TOS: приходит ли ответ (issue #5411).

    icmp_tos_probe.py <адрес> <метка TOS> <срок, с>

Зачем. 11.12.2026 сеансы ssh с раннера на платы робота замирали сразу после входа. До машины раннера не доходили
пакеты с метками TOS 0x08 и 0x10, а sshd плат ставит эти метки после начала сеанса (IPQoS lowdelay throughput).
Порт при этом открыт, и баннер ssh приходит: проверка порта ничего не замечает. Эхо-ответ несёт ту же метку
TOS, что и запрос. Поэтому проба проверяет обратный путь с меткой и не требует входа на плату.

Коды возврата: 0 — ответ пришёл; 1 — ответа за срок нет; 2 — неверные параметры; 3 — проба невозможна
(нет прав на сокет ICMP или адрес не разобран).
"""

from __future__ import annotations

import os
import socket
import struct
import sys
import time

ECHO_REQUEST = 8
ECHO_REPLY = 0
#: Сколько запросов уходит за одну пробу и пауза между ними: один потерянный пакет не должен дать «ответа нет».
REQUESTS = 3
REQUEST_GAP_S = 0.2


def checksum(data: bytes) -> int:
    """Контрольная сумма Интернета (RFC 1071)."""
    if len(data) % 2:
        data += b"\x00"
    total = sum(struct.unpack(f"!{len(data) // 2}H", data))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return ~total & 0xFFFF


def echo_request(identifier: int, sequence: int, payload: bytes) -> bytes:
    header = struct.pack("!BBHHH", ECHO_REQUEST, 0, 0, identifier, sequence)
    return struct.pack("!BBHHH", ECHO_REQUEST, 0, checksum(header + payload), identifier, sequence) + payload


def is_reply(packet: bytes, with_ip_header: bool, token: bytes) -> bool:
    """Это эхо-ответ на наш запрос? Запрос узнаётся по метке в данных: номер сокета ICMP ядро меняет само."""
    if with_ip_header:
        if not packet:
            return False
        packet = packet[(packet[0] & 0x0F) * 4 :]
    return len(packet) >= 8 and packet[0] == ECHO_REPLY and packet[8 : 8 + len(token)] == token


def open_icmp_socket() -> tuple[socket.socket, bool] | None:
    """Сокет ICMP и признак «в принятом пакете есть заголовок IP». None — прав нет ни на один вид сокета."""
    for kind, with_ip_header in ((socket.SOCK_RAW, True), (socket.SOCK_DGRAM, False)):
        try:
            return socket.socket(socket.AF_INET, kind, socket.IPPROTO_ICMP), with_ip_header
        except PermissionError:
            continue
    return None


def probe(host: str, tos: int, timeout_s: float) -> int:
    try:
        address = socket.gethostbyname(host)
    except (OSError, UnicodeError):
        # UnicodeError: имя с пустой или слишком длинной частью не проходит кодирование IDNA.
        return 3
    opened = open_icmp_socket()
    if opened is None:
        return 3
    connection, with_ip_header = opened
    with connection:
        connection.setsockopt(socket.IPPROTO_IP, socket.IP_TOS, tos)
        token = os.urandom(12)
        identifier = os.getpid() & 0xFFFF
        deadline = time.monotonic() + timeout_s
        sent = 0
        next_send = time.monotonic()
        while time.monotonic() < deadline:
            if sent < REQUESTS and time.monotonic() >= next_send:
                try:
                    connection.sendto(echo_request(identifier, sent, token), (address, 0))
                except OSError:
                    return 1
                sent += 1
                next_send = time.monotonic() + REQUEST_GAP_S
            connection.settimeout(max(0.01, min(0.05, deadline - time.monotonic())))
            try:
                packet, sender = connection.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                return 1
            if sender[0] == address and is_reply(packet, with_ip_header, token):
                return 0
    return 1


def main(arguments: list[str] | None = None) -> int:
    arguments = sys.argv[1:] if arguments is None else arguments
    try:
        host, tos, timeout_s = arguments[0], int(arguments[1], 0), float(arguments[2])
        if len(arguments) != 3 or not 0 <= tos <= 255 or timeout_s <= 0:
            raise ValueError
    except (IndexError, ValueError):
        print(__doc__, file=sys.stderr)
        return 2
    return probe(host, tos, timeout_s)


if __name__ == "__main__":
    raise SystemExit(main())
