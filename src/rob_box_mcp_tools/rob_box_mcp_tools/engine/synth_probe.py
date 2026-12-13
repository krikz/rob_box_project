"""Проба синтов в scsynth пачками (#5636): каких SynthDef из списка на сервере нет.

Проба по одному синту ждала ответа до 0,4 с, а живой синт не отвечает вовсе, поэтому таймаут платился за каждый:
56 критичных синтов занимали около 22 с из 35 с подъёма музыки. Пачка шлёт ``/s_new`` разом и ждёт ответов один раз.

Ответ привязан к синту по имени из текста отказа («SynthDef X not found»), а не по порядку. Синт, который отыграл
раньше ``/n_free``, отвечает своим отказом («Node N not found» — в журнале supercollider 13.12 такой шёл на каждом
запуске за ``pianovel``); при привязке по порядку этот ответ сдвигал окно на один синт, и отказ соседа достался бы
не тому.
"""

from __future__ import annotations

import re
import socket
import time
from typing import Callable, Dict, Iterable, List, Sequence, Set, Tuple

#: Сколько пробных нод создаётся разом. Пачка мала: десятки нод сразу на Raspberry Pi — лишний риск для scsynth.
PROBE_BATCH = 8
#: Тишина, после которой пачка считается отвеченной (столько же раньше ждал ответа один синт).
PROBE_QUIET_SECONDS = 0.4
#: Потолок ожидания одной пачки, если ответы идут без тишины.
PROBE_BATCH_TIMEOUT_SECONDS = 1.5
#: Первый id пробных нод: ниже 1000 — мастер-шина, с 1001 раздаёт Renardo.
PROBE_FIRST_NODE = 9000

_MISSING = re.compile(rb"SynthDef (\S+) not found")


def missing_synth_name(data: bytes) -> str:
    """Имя синта из ответа «SynthDef X not found» или ``""``.

    «Command not found» (адрес ``/s_new`` не выровнен, live 13.08) и «Node N not found» (нода отыграла сама до
    ``/n_free``) — не о пропавшем синте.
    """
    match = _MISSING.search(data)
    return match.group(1).decode("utf-8", "replace") if match else ""


def _collect(sock: socket.socket, known: Dict[str, int], absent: Set[str], batch: Sequence[str]) -> None:
    """Ответы на пачку: до тишины, до потолка пачки или пока не отказали все её синты.

    Отказ засчитывается любому уже отправленному синту (``known``), не только из этой пачки: опоздавший ответ на
    прошлую пачку не теряется.
    """
    deadline = time.monotonic() + PROBE_BATCH_TIMEOUT_SECONDS
    sock.settimeout(PROBE_QUIET_SECONDS)
    while time.monotonic() < deadline and not set(batch) <= absent:
        try:
            data, _ = sock.recvfrom(512)
        except OSError:  # таймаут - тишина, остальные ноды созданы; прочее - сокет отказал, ждать нечего
            return
        name = missing_synth_name(data)
        if name in known:
            absent.add(name)


def probe_missing(names: Iterable[str], address: Tuple[str, int], message: Callable[..., bytes]) -> List[str]:
    """Синты из ``names``, которых нет в scsynth, в порядке ``names``.

    Пробная нода — ``/s_new`` с ``amp 0`` и ``/n_free`` после ответов пачки. Тег ``,siiisf``: имя контрола ``amp``
    едет строкой (#1444, свист пробных нод). ``message`` — сборщик OSC-пакета (``renardo_runtime.osc_message``).
    Синт, которому не удалось отправить пробу, пропавшим не считается.
    """
    names = list(names)
    node_of: Dict[str, int] = {}
    absent: Set[str] = set()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        for start in range(0, len(names), PROBE_BATCH):
            batch = []
            for offset, name in enumerate(names[start:start + PROBE_BATCH]):
                node_id = PROBE_FIRST_NODE + start + offset
                try:
                    sock.sendto(message("/s_new", name, node_id, 0, 1, "amp", 0.0), address)
                except OSError:
                    continue
                node_of[name] = node_id
                batch.append(name)
            if not batch:
                continue
            _collect(sock, node_of, absent, batch)
            for name in batch:
                if name in absent:
                    continue  # ноды нет: освобождать нечего
                try:
                    sock.sendto(message("/n_free", node_of[name]), address)
                except OSError:
                    pass
    return [name for name in names if name in absent]


__all__ = ["PROBE_BATCH", "PROBE_BATCH_TIMEOUT_SECONDS", "PROBE_FIRST_NODE", "PROBE_QUIET_SECONDS",
           "missing_synth_name", "probe_missing"]
