"""Уровни музыки по частотам — эквалайзер на лице робота (#3780).

Слово Шифу 26.12 о клипе: «мне понравился там эквалайзер», и он нужен на роботе. Столбики на лице качались по доле
такта и громкости речи, а саму музыку не слышали. Слышит её звуковой сервер: измеритель ``musiclevels``
(``custom_synthdefs/musiclevels.scd``) стоит в хвосте мастер-шины за ``masterfilter`` и держит на шинах управления
громкость восьми полос, от баса к верхам, — у живого сета, готовой записи, хора и битбокса одинаково.

:class:`LevelFeed`, пока играет музыка, спрашивает эти шины и отдаёт восемь чисел 0…255 в тему
:data:`MUSIC_LEVELS_TOPIC` (:func:`bars`: по децибелам). Музыка кончилась — один кадр нулей, измеритель снимается, и до
следующего ``started`` поток стоит: в тишине ни опроса, ни сообщений (#6604).

Чаще 15 раз в секунду сервер не отвечает: он разбирает команды раз в звуковой блок (64 мс), поэтому своей паузы у ленты
почти нет. Измеритель сам ничего не играет; нет его на сервере — строка в журнале, музыка звучит, лицо живёт по доле.
"""

from __future__ import annotations

import logging
import math
import socket
import threading
import time
from typing import Any, Callable, List, Optional, Sequence, Tuple

from . import renardo_adapter
from .renardo_runtime import osc_message

_LOG = logging.getLogger(__name__)

#: ``std_msgs/UInt8MultiArray``: :data:`BANDS` чисел, слева направо от баса к верхам.
MUSIC_LEVELS_TOPIC = "/voice/music/levels"
#: Полосы, шина и имя синта — те же, что в ``musiclevels.scd`` (сверяет тест).
BANDS = 8
LEVELS_SYNTH = "musiclevels"
LEVELS_BUS = 4000
#: Узел — рядом с мастер-шиной (999) и ниже 1000: Renardo раздаёт номера с 1001 и только вверх.
LEVELS_NODE = 998
#: Шкала, о которой договорились с лицом: 0 — столько децибел и тише, 255 — столько и громче, между ними по прямой.
FLOOR_DB, TOP_DB = -54.0, -6.0
#: Не чаще, даже если сервер отвечает мгновенно (блок другого размера, тесты).
PERIOD_S = 0.06
REPLY_TIMEOUT_S = 0.3
#: Столько опросов подряд без ответа — сервера нет: лента ждёт следующего трека.
MISSES_MAX = 10
#: Стык треков и пауза между заказами: столько секунд тишины музыка ещё «играет».
TAIL_S = 2.0

Address = Tuple[str, int]


def bars(amplitudes: Sequence[float]) -> List[int]:
    """Амплитуды полос → 0…255 по децибелам (:data:`FLOOR_DB` … :data:`TOP_DB`). Порченое число — тишина."""
    out = []
    for value in amplitudes:
        level = 20.0 * math.log10(value) if math.isfinite(value) and value > 0 else FLOOR_DB
        out.append(round(255 * min(1.0, max(0.0, (level - FLOOR_DB) / (TOP_DB - FLOOR_DB)))))
    return out


def levels_in(data: bytes) -> Optional[List[float]]:
    """Амплитуды полос из ответа ``/c_setn <шина> <сколько> …``; чужой или битый пакет — ``None``."""
    address, rest = renardo_adapter.split_osc_address(data)
    if address != "/c_setn":
        return None
    args = renardo_adapter.decode_osc_args(rest)
    return [float(value) for value in args[2:]] if args[:2] == [LEVELS_BUS, BANDS] and len(args) == BANDS + 2 else None


def _start_thread(fn: Callable[[], None]) -> None:
    threading.Thread(target=fn, name="rbx-music-levels", daemon=True).start()


class LevelFeed:
    """Лента уровней: :meth:`wake` на каждом событии плеера, дальше поток сам идёт, пока :attr:`playing` истинно.

    ``address`` — scsynth; ``publish`` — куда отдать :func:`bars`; ``playing`` — играет ли музыка
    (``PlayerOwner.is_playing``, ставит ``mcp_server``)."""

    def __init__(self, address: Address, publish: Callable[[List[int]], None], *,
                 playing: Callable[[], bool] = lambda: False, logger: Any = None,
                 spawn: Callable[[Callable[[], None]], None] = _start_thread) -> None:
        self.playing = playing
        self._address, self._publish, self._log, self._spawn = address, publish, logger or _LOG, spawn
        self._lock = threading.Lock()
        self._running = False
        self._first = True

    def wake(self) -> None:
        """Плеер что-то сделал (событие ``/voice/music/event``): музыка играет, а ленты нет — завести. Зовут из потока
        клока: здесь только проверка и старт потока."""
        with self._lock:
            if self._running or not self.playing():
                return
            self._running = True
        self._spawn(self._run)

    def _run(self) -> None:
        ended = False
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                ended = self._arm(sock) and self._follow(sock)
        except Exception as exc:  # noqa: BLE001 — столбики на лице не роняют музыку
            self._log.warning(f"⚠️ [levels] уровни музыки встали: {type(exc).__name__}: {exc}")
        finally:
            with self._lock:
                self._running = False
        if ended:
            self.wake()  # трек, который встал, пока лента прощалась с прежним

    def _follow(self, sock: socket.socket) -> bool:
        """Опрос, пока музыка играет и ещё :data:`TAIL_S`; в конце — нули и измеритель долой. ``False`` — сервер
        замолчал."""
        heard_at, misses = time.monotonic(), 0
        while misses < MISSES_MAX:
            asked_at = time.monotonic()
            if self.playing():
                heard_at = asked_at
            elif asked_at - heard_at > TAIL_S:
                break
            levels = self._ask(sock, "/c_getn", LEVELS_BUS, BANDS)
            misses = misses + 1 if levels is None else 0
            if levels is not None:
                self._publish(bars(levels))
            time.sleep(max(0.0, PERIOD_S - (time.monotonic() - asked_at)))
        self._publish([0] * BANDS)
        self._send(sock, "/n_free", LEVELS_NODE)
        return misses < MISSES_MAX

    def _arm(self, sock: socket.socket) -> bool:
        """Измеритель — в хвост мастер-шины. Первый раз после запуска прежний узел снимается: он мог остаться от прошлого
        процесса и стоять до ``masterfilter``."""
        if self._first:
            self._send(sock, "/n_free", LEVELS_NODE)
            self._first = False
        self._send(sock, "/s_new", LEVELS_SYNTH, LEVELS_NODE, 1, 0)
        deadline = time.monotonic() + REPLY_TIMEOUT_S
        while (left := deadline - time.monotonic()) > 0:
            detail = renardo_adapter.osc_fail_detail(self._receive(sock, left) or b"")
            if detail and "SynthDef" in detail:
                self._log.warning(f"⚠️ [levels] измерителя {LEVELS_SYNTH} нет на звуковом сервере — эквалайзер лица без "
                                  f"музыки: {detail}")
                return False
        return True

    def _send(self, sock: socket.socket, address: str, *args: Any) -> None:
        sock.sendto(osc_message(address, *args), self._address)

    def _ask(self, sock: socket.socket, address: str, *args: Any) -> Optional[List[float]]:
        """Запрос и его ответ; чужие пакеты (``/fail`` прошлой команды) — мимо. ``None`` — сервер промолчал."""
        self._send(sock, address, *args)
        deadline = time.monotonic() + REPLY_TIMEOUT_S
        while (left := deadline - time.monotonic()) > 0:
            levels = levels_in(self._receive(sock, left) or b"")
            if levels is not None:
                return levels
        return None

    @staticmethod
    def _receive(sock: socket.socket, timeout: float) -> Optional[bytes]:
        sock.settimeout(timeout)
        try:
            return sock.recvfrom(4096)[0]
        except (socket.timeout, ConnectionError):  # ConnectionError: порт сервера закрыт — он ещё не поднялся
            return None


__all__ = ["BANDS", "FLOOR_DB", "LEVELS_BUS", "LEVELS_NODE", "LEVELS_SYNTH", "MUSIC_LEVELS_TOPIC", "TOP_DB", "LevelFeed",
           "bars", "levels_in"]
