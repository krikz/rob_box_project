"""Диалог с платой датчиков поверх потока байт.

``HubSession`` не знает ни про порт, ни про ROS: ему отдают принятые байты и спрашивают, что
пора отправить. Мост остаётся тонким, а логика обмена проверяется без железа.
"""

from __future__ import annotations

from typing import Dict, List, Optional, Tuple

from . import messages as m
from .codec import encode_frame, Frame, FrameParser

#: Хост раз в секунду подтверждает, что жив: без этого плата перестаёт слать телеметрию.
HEARTBEAT_PERIOD = 1.0
#: Пока плата не представилась, спрашиваем ещё.
INFO_RETRY_PERIOD = 2.0
#: Как часто повторять просьбу включить или выключить имитацию, пока плата не подтвердила.
SIMULATION_RETRY_PERIOD = 2.0
#: Как часто повторять просьбу включить дальномеры, пока маска в Status не та, что просили.
TOF_RETRY_PERIOD = 2.0
#: Разрыв номеров кадров больше этого - не потеря, а перезапуск платы (счётчик начался с нуля).
RESTART_GAP = 100
#: Столько последних строк журнала платы держим до того, как их заберёт мост.
MAX_PENDING_LOGS = 50


class HubSession:
    """Состояние обмена с одной платой: последние показания, счётчики, очередь на отправку."""

    def __init__(self) -> None:
        """Начать с чистого листа: плата ещё не представилась."""
        self._parser = FrameParser()
        self._tx_seq = 0
        self._last_rx_seq: Optional[int] = None
        self._last_heartbeat: Optional[float] = None
        self._last_info_request: Optional[float] = None
        self._last_simulation_request: Optional[float] = None
        self._last_tof_request: Optional[float] = None
        self._queue: List[Tuple[int, bytes]] = []

        self.info: Optional[m.Info] = None
        self.status: Optional[m.Status] = None
        self.temps: Optional[m.Temps] = None
        self.fans: Optional[m.Fans] = None
        self.power: Optional[m.Power] = None
        self.load: Optional[m.Load] = None
        self.hazard: Optional[m.Hazard] = None
        self.tof: Dict[int, m.Tof] = {}
        self.tof_time: Dict[int, float] = {}
        self.pending_logs: List[m.Log] = []
        self.pending_texts: List[str] = []
        self.rejected: List[m.Ack] = []

        self.frames = 0
        self.lost = 0
        self.undecodable = 0
        self.restarts = 0
        self.last_frame_time: Optional[float] = None
        #: Чего хочет хост: ``True`` - имитация, ``False`` - настоящие датчики,
        #: ``None`` - не трогать.
        self.desired_simulation: Optional[bool] = None
        self.simulation_speed = 0
        #: Какие дальномеры нужны хосту: ``(маска, зон на сторону, кадров в секунду)``, ``None`` - не трогать.
        self.desired_tof: Optional[Tuple[int, int, int]] = None
        #: Плата их не включит: команды не знает или так не умеет. До её перезапуска не просим.
        self.tof_refused = False
        # Ответила «сейчас недоступно» - не отвечает мультиплексор дальномеров: просим дальше.
        self._tof_unavailable = False

    @property
    def crc_errors(self) -> int:
        """Сколько блоков не прошло проверку контрольной суммы или COBS."""
        return self._parser.errors

    @property
    def compatible(self) -> Optional[bool]:
        """Версия протокола платы подходит; ``None``, пока плата не представилась."""
        if self.info is None:
            return None
        return self.info.protocol == m.PROTOCOL_VERSION

    def request(self, command: Tuple[int, bytes]) -> None:
        """Поставить команду ``(тип, данные)`` в очередь на отправку."""
        self._queue.append((int(command[0]), bytes(command[1])))

    def feed(self, data: bytes, now: float) -> List[m.Message]:
        """Разобрать принятые байты; вернуть сообщения по порядку прихода."""
        received: List[m.Message] = []
        for item in self._parser.feed(data):
            if isinstance(item, str):
                self._remember(self.pending_texts, item)
                continue
            self._count(item, now)
            try:
                message = m.parse(item)
            except m.ProtocolError:
                self.undecodable += 1
                continue
            self._store(message, now)
            received.append(message)
        return received

    def output(self, now: float) -> bytes:
        """Вернуть байты, которые пора отправить плате."""
        commands: List[Tuple[int, bytes]] = []
        if self.info is None and self._due(self._last_info_request, INFO_RETRY_PERIOD, now):
            self._last_info_request = now
            self._last_heartbeat = now
            commands.append(m.cmd_get_info())
        if self._due(self._last_heartbeat, HEARTBEAT_PERIOD, now):
            self._last_heartbeat = now
            commands.append(m.cmd_heartbeat())
        if self._simulation_mismatch() and self._due(
            self._last_simulation_request, SIMULATION_RETRY_PERIOD, now
        ):
            self._last_simulation_request = now
            commands.append(m.cmd_set_sim(bool(self.desired_simulation), self.simulation_speed))
        if self._tof_mismatch() and self._due(self._last_tof_request, TOF_RETRY_PERIOD, now):
            self._last_tof_request = now
            commands.append(m.cmd_set_tof(*self.desired_tof))
        commands.extend(self._queue)
        self._queue = []
        return b''.join(self._frame(command) for command in commands)

    def fresh_tof(self, now: float, max_age: float) -> Dict[int, m.Tof]:
        """Вернуть кадры дальномеров не старше ``max_age`` секунд."""
        return {
            sensor: frame
            for sensor, frame in self.tof.items()
            if now - self.tof_time.get(sensor, 0.0) <= max_age
        }

    # ------------------------------------------------------------------ внутреннее

    @staticmethod
    def _due(last: Optional[float], period: float, now: float) -> bool:
        return last is None or now - last >= period

    @staticmethod
    def _remember(storage: list, item) -> None:
        storage.append(item)
        del storage[:-MAX_PENDING_LOGS]

    def _frame(self, command: Tuple[int, bytes]) -> bytes:
        frame = encode_frame(int(command[0]), self._tx_seq, command[1])
        self._tx_seq = (self._tx_seq + 1) & 0xFF
        return frame

    def _simulation_mismatch(self) -> bool:
        if self.desired_simulation is None or self.status is None:
            return False
        return self.status.simulation != self.desired_simulation

    def _tof_mismatch(self) -> bool:
        if self.desired_tof is None or self.status is None or self.tof_refused:
            return False
        # Плата сообщает только маску, а сетку и частоту - нет: один раз их просим в любом случае.
        unasked = self._last_tof_request is None or self._tof_unavailable
        return unasked or self.status.tof_mask != self.desired_tof[0]

    def _count(self, frame: Frame, now: float) -> None:
        self.frames += 1
        self.last_frame_time = now
        if self._last_rx_seq is not None:
            gap = (frame.seq - self._last_rx_seq - 1) & 0xFF
            if gap < RESTART_GAP:
                self.lost += gap
        self._last_rx_seq = frame.seq

    def _store(self, message: m.Message, now: float) -> None:
        if isinstance(message, m.Status):
            if self.status is not None and message.uptime_ms < self.status.uptime_ms:
                # Время работы пошло заново: плата перезапустилась, пусть представится снова.
                self.restarts += 1
                self.info = None
                self._last_tof_request = None
                self.tof_refused = False
                self._tof_unavailable = False
            self.status = message
        elif isinstance(message, m.Info):
            self.info = message
        elif isinstance(message, m.Temps):
            self.temps = message
        elif isinstance(message, m.Fans):
            self.fans = message
        elif isinstance(message, m.Power):
            self.power = message
        elif isinstance(message, m.Load):
            self.load = message
        elif isinstance(message, m.Hazard):
            self.hazard = message
        elif isinstance(message, m.Tof):
            self.tof[message.sensor] = message
            self.tof_time[message.sensor] = now
        elif isinstance(message, m.Log):
            self._remember(self.pending_logs, message)
        elif isinstance(message, m.Ack):
            self._store_ack(message)

    def _store_ack(self, ack: m.Ack) -> None:
        about_tof = ack.command == m.Cmd.SET_TOF
        unavailable = about_tof and ack.status == m.AckStatus.UNAVAILABLE
        # Просьба, на которую плата раз за разом отвечает «недоступно», - одна строка журнала, а не поток.
        if not ack.ok and not (unavailable and self._tof_unavailable):
            self._remember(self.rejected, ack)
        if about_tof:
            self._tof_unavailable = unavailable
            self.tof_refused |= not ack.ok and not unavailable
