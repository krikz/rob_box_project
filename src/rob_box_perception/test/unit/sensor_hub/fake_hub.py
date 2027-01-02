"""Плата датчиков понарошку: собирает кадры так же, как прошивка, и разбирает команды хоста.

Общий помощник для проверок обмена (``test_session.py``) и моста (``test_perception_bridge.py``).
"""

from __future__ import annotations

import math
import struct
from typing import List, Optional, Sequence, Tuple

from rob_box_perception.sensor_hub import messages as m
from rob_box_perception.sensor_hub.codec import encode_frame, Frame, FrameParser


class FakeHub:
    """Собирает кадры платы с идущими подряд номерами."""

    def __init__(self) -> None:
        """Начать счёт кадров с нуля, как плата после включения."""
        self.seq = 0

    def frame(self, msg_type: int, payload: bytes) -> bytes:
        """Вернуть кадр с очередным номером."""
        data = encode_frame(int(msg_type), self.seq, payload)
        self.seq = (self.seq + 1) & 0xFF
        return data

    def skip(self, count: int) -> None:
        """Пропустить номера: кадры «потерялись» в линии."""
        self.seq = (self.seq + count) & 0xFF

    def info(self, protocol: int = m.PROTOCOL_VERSION, version: Tuple[int, int, int] = (3, 0, 0)):
        """Сообщение Info: кто на связи."""
        capabilities = m.CAP_TEMPS | m.CAP_FANS | m.CAP_POWER | m.CAP_LOAD | m.CAP_SIMULATION
        payload = struct.pack(
            '<BBBBBBH8sI', protocol, 1, *version, 1, capabilities, bytes(range(8)), 0xC9EE187B
        )
        return self.frame(m.Msg.INFO, payload)

    def status(
        self, uptime_ms: int = 5000, flags: int = 0, errors: int = 0, tof_mask: int = 0
    ) -> bytes:
        """Сообщение Status."""
        payload = struct.pack(
            '<IHHhHHHBB', uptime_ms, flags, errors, 3120, 10, 0, 0, tof_mask, 0
        )
        return self.frame(m.Msg.STATUS, payload)

    def temps(self, values: Sequence[Optional[float]]) -> bytes:
        """Сообщение Temps: ``None`` - датчика на канале нет."""
        mask = 0
        raw = []
        for index, value in enumerate(values):
            if value is None:
                raw.append(m.TEMP_INVALID)
            else:
                mask |= 1 << index
                raw.append(round(value * 100))
        humidity = [80 if value is not None else m.HUMIDITY_INVALID for value in values]
        return self.frame(m.Msg.TEMPS, struct.pack('<B8h8B', mask, *raw, *humidity))

    def fans(
        self, rpm: Sequence[int] = (1200, 0), duty: Sequence[int] = (128, 64), stalled: Sequence[bool] = (False, False)
    ) -> bytes:
        """Сообщение Fans: оба кулера в автомате."""
        payload = b''.join(
            struct.pack('<HBB', rpm[fan], duty[fan], 1 | (2 if stalled[fan] else 0)) for fan in range(2)
        )
        return self.frame(m.Msg.FANS, payload)

    def power(
        self,
        battery_v: float = 38.5,
        dock_v: float = 0.0,
        current_a: float = -1.25,
        soc: int = 60,
        docked: bool = False,
        charging: bool = False,
        valid: bool = True,
    ) -> bytes:
        """Сообщение Power."""
        flags = 4 | 16  # есть 12 В, датчик тока подключён
        if docked:
            flags |= 1
        if charging:
            flags |= 2
        if valid:
            flags |= 8
        payload = struct.pack(
            '<HHHhBB',
            12050,
            round(dock_v * 1000),
            round(battery_v * 1000),
            round(current_a * 1000),
            soc,
            flags,
        )
        return self.frame(m.Msg.POWER, payload)

    def load(self, grams: float = 123.4, present: bool = True) -> bytes:
        """Сообщение Load."""
        payload = struct.pack('<iiB', 100000, round(grams * 10), 3 if present else 0)
        return self.frame(m.Msg.LOAD, payload)

    def tof(self, sensor: int, distances: Sequence[int], simulated: bool = True) -> bytes:
        """Сообщение Tof: квадратная сетка, сторона - по числу расстояний."""
        side = math.isqrt(len(distances))
        payload = struct.pack(
            f'<BBBB{len(distances)}H', sensor, side, side, int(simulated), *distances
        )
        return self.frame(m.Msg.TOF, payload)

    def hazard(self, water: Sequence[bool] = (False, False), gas: Optional[int] = 30000, heated_s: int = 600) -> bytes:
        """Сообщение Hazard: вода на дне и газ у батареи; ``None`` - датчика газа нет."""
        mask = sum(1 << index for index, wet in enumerate(water) if wet)
        return self.frame(m.Msg.HAZARD, struct.pack('<BHH', mask, m.GAS_NONE if gas is None else gas, heated_s))

    def log(self, level: int, text: str) -> bytes:
        """Сообщение Log."""
        return self.frame(m.Msg.LOG, bytes([level]) + text.encode('utf-8'))

    def ack(self, command: int, seq: int, status: int) -> bytes:
        """Сообщение Ack."""
        return self.frame(m.Msg.ACK, bytes([int(command), seq, int(status)]))


def commands_in(data: bytes) -> List[Frame]:
    """Разобрать то, что хост отправил плате."""
    parser = FrameParser()
    frames = [item for item in parser.feed(data) if isinstance(item, Frame)]
    assert parser.errors == 0, 'хост отправил битый кадр'
    return frames


def command_types(data: bytes) -> List[int]:
    """Типы команд в отправленном хостом."""
    return [frame.type for frame in commands_in(data)]
