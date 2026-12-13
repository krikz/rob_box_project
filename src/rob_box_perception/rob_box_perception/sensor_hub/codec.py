"""Кадрирование канала «плата датчиков - хост»: COBS + CRC-16/CCITT-FALSE.

Зеркало ``src/proto/rsh_codec.h``. Кадр в линии::

    COBS( тип | номер | данные | CRC16 младшим байтом вперёд )  0x00

Модуль не зависит ни от ROS, ни от pyserial: на вход - байты, на выход - кадры.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Union

MAX_PAYLOAD = 240
HEADER_SIZE = 2
CRC_SIZE = 2
MAX_RAW = HEADER_SIZE + MAX_PAYLOAD + CRC_SIZE
#: Столько байт без разделителя приёмник терпит, прежде чем выбросить накопленное.
MAX_CHUNK = MAX_RAW + 2 + 512

_TEXT_BYTES = frozenset(range(0x20, 0x7F)) | {0x09, 0x0A, 0x0D}


def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE: полином 0x1021, начальное значение 0xFFFF. Для b"123456789" - 0x29B1."""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    """COBS без завершающего нуля."""
    out = bytearray([0])
    code_index = 0
    code = 1
    for byte in data:
        if byte == 0:
            out[code_index] = code
            code_index = len(out)
            out.append(0)
            code = 1
        else:
            out.append(byte)
            code += 1
            if code == 0xFF:
                out[code_index] = code
                code_index = len(out)
                out.append(0)
                code = 1
    out[code_index] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    """Обратное преобразование. ``ValueError``, если блок испорчен."""
    out = bytearray()
    index = 0
    length = len(data)
    while index < length:
        code = data[index]
        index += 1
        if code == 0:
            raise ValueError('нулевой байт внутри блока COBS')
        end = index + code - 1
        if end > length:
            raise ValueError('блок COBS оборван')
        block = data[index:end]
        if 0 in block:
            raise ValueError('нулевой байт внутри блока COBS')
        out += block
        index = end
        if code != 0xFF and index < length:
            out.append(0)
    return bytes(out)


def encode_frame(msg_type: int, seq: int, payload: bytes = b'') -> bytes:
    """Кадр целиком, вместе с завершающим нулём."""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f'данные длиннее {MAX_PAYLOAD} байт: {len(payload)}')
    raw = bytes([msg_type & 0xFF, seq & 0xFF]) + bytes(payload)
    crc = crc16_ccitt(raw)
    return cobs_encode(raw + bytes([crc & 0xFF, crc >> 8])) + b'\x00'


@dataclass(frozen=True)
class Frame:
    """Принятый кадр: тип сообщения, номер в линии и данные."""

    type: int
    seq: int
    payload: bytes


class FrameParser:
    """Поток байт -> кадры и текстовые строки.

    Плата отвечает человеку за терминалом строками; каждая строка тоже заканчивается нулём,
    поэтому между кадрами она не теряется и кадры не портит. ``feed`` возвращает ``Frame``
    для кадра и ``str`` для строки. Битые блоки считаются в ``errors``.
    """

    def __init__(self) -> None:
        self._buffer = bytearray()
        self.errors = 0

    def feed(self, data: bytes) -> List[Union[Frame, str]]:
        """Добавить принятые байты, вернуть всё, что из них собралось."""
        found: List[Union[Frame, str]] = []
        self._buffer += data
        while True:
            end = self._buffer.find(0)
            if end < 0:
                break
            chunk = bytes(self._buffer[:end])
            del self._buffer[: end + 1]
            if not chunk:
                continue
            if all(byte in _TEXT_BYTES for byte in chunk):
                found.extend(line for line in chunk.decode('ascii').splitlines() if line.strip())
                continue
            frame = self._decode(chunk)
            if frame is None:
                self.errors += 1
            else:
                found.append(frame)
        if len(self._buffer) > MAX_CHUNK:
            self._buffer.clear()
            self.errors += 1
        return found

    @staticmethod
    def _decode(chunk: bytes) -> Union[Frame, None]:
        try:
            raw = cobs_decode(chunk)
        except ValueError:
            return None
        if len(raw) < HEADER_SIZE + CRC_SIZE or len(raw) > MAX_RAW:
            return None
        body, crc = raw[:-CRC_SIZE], raw[-2] | (raw[-1] << 8)
        if crc16_ccitt(body) != crc:
            return None
        return Frame(type=body[0], seq=body[1], payload=body[HEADER_SIZE:])
