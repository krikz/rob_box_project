"""Протокол платы датчиков робота (robot_sensor_hub), сторона хоста.

Копия пакета ``host/rsh`` из https://github.com/krikz/robot_sensor_hub (протокол версии 1,
описание - ``docs/protocol.md`` там же), приведённая к оформлению этого пакета. Правится
вместе с прошивкой: сначала там, потом здесь; сверку держит ``test/unit/sensor_hub/``.

``codec`` - кадры COBS + CRC16, ``messages`` - разбор сообщений платы и сборка команд.
От ROS и pyserial не зависит: на вход - байты, на выход - сообщения.
"""

from .codec import cobs_decode, cobs_encode, crc16_ccitt, encode_frame, Frame, FrameParser
from .messages import Cmd, Msg, parse, PROTOCOL_VERSION, ProtocolError

__all__ = [
    'Cmd',
    'Frame',
    'FrameParser',
    'Msg',
    'PROTOCOL_VERSION',
    'ProtocolError',
    'cobs_decode',
    'cobs_encode',
    'crc16_ccitt',
    'encode_frame',
    'parse',
]
