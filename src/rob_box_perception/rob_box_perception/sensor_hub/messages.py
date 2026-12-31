"""Сообщения канала «плата датчиков - хост», версия протокола 1.

Зеркало ``src/proto/rsh_messages.h``; описание полей и частот - ``docs/protocol.md``.
``parse`` превращает кадр в объект сообщения, функции ``cmd_*`` собирают данные команд.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
import struct
from typing import List, Optional, Tuple, Union

from .codec import Frame

PROTOCOL_VERSION = 1

TEMP_CHANNELS = 8
FAN_COUNT = 2
TOF_SENSORS = 8
WATER_SENSORS = 2
TEMP_INVALID = 0x7FFF
HUMIDITY_INVALID = 0xFF
SOC_UNKNOWN = 0xFF
#: Датчика газа нет.
GAS_NONE = 0xFFFF
#: Отсчёты зоны дальномера, в которых расстояния нет. «Данных нет» - цель ближе минимума датчика или
#: измерение негодно: что в зоне, неизвестно. «Цели нет» - зона чиста до предела дальности.
TOF_NO_DATA = 0
TOF_NO_TARGET = 0xFFFF
REBOOT_KEY = 0xB007
POWER_OFF_KEY = 0x0FF0
ALL_FANS = 0xFF


class ProtocolError(ValueError):
    """Кадр верный по контрольной сумме, но не разбирается: длина или тип не те."""


class Msg(IntEnum):
    """Плата -> хост."""

    INFO = 0x01
    STATUS = 0x02
    TEMPS = 0x03
    FANS = 0x04
    POWER = 0x05
    LOAD = 0x06
    TOF = 0x07
    HAZARD = 0x08
    LOG = 0x0E
    ACK = 0x0F


class Cmd(IntEnum):
    """Хост -> плата. Старший бит обязателен."""

    GET_INFO = 0x80
    HEARTBEAT = 0x81
    SET_FAN = 0x82
    SET_FAN_CURVE = 0x83
    SET_PERIOD = 0x84
    TARE = 0x85
    SET_SCALE = 0x86
    SET_TOF = 0x87
    SET_SIM = 0x88
    SET_LED = 0x89
    REBOOT = 0x8A
    POWER_OFF = 0x8B


class AckStatus(IntEnum):
    OK = 0
    UNKNOWN_COMMAND = 1
    BAD_LENGTH = 2
    BAD_VALUE = 3
    UNAVAILABLE = 4


class ResetReason(IntEnum):
    UNKNOWN = 0
    POWER_ON = 1
    RUN_PIN = 2
    SOFT = 3
    WATCHDOG = 4
    DEBUG = 5
    GLITCH = 6
    BROWNOUT = 7


# Info.capabilities
CAP_TEMPS = 1 << 0
CAP_FANS = 1 << 1
CAP_POWER = 1 << 2
CAP_LOAD = 1 << 3
CAP_TOF = 1 << 4
CAP_SIMULATION = 1 << 5
CAP_STATUS_LED = 1 << 6
CAP_POWER_BOARD = 1 << 7
CAP_HAZARD = 1 << 8

# Status.flags
FLAG_SIMULATION = 1 << 0
FLAG_HUB_PRESENT = 1 << 1
FLAG_V12_OK = 1 << 2
FLAG_FAN_FAILSAFE = 1 << 3
FLAG_DOCKED = 1 << 4
FLAG_CHARGING = 1 << 5
FLAG_TOF_ACTIVE = 1 << 6
FLAG_FAN_MANUAL = 1 << 7
FLAG_POWER_BOARD = 1 << 8
FLAG_ESTOP = 1 << 9
FLAG_POWER_OFF = 1 << 10
FLAG_WATER = 1 << 11

# Status.errors
ERR_TEMP_MUX = 1 << 0
ERR_TOF_MUX = 1 << 1
ERR_TEMP_SENSOR = 1 << 2
ERR_FAN0_STALLED = 1 << 3
ERR_FAN1_STALLED = 1 << 4
ERR_LOAD_CELL = 1 << 5
ERR_TX_DROPPED = 1 << 6
ERR_RX_ERRORS = 1 << 7
ERR_WATCHDOG_RESET = 1 << 8
ERR_ADC_REFERENCE = 1 << 9
ERR_TOF_SENSOR = 1 << 10
ERR_POWER_OFF = 1 << 11
ERR_GAS_SENSOR = 1 << 12

ERROR_NAMES = {
    ERR_TEMP_MUX: 'temp_mux',
    ERR_TOF_MUX: 'tof_mux',
    ERR_TEMP_SENSOR: 'temp_sensor',
    ERR_FAN0_STALLED: 'fan0_stalled',
    ERR_FAN1_STALLED: 'fan1_stalled',
    ERR_LOAD_CELL: 'load_cell',
    ERR_TX_DROPPED: 'tx_dropped',
    ERR_RX_ERRORS: 'rx_errors',
    ERR_WATCHDOG_RESET: 'watchdog_reset',
    ERR_ADC_REFERENCE: 'adc_reference',
    ERR_TOF_SENSOR: 'tof_sensor',
    ERR_POWER_OFF: 'power_off',
    ERR_GAS_SENSOR: 'gas_sensor',
}


def error_names(errors: int) -> List[str]:
    """Имена поднятых битов ошибок, по возрастанию бита.

    Бит, которого этот разбор не знает, называется ``bitN``: прошивка новее хоста, и её ошибку
    нельзя молча потерять.
    """
    return [ERROR_NAMES.get(1 << bit, f'bit{bit}') for bit in range(16) if errors & (1 << bit)]


@dataclass(frozen=True)
class Info:
    protocol: int
    board: int
    version: Tuple[int, int, int]
    reset_reason: int
    capabilities: int
    uid: str
    build_id: int

    @property
    def version_text(self) -> str:
        return '.'.join(str(part) for part in self.version)


@dataclass(frozen=True)
class Status:
    uptime_ms: int
    flags: int
    errors: int
    chip_temp_c: Optional[float]
    loop_max_ms: float
    tx_dropped: int
    rx_errors: int
    tof_mask: int
    sim_speed: int

    @property
    def simulation(self) -> bool:
        return bool(self.flags & FLAG_SIMULATION)

    @property
    def hub_present(self) -> bool:
        return bool(self.flags & FLAG_HUB_PRESENT)

    @property
    def estop(self) -> Optional[bool]:
        """Аварийный грибок нажат; ``None`` - неизвестно: платы питания не видно."""
        return bool(self.flags & FLAG_ESTOP) if self.flags & FLAG_POWER_BOARD else None

    @property
    def power_off_pending(self) -> bool:
        """Питание скоро снимут: идёт отсчёт или сигнал плате питания."""
        return bool(self.flags & FLAG_POWER_OFF)

    @property
    def water(self) -> bool:
        """Мокрый хотя бы один датчик воды; который - в ``Hazard``."""
        return bool(self.flags & FLAG_WATER)


@dataclass(frozen=True)
class Temps:
    """Температура, °C, и влажность, %, по восьми каналам; ``None`` - датчика нет."""

    temps_c: Tuple[Optional[float], ...]
    humidity_pct: Tuple[Optional[float], ...]


@dataclass(frozen=True)
class Fan:
    rpm: int
    duty: int
    automatic: bool
    stalled: bool
    failsafe: bool

    @property
    def duty_pct(self) -> float:
        return self.duty * 100.0 / 255.0


@dataclass(frozen=True)
class Fans:
    fans: Tuple[Fan, ...]


@dataclass(frozen=True)
class Power:
    """Напряжения, В; ток, А (плюс - в батарею); заряд, %; ``valid=False`` - входов нет."""

    v12_v: float
    dock_v: float
    battery_v: float
    current_a: Optional[float]
    soc_pct: Optional[int]
    docked: bool
    charging: bool
    v12_ok: bool
    valid: bool


@dataclass(frozen=True)
class Load:
    raw: int
    grams: float
    present: bool
    tared: bool


@dataclass(frozen=True)
class Tof:
    """Сетка расстояний одного дальномера, мм, по строкам; без расстояния - ``TOF_NO_DATA`` и ``TOF_NO_TARGET``.

    Порядок зон - модуля VL53L5CX: первая в правом верхнем углу того, что он видит, дальше влево, потом вниз.
    """

    sensor: int
    cols: int
    rows: int
    simulated: bool
    distances_mm: Tuple[int, ...]


@dataclass(frozen=True)
class Hazard:
    """Вода на дне корпуса и газ у батареи.

    ``water`` - мокрый ли каждый датчик; оборванный выглядит сухим. ``gas_raw`` - сырой отсчёт SGP40, газ его
    снижает; ``None`` - датчика нет. ``gas_heated_s`` - сколько секунд датчик отвечает без перерыва.
    """

    water: Tuple[bool, ...]
    gas_raw: Optional[int]
    gas_heated_s: int


@dataclass(frozen=True)
class Log:
    level: int
    text: str


@dataclass(frozen=True)
class Ack:
    command: int
    seq: int
    status: int

    @property
    def ok(self) -> bool:
        return self.status == AckStatus.OK


Message = Union[Info, Status, Temps, Fans, Power, Load, Tof, Hazard, Log, Ack]

_INFO = struct.Struct('<BBBBBBH8sI')
_STATUS = struct.Struct('<IHHhHHHBB')
_TEMPS = struct.Struct('<B8h8B')
_FAN = struct.Struct('<HBB')
_POWER = struct.Struct('<HHHhBB')
_LOAD = struct.Struct('<iiB')
_TOF_HEADER = struct.Struct('<BBBB')
_HAZARD = struct.Struct('<BHH')
_ACK = struct.Struct('<BBB')


def _exact(layout: struct.Struct, payload: bytes, name: str) -> tuple:
    if len(payload) != layout.size:
        raise ProtocolError(f'{name}: {len(payload)} байт вместо {layout.size}')
    return layout.unpack(payload)


def _parse_info(payload: bytes) -> Info:
    protocol, board, major, minor, patch, reset_reason, capabilities, uid, build_id = _exact(
        _INFO, payload, 'Info'
    )
    return Info(
        protocol, board, (major, minor, patch), reset_reason, capabilities, uid.hex(), build_id
    )


def _parse_status(payload: bytes) -> Status:
    uptime_ms, flags, errors, chip, loop_max, tx_dropped, rx_errors, tof_mask, sim_speed = _exact(
        _STATUS, payload, 'Status'
    )
    chip_temp_c = None if chip == TEMP_INVALID else chip / 100.0
    return Status(
        uptime_ms,
        flags,
        errors,
        chip_temp_c,
        loop_max / 10.0,
        tx_dropped,
        rx_errors,
        tof_mask,
        sim_speed,
    )


def _parse_temps(payload: bytes) -> Temps:
    fields = _exact(_TEMPS, payload, 'Temps')
    mask = fields[0]
    humidity_start = 1 + TEMP_CHANNELS
    raw_temps = fields[1:humidity_start]
    raw_humidity = fields[humidity_start:]
    temps: List[Optional[float]] = []
    humidity: List[Optional[float]] = []
    for index in range(TEMP_CHANNELS):
        present = bool(mask & (1 << index))
        valid_temp = present and raw_temps[index] != TEMP_INVALID
        valid_humidity = present and raw_humidity[index] != HUMIDITY_INVALID
        temps.append(raw_temps[index] / 100.0 if valid_temp else None)
        humidity.append(raw_humidity[index] / 2.0 if valid_humidity else None)
    return Temps(tuple(temps), tuple(humidity))


def _parse_fans(payload: bytes) -> Fans:
    if len(payload) != _FAN.size * FAN_COUNT:
        raise ProtocolError(f'Fans: {len(payload)} байт вместо {_FAN.size * FAN_COUNT}')
    fans = []
    for rpm, duty, flags in _FAN.iter_unpack(payload):
        fans.append(Fan(rpm, duty, bool(flags & 1), bool(flags & 2), bool(flags & 4)))
    return Fans(tuple(fans))


def _parse_power(payload: bytes) -> Power:
    v12_mv, dock_mv, battery_mv, current_ma, soc, flags = _exact(_POWER, payload, 'Power')
    return Power(
        v12_v=v12_mv / 1000.0,
        dock_v=dock_mv / 1000.0,
        battery_v=battery_mv / 1000.0,
        current_a=current_ma / 1000.0 if flags & 0x10 else None,
        soc_pct=None if soc == SOC_UNKNOWN else soc,
        docked=bool(flags & 0x01),
        charging=bool(flags & 0x02),
        v12_ok=bool(flags & 0x04),
        valid=bool(flags & 0x08),
    )


def _parse_load(payload: bytes) -> Load:
    raw, grams_x10, flags = _exact(_LOAD, payload, 'Load')
    return Load(raw, grams_x10 / 10.0, bool(flags & 1), bool(flags & 2))


def _parse_tof(payload: bytes) -> Tof:
    if len(payload) < _TOF_HEADER.size:
        raise ProtocolError(f'Tof: {len(payload)} байт, заголовок не поместился')
    sensor, cols, rows, flags = _TOF_HEADER.unpack_from(payload)
    zones = cols * rows
    expected = _TOF_HEADER.size + zones * 2
    if zones == 0 or len(payload) != expected:
        raise ProtocolError(f'Tof: сетка {cols}x{rows}, {len(payload)} байт вместо {expected}')
    distances = struct.unpack_from(f'<{zones}H', payload, _TOF_HEADER.size)
    return Tof(sensor, cols, rows, bool(flags & 1), tuple(distances))


def _parse_hazard(payload: bytes) -> Hazard:
    water, gas_raw, gas_heated_s = _exact(_HAZARD, payload, 'Hazard')
    wet = tuple(bool(water & (1 << sensor)) for sensor in range(WATER_SENSORS))
    return Hazard(wet, None if gas_raw == GAS_NONE else gas_raw, gas_heated_s)


def _parse_log(payload: bytes) -> Log:
    if not payload:
        raise ProtocolError('Log: пустое сообщение')
    return Log(payload[0], payload[1:].decode('utf-8', errors='replace'))


def _parse_ack(payload: bytes) -> Ack:
    return Ack(*_exact(_ACK, payload, 'Ack'))


_PARSERS = {
    Msg.INFO: _parse_info,
    Msg.STATUS: _parse_status,
    Msg.TEMPS: _parse_temps,
    Msg.FANS: _parse_fans,
    Msg.POWER: _parse_power,
    Msg.LOAD: _parse_load,
    Msg.TOF: _parse_tof,
    Msg.HAZARD: _parse_hazard,
    Msg.LOG: _parse_log,
    Msg.ACK: _parse_ack,
}


def parse(frame: Frame) -> Message:
    """Кадр -> сообщение. ``ProtocolError`` на незнакомом типе или не той длине."""
    try:
        parser = _PARSERS[Msg(frame.type)]
    except (ValueError, KeyError):
        raise ProtocolError(f'незнакомый тип сообщения 0x{frame.type:02X}') from None
    return parser(frame.payload)


# --- команды: (тип, данные) для codec.encode_frame ---


def cmd_get_info() -> Tuple[int, bytes]:
    return Cmd.GET_INFO, b''


def cmd_heartbeat() -> Tuple[int, bytes]:
    return Cmd.HEARTBEAT, b''


def cmd_set_fan(fan: int, duty: Optional[int]) -> Tuple[int, bytes]:
    """Задать заполнение кулера или вернуть автоматику.

    ``duty`` 0..255 - вручную, ``None`` - автоматика; ``fan`` - 0, 1 или ``ALL_FANS``.
    """
    if duty is None:
        return Cmd.SET_FAN, struct.pack('<BBB', fan, 0, 0)
    return Cmd.SET_FAN, struct.pack('<BBB', fan, 1, max(0, min(255, int(duty))))


def cmd_set_fan_curve(
    fan: int, t_min_c: float, t_max_c: float, duty_min: int, duty_max: int, sensor_mask: int = 0xFF
) -> Tuple[int, bytes]:
    return Cmd.SET_FAN_CURVE, struct.pack(
        '<BhhBBB', fan, round(t_min_c * 100), round(t_max_c * 100), duty_min, duty_max, sensor_mask
    )


def cmd_set_period(stream: int, period_ms: int) -> Tuple[int, bytes]:
    """Период потока ``stream`` (тип сообщения), мс; 0 - выключить."""
    return Cmd.SET_PERIOD, struct.pack('<BH', int(stream), period_ms)


def cmd_tare() -> Tuple[int, bytes]:
    return Cmd.TARE, b''


def cmd_set_scale(counts_per_kg: int) -> Tuple[int, bytes]:
    return Cmd.SET_SCALE, struct.pack('<i', counts_per_kg)


def cmd_set_tof(mask: int, side: int = 4, rate_hz: int = 5) -> Tuple[int, bytes]:
    return Cmd.SET_TOF, struct.pack('<BBB', mask, side, rate_hz)


def cmd_set_sim(enabled: bool, speed: int = 0) -> Tuple[int, bytes]:
    """Имитация датчиков; ``speed`` - ускорение времени 1..60, 0 - не менять."""
    return Cmd.SET_SIM, struct.pack('<BB', 1 if enabled else 0, speed)


def cmd_set_led(red: int, green: int, blue: int, manual: bool = True) -> Tuple[int, bytes]:
    return Cmd.SET_LED, struct.pack('<BBBB', 1 if manual else 0, red, green, blue)


def cmd_reboot(to_bootloader: bool = False) -> Tuple[int, bytes]:
    return Cmd.REBOOT, struct.pack('<BH', 1 if to_bootloader else 0, REBOOT_KEY)


def cmd_power_off(seconds: int) -> Tuple[int, bytes]:
    """Снять питание со всего робота через ``seconds`` (1..255).

    Плата досчитает и без хоста: за это время платы робота должны успеть выключиться сами. ``Ack``
    ``UNAVAILABLE`` - платы питания не видно.
    """
    if not 1 <= seconds <= 255:
        raise ValueError(f'секунд от 1 до 255, а не {seconds}')
    return Cmd.POWER_OFF, struct.pack('<BH', seconds, POWER_OFF_KEY)


def cmd_cancel_power_off() -> Tuple[int, bytes]:
    return Cmd.POWER_OFF, struct.pack('<BH', 0, POWER_OFF_KEY)
