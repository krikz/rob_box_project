"""Снимок показаний платы датчиков для темы ``/sensors/data``.

Чистая функция: из состояния обмена собирает словарь, годный для JSON. Чего плата ещё не
прислала или чего на ней нет - ``None``, выдуманных нулей здесь не бывает.
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional

from . import messages as m
from .session import HubSession

#: Кадр дальномера старше этого в снимок не идёт: дальномер выключили или он замолчал.
TOF_MAX_AGE = 2.0


def _fans(fans: Optional[m.Fans]) -> Optional[List[Dict[str, Any]]]:
    if fans is None:
        return None
    return [
        {
            'rpm': fan.rpm,
            'duty_pct': round(fan.duty_pct, 1),
            'auto': fan.automatic,
            'stalled': fan.stalled,
            'failsafe': fan.failsafe,
        }
        for fan in fans.fans
    ]


def _power(power: Optional[m.Power]) -> Dict[str, Any]:
    """Питание, батарея и док; ключи батареи - те же, что ждут читатели ``/device/snapshot``."""
    if power is None or not power.valid:
        return {
            'power_valid': False,
            'battery_v': None,
            'battery_pct': None,
            'dock_v': None,
            'current_a': None,
            'v12': None,
            'docked': None,
            'charging': None,
        }
    return {
        'power_valid': True,
        'battery_v': round(power.battery_v, 3),
        'battery_pct': power.soc_pct,
        'dock_v': round(power.dock_v, 3),
        'current_a': None if power.current_a is None else round(power.current_a, 3),
        'v12': round(power.v12_v, 3),
        'docked': power.docked,
        'charging': power.charging,
    }


def _hazard(hazard: Optional[m.Hazard]) -> Dict[str, Any]:
    """Вода на дне и газ у батареи; прошивка до 3.5 их не шлёт."""
    if hazard is None:
        return {'water': None, 'gas_raw': None}
    return {'water': list(hazard.water), 'gas_raw': hazard.gas_raw}


def _nearest(frame: Optional[m.Tof]) -> Optional[int]:
    if frame is None:
        return None
    valid = [distance for distance in frame.distances_mm if distance not in (m.TOF_NO_DATA, m.TOF_NO_TARGET)]
    return min(valid) if valid else None


def build_snapshot(session: HubSession, seq: int, wall_time: float, now: float) -> Dict[str, Any]:
    """Собрать снимок показаний платы.

    ``seq`` - номер публикации, ``wall_time`` - время хоста для поля ``ts``,
    ``now`` - часы обмена (по ним отсеиваются устаревшие кадры дальномеров).
    """
    status = session.status
    info = session.info
    temps = session.temps
    load = session.load
    tof = session.fresh_tof(now, TOF_MAX_AGE)
    snapshot: Dict[str, Any] = {
        'seq': seq,
        'ts': wall_time,
        'source': 'robot_sensor_hub',
        'fw': None if info is None else info.version_text,
        'protocol': None if info is None else info.protocol,
        'uptime_s': None if status is None else round(status.uptime_ms / 1000.0, 3),
        'simulated': None if status is None else status.simulation,
        'hub_present': None if status is None else status.hub_present,
        'estop': None if status is None else status.estop,
        'errors': [] if status is None else m.error_names(status.errors),
        'chip_temp_c': None if status is None else status.chip_temp_c,
        'temps_c': None if temps is None else list(temps.temps_c),
        'humidity_pct': None if temps is None else list(temps.humidity_pct),
        'fans': _fans(session.fans),
        'load_present': None if load is None else load.present,
        'load_g': load.grams if load is not None and load.present else None,
        'tof_nearest_mm': [_nearest(tof.get(sensor)) for sensor in range(m.TOF_SENSORS)],
    }
    snapshot.update(_power(session.power))
    snapshot.update(_hazard(session.hazard))
    return snapshot
