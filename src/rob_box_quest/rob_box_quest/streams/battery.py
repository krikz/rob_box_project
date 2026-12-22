"""Разбор батарейной телеметрии для robot_status (Wave 3.A / R8).

Источник заряда — ``/battery_state`` (``sensor_msgs/BatteryState``): его публикует ``battery_state_publisher``
(``rob_box_perception``), вольты и проценты 0..1. ``battery_state_fields`` переводит это сообщение в то, что показывает
таблица статуса мостика (#5558).

Запасные источники убраны 21.12.2026 (аудит после Lyrical): JSON ``/device/snapshot`` — издателя нет нигде (плата
датчиков пишет ``/sensors/data``), VESC ``/sensors/motor_state/<label>`` — в образе консоли нет ``vesc_msgs``. Оба
молчали с 12.12.2026; вместе с ними ушли разбор JSON и перевод вольт в проценты по границам пакета.

Чистая логика без ROS — тестируется напрямую.
"""

from __future__ import annotations

import math
from typing import Any, Optional, Tuple


def _as_float(value: Any) -> Optional[float]:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)):
        return float(value)
    if isinstance(value, str):
        try:
            return float(value.strip())
        except ValueError:
            return None
    return None


def battery_state_fields(percentage: Any, voltage: Any) -> Tuple[Optional[float], Optional[float]]:
    """``(battery_pct, battery_v)`` из полей ``sensor_msgs/BatteryState``.

    ``percentage`` по определению сообщения — доля 0..1; неизвестное значение издатель шлёт как NaN.
    Долю вне 0..1 и напряжение не больше нуля считаем «нет данных» (``None``): выдуманный заряд в шлеме
    хуже прочерка.
    """
    pct = _as_float(percentage)
    if pct is not None and (math.isnan(pct) or pct < 0.0 or pct > 1.0):
        pct = None
    volts = _as_float(voltage)
    if volts is not None and (math.isnan(volts) or volts <= 0.0):
        volts = None
    return (None if pct is None else pct * 100.0), volts
