"""LiDAR 2D payload: sensor_msgs/LaserScan → bytes.

Источник истины: docs/architecture/meta-quest-api.md §4 (topic_id 0x1101).
Формат: little-endian float32, header (8 × float32) + ranges + intensities.
"""

from __future__ import annotations

import logging
import time
from typing import Any, Callable, Sequence

from ..protocol.topics import encode_lidar_2d

log = logging.getLogger(__name__)

# Не чаще одной строки журнала о пропущенном битом скане за это время. Лидар шлёт 10 сканов в секунду — строка на
# каждый залила бы журнал консоли.
BAD_SCAN_LOG_PERIOD_S: float = 10.0


def scan_to_payload(
    *,
    angle_min: float,
    angle_max: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    time_increment: float,
    scan_time: float,
    ranges: Sequence[float],
    intensities: Sequence[float],
) -> bytes:
    """Обёртка над encode_lidar_2d (см. protocol.topics).

    Принимает **именованные** поля — для прямого маппинга из
    sensor_msgs/LaserScan в quest_node.py через **attrs.asdict(msg)**
    или вручную.

    Пустой ``intensities`` — законный скан: по описанию LaserScan устройство без данных яркости оставляет массив
    пустым. Формат кадра ждёт яркость на каждый луч, поэтому она дополняется нулями. Другая длина — битый скан:
    ``ValueError`` от кодировщика, его пропускает ``LidarScanRelay``.
    """
    if len(intensities) == 0:
        intensities = [0.0] * len(ranges)
    return encode_lidar_2d(
        angle_min=angle_min,
        angle_max=angle_max,
        angle_increment=angle_increment,
        range_min=range_min,
        range_max=range_max,
        time_increment=time_increment,
        scan_time=scan_time,
        ranges=ranges,
        intensities=intensities,
    )


class LidarScanRelay:
    """Скан лидара → кадр ``lidar_2d`` для клиентов; битый скан пропускается, а не роняет узел.

    Исключение из обработчика подписки ``/scan`` роняет узел консоли: контейнер уходит в перезапуск и падает снова на
    следующем таком скане, десять раз в секунду. Оператор остаётся без мостика целиком, хотя лидар на нём — один слой
    из многих (проба 19.12.2026: скан с пустым ``intensities``; пустой массив теперь дополняет ``scan_to_payload``).
    Так же поступает карта: «ронять ноду из-за декорации пола нельзя».
    """

    def __init__(self, publish: Callable[[bytes], None]) -> None:
        """``publish`` получает готовый кадр ``lidar_2d``."""
        self._publish = publish
        # Когда в последний раз писали в журнал о пропущенном скане (дроссель строки).
        self._skip_logged_ts: float = -BAD_SCAN_LOG_PERIOD_S

    def on_scan(self, msg: Any) -> None:
        """Закодировать ``sensor_msgs/LaserScan`` и отдать кадр; битый скан — пропустить со строкой журнала."""
        try:
            payload = scan_to_payload(
                angle_min=msg.angle_min,
                angle_max=msg.angle_max,
                angle_increment=msg.angle_increment,
                range_min=msg.range_min,
                range_max=msg.range_max,
                time_increment=msg.time_increment,
                scan_time=msg.scan_time,
                ranges=list(msg.ranges),
                intensities=list(msg.intensities),
            )
        except ValueError as error:
            now = time.monotonic()
            if now - self._skip_logged_ts >= BAD_SCAN_LOG_PERIOD_S:
                self._skip_logged_ts = now
                log.warning("lidar_2d: скан пропущен: %s", error)
            return
        self._publish(payload)
