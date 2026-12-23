"""LiDAR 2D payload: sensor_msgs/LaserScan → bytes.

Источник истины: docs/architecture/meta-quest-api.md §4 (topic_id 0x1101).
Формат: little-endian float32, header (8 × float32) + ranges + intensities.
"""

from __future__ import annotations

import logging
import math
import time
from typing import Any, Callable, Optional, Sequence

from ..protocol.topics import encode_lidar_2d

log = logging.getLogger(__name__)

# Не чаще одной строки журнала о пропущенном битом скане за это время. Лидар шлёт 10 сканов в секунду — строка на
# каждый залила бы журнал консоли.
BAD_SCAN_LOG_PERIOD_S: float = 10.0
# Сколько ждать курс лидара на корпусе молча: на старте первый скан часто приходит раньше ``/tf_static``.
MOUNT_WAIT_S: float = 10.0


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

    Углы кадра — в осях корпуса (0 — вперёд робота): к углам скана прибавлен курс, с которым лидар стоит на корпусе
    (``core/static_frames.py``). Пока курс неизвестен, скан идёт как есть, в осях лидара.
    """

    def __init__(self, publish: Callable[[bytes], None], yaw_of: Callable[[str], Optional[float]]) -> None:
        """``publish`` получает готовый кадр ``lidar_2d``; ``yaw_of`` — курс кадра на корпусе, рад, или ``None``."""
        self._publish = publish
        self._yaw_of = yaw_of
        # Когда в последний раз писали в журнал о пропущенном скане (дроссель строки).
        self._skip_logged_ts: float = -BAD_SCAN_LOG_PERIOD_S
        # Курс, о котором уже сказано в журнале, и когда сказать, что его нет (``inf`` — уже сказано).
        self._mount_logged: Optional[float] = None
        self._mount_alarm_ts: Optional[float] = None

    def _mount_yaw(self, frame: str) -> float:
        """Курс лидара на корпусе, рад; неизвестен — 0. В журнал — одна строка на новый курс и одна на его нехватку."""
        yaw = self._yaw_of(frame)
        if yaw is None:
            now = time.monotonic()
            if self._mount_alarm_ts is None:
                self._mount_alarm_ts = now + MOUNT_WAIT_S
            elif now >= self._mount_alarm_ts:
                self._mount_alarm_ts = math.inf
                log.warning("lidar_2d: курса кадра %s в /tf_static нет — скан идёт в осях лидара", frame)
            return 0.0
        if yaw != self._mount_logged:
            self._mount_logged = yaw
            log.info("lidar_2d: лидар %s стоит на корпусе с курсом %+.1f°", frame, math.degrees(yaw))
        return yaw

    def on_scan(self, msg: Any) -> None:
        """Закодировать ``sensor_msgs/LaserScan`` и отдать кадр; битый скан — пропустить со строкой журнала."""
        yaw = self._mount_yaw(msg.header.frame_id)
        try:
            payload = scan_to_payload(
                angle_min=msg.angle_min + yaw,
                angle_max=msg.angle_max + yaw,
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
