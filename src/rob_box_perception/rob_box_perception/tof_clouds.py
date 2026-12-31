"""Дальномеры у пола на роботе: кадры платы датчиков -> облака ``/tof/*`` (#6972).

Облака читают карты Nav2 и сторож близости. Что в них, почему их два и как из зон вычитается пол -
``rob_box_nav_common.tof_zones``. Здесь то, что есть только у платы: порядок зон модуля, коды «данных нет» и
«цели нет», учёт замолчавших датчиков. Наклон корпуса на пороге даёт IMU камеры (``camera_tilt``).

Имитация платы в облака не идёт: придуманные расстояния стали бы на картах стенами.
"""

import math
from typing import Any, List, Optional, Sequence, Tuple

import numpy as np
from rob_box_nav_common import tof_zones as zones
from rob_box_perception.sensor_hub import messages as hub
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header

#: Кадров в секунду просим у каждого датчика.
RATE_HZ = 5
#: Датчик молчит, если кадров нет дольше стольких секунд на каждый включённый датчик. Плата запускает их по
#: одному и в каждый грузит программу: в эмуляторе четыре - 17 с, восемь - 40 с.
SILENT_AFTER_PER_SENSOR = 6.0
#: Наклона корпуса нет дольше стольких секунд - пишем в журнал.
TILT_SILENT_AFTER = 10.0


def zone_distances(frame: hub.Tof) -> np.ndarray:
    """
    Расстояния зон, м, в порядке ``tof_zones``: ``nan`` - данных нет, ``inf`` - цели нет.

    Модуль стоит штырьками вниз, и переставлять ничего не надо. У ST зона 0 смотрит вправо и вверх, если штырьки
    сверху, а смотреть на датчик спереди (UM2884, 2.2). Штырьками вниз и с робота это вправо и вниз, дальше зоны
    идут влево, потом вверх - как в ``tof_zones``. Проверка на роботе - рукой: low-obstacles-tof.md, раздел 10.
    """
    distances = np.array(frame.distances_mm, dtype=float)
    distances[distances == hub.TOF_NO_DATA] = np.nan
    distances[distances == hub.TOF_NO_TARGET] = np.inf
    return distances / 1000.0


class FloorRangefinders:
    """Публикует облака датчиков ``names`` (порядок - порты платы) и помнит, кто из них молчит."""

    def __init__(self, node: Any, names: Sequence[str], now: float, tilt: Optional[Any] = None) -> None:
        """
        Завести издателей; ``now`` - часы обмена с платой, с этого мига датчики ждут.

        ``tilt`` - наклон корпуса (``camera_tilt.CameraTilt``); без него корпус считается ровным.
        """
        self._node = node
        self._names = tuple(names)
        self._last_frame = dict.fromkeys(self._names, now)
        #: Столько секунд без кадров - датчик молчит.
        self.silent_after = SILENT_AFTER_PER_SENSOR * len(self._names)
        self._floor = zones.FloorFilter(
            zones.DEFAULT_HEIGHT_M, math.radians(zones.DEFAULT_PITCH_DEG), zones.DEFAULT_RANGE_M, tilt
        )
        self._tilt_seen: Optional[float] = now
        self._points_pub = node.create_publisher(PointCloud2, zones.POINTS_TOPIC, 10)
        self._clear_pub = node.create_publisher(PointCloud2, zones.CLEAR_TOPIC, 10)

    @property
    def request(self) -> Tuple[int, int, int]:
        """Что просить у платы: маска датчиков, зон на сторону, кадров в секунду."""
        return (1 << len(self._names)) - 1, zones.ZONES, RATE_HZ

    def publish(self, frame: hub.Tof, now: float) -> None:
        """
        Опубликовать кадр датчика; имитация, лишний порт и другая сетка - мимо.

        Мимо и кадр без единой измеренной зоны: пустое облако сторож и карты поняли бы как
        «перед датчиком ничего нет». Датчик, который шлёт только такие, числится молчащим.
        """
        grid = (frame.cols, frame.rows)
        if frame.simulated or frame.sensor >= len(self._names) or grid != (zones.ZONES, zones.ZONES):
            return
        distances = zone_distances(frame)
        if np.isnan(distances).all():
            return
        name = self._names[frame.sensor]
        self._last_frame[name] = now
        stamp = self._node.get_clock().now()
        header = Header(stamp=stamp.to_msg(), frame_id=zones.FRAME_PREFIX + name)
        obstacles, ray_ends = self._floor.split(name, stamp.nanoseconds * 1e-9, distances)
        self._tell_tilt(now)
        self._points_pub.publish(zones.cloud_message(header, obstacles))
        self._clear_pub.publish(zones.cloud_message(header, ray_ends))

    def silent(self, now: float) -> List[str]:
        """Датчики, от которых кадров нет дольше ``silent_after``."""
        return [name for name, last in self._last_frame.items() if now - last > self.silent_after]

    def _tell_tilt(self, now: float) -> None:
        """В журнал - по строке, когда наклон корпуса пропал и когда вернулся."""
        if self._floor.tilt_known:
            if self._tilt_seen is None:
                self._node.get_logger().info('floor rangefinders: hull tilt is known again')
            self._tilt_seen = now
        elif self._tilt_seen is not None and now - self._tilt_seen > TILT_SILENT_AFTER:
            self._tilt_seen = None
            self._node.get_logger().warning(
                'floor rangefinders: no hull tilt, the camera IMU is silent or its axes in the URDF are wrong. '
                'The floor behind a door sill will look like an obstacle'
            )
