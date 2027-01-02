"""Наклон корпуса по IMU камеры OAK-D - для дальномеров у пола (#6972).

Расчёт - ``rob_box_nav_common.hull_tilt``. Здесь подписки робота: камера шлёт 250 отсчётов в секунду, а нужны они
двадцать раз в секунду, на кадр дальномера. Отсчёты ждут в очереди подписки и разбираются пачкой, исполнителя узла не
будят. Разобрать секунду отсчётов на Main Pi - 35 мс ЦП (замер 30.12.2026).
"""

from typing import Any, Optional

import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rob_box_nav_common.hull_tilt import IMU_TOPIC, ImuTilt
from rob_box_perception.utils.pull_subscription import never_called, pull_group, PullQueue
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage

#: Отсчётов в очереди: больше секунды. Старше наклону всё равно не нужны.
IMU_QUEUE = 300
#: Как у ``tf2_ros.TransformListener``.
TF_STATIC_QUEUE = 100


class CameraTilt(ImuTilt):
    """``ImuTilt``, который перед ответом сам забирает накопленные отсчёты."""

    def __init__(self, node: Any) -> None:
        """Завести подписки на узле ``node``."""
        super().__init__()
        static_qos = QoSProfile(depth=TF_STATIC_QUEUE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(TFMessage, '/tf_static', self.learn, static_qos)
        imu_qos = QoSProfile(depth=IMU_QUEUE, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._waiting = PullQueue(
            node, node.create_subscription(Imu, IMU_TOPIC, never_called, imu_qos, callback_group=pull_group())
        )

    def towards(self, azimuths: np.ndarray, since: float) -> Optional[np.ndarray]:
        """См. ``HullTilt.towards``."""
        for message in self._waiting.drain():
            self.hear(message)
        return super().towards(azimuths, since)
