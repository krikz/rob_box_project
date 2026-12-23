"""Неподвижные кадры робота (``/tf_static``): куда датчик повёрнут относительно корпуса.

Скан лидара идёт в осях самого лидара, а на роботе лидар стоит с курсом −7,7° к корпусу (``rob_box.xacro``, #6715).
Nav2, карта и сторож зоны берут этот курс из TF, мостик не брал: в пяти метрах скан на полу уходил от стен карты на
0,67 м. Консоль узнаёт курс оттуда же, откуда остальные; второго числа в клиенте или конфиге нет. На стенде HIL у
лидара курс 0 — и звено в ``/tf_static`` тоже 0.

Без ``tf2_ros`` и без ``/tf``: слушатель TF разбирал каждое движение робота и съедал 62 % ядра (#2618).
``/tf_static`` — защёлкнутая тема: каждый издатель шлёт свои звенья на старте и потом молчит.
"""

from __future__ import annotations

import math
from typing import Any, Optional

#: Оси, в которых рисуют клиенты: X — вперёд робота, Y — влево.
BODY_FRAME = "base_link"
#: Дерево кадров робота мельче; петля в чужих данных не должна повесить узел.
MAX_CHAIN = 32

Vector = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]


class StaticFrames:
    """Звенья ``/tf_static``: кадр → (родитель, поворот). Издателей несколько, у каждого свои звенья."""

    def __init__(self) -> None:
        self._links: dict[str, tuple[str, Quaternion]] = {}

    def on_message(self, msg: Any) -> None:
        """``tf2_msgs/TFMessage``: новое звено добавить, прежнее заменить (URDF на роботе собрали заново)."""
        for link in msg.transforms:
            turn = link.transform.rotation
            parent, child = _name(link.header.frame_id), _name(link.child_frame_id)
            self._links[child] = (parent, (turn.x, turn.y, turn.z, turn.w))

    def yaw_of(self, frame: str) -> Optional[float]:
        """Куда на корпусе смотрит ось X кадра, рад (плюс — влево); ``None`` — цепочки до корпуса пока нет."""
        name = _name(frame)
        forward: Vector = (1.0, 0.0, 0.0)
        for _ in range(MAX_CHAIN):
            if name == BODY_FRAME:
                return math.atan2(forward[1], forward[0])
            link = self._links.get(name)
            if link is None:
                return None
            name, turn = link
            forward = _rotate(turn, forward)
        return None


def _name(frame: Any) -> str:
    return str(frame).lstrip("/")


def _rotate(turn: Quaternion, vector: Vector) -> Vector:
    """Повернуть вектор единичным кватернионом (x, y, z, w)."""
    qx, qy, qz, qw = turn
    vx, vy, vz = vector
    tx, ty, tz = 2 * (qy * vz - qz * vy), 2 * (qz * vx - qx * vz), 2 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + qy * tz - qz * ty,
        vy + qw * ty + qz * tx - qx * tz,
        vz + qw * tz + qx * ty - qy * tx,
    )


def subscribe_static_frames(node: Any, frames: StaticFrames) -> Optional[Any]:
    """Подписка узла на ``/tf_static`` для :class:`StaticFrames`.

    Имя темы — строкой в вызове: по нему шлюз площадки сверяет белый список с узлом
    (``tests/unit/docker/test_site_gateway.py``). Нет ``tf2_msgs`` — подписки нет, строка в журнал; узел работает.
    """
    try:
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415
        from tf2_msgs.msg import TFMessage  # noqa: PLC0415 — лениво: модуль читается и без ROS
    except ImportError as error:
        node.get_logger().warning(f"🧭 /tf_static: без подписки, курс лидара на корпусе неизвестен — {error}")
        return None
    # Глубина — на историю всех издателей темы: на роботе их несколько, и у каждого своя последняя посылка.
    static_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=100,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    return node.create_subscription(TFMessage, "/tf_static", frames.on_message, static_qos)
