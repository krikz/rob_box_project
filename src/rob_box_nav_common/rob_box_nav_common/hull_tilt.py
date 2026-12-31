"""Наклон корпуса по IMU камеры: на сколько сейчас опущен каждый край робота (#6972).

Дальномеры у пола отличают пол от препятствия, пока корпус стоит ровно: допуск - два градуса
(``tof_zones.FLOOR_TILT_RAD``). Порог в двери наклоняет корпус сильнее - 15 мм на 3°, 20 мм на 4°, - и пол в
полуметре впереди выглядит стеной. По самому кадру такой клевок от низкой ступеньки поперёк дороги не отличить,
гироскоп отличает.

Нужен наклон не к отвесу, а к тому, как робот стоит обычно: камера сидит на проставке, пол бывает с уклоном,
акселерометр врёт на градус. Угол ведёт гироскоп, к отвесу его медленно подтягивает акселерометр; «ровно» - среднее
за минуту хода. Пока робот стоит, среднее не меняется: стоянка колесом на пороге не станет нормой.

Модуль без ROS на уровне импорта: расчёт - :class:`HullTilt`, сообщения разбирает :class:`ImuTilt`.
"""

from __future__ import annotations

import math
from collections import deque
from typing import Any, Callable, Deque, Optional, Sequence, Tuple

import numpy as np

from rob_box_nav_common.tf_lookup import NoTransform, Tf2Lookup, TransformStale

#: Сырой IMU камеры: гироскоп и акселерометр, около 250 раз в секунду; ориентации в сообщении нет.
IMU_TOPIC = "/camera/camera/imu"
#: За столько секунд акселерометр подтягивает угол к отвесу; первые секунды после запуска угол - среднее по нему.
#: Меньше - и разгон робота читался бы как наклон: 0.5 м/с² за полсекунды и так сдвигают угол на 0.3°.
PLUMB_S = 5.0
#: Ускорение дальше этого от g, м/с², - удар или рывок, отвеса в нём нет.
G, JERK = 9.81, 1.0
#: За столько секунд хода усредняется «ровно». Первые START_S - быстрее, за START_LEVEL_S: сдвиг от ухода гироскопа
#: набирается за те же PLUMB_S, и в «ровно» он должен попасть.
LEVEL_S = 60.0
START_S = 15.0
START_LEVEL_S = 2.0
#: «Ровно» дальше этого от отвеса не бывает: таких уклонов у нас нет, значит, оси IMU в URDF не те. С перепутанными
#: осями, как было до 30.12.2026, стоящий робот «кренился» на 9°.
MOST_LEVEL = math.radians(15.0)
#: Гироскоп дрожит сильнее - робот едет, рад/с. Стоящий робот даёт 0.13 °/с (замер 30.12.2026).
STILL_RATE = math.radians(0.5)
#: Дыра в данных длиннее этого - угол заново по акселерометру, с.
GAP_S = 0.5
#: Сколько секунд наклонов помнится: кадр дальномера копится 0.2 с и идёт до узла ещё около 0.1.
KEEP_S = 1.0

Triple = Sequence[float]


class HullTilt:
    """Наклон корпуса по отсчётам IMU.

    ``axes`` - оси корпуса в осях IMU: строки матрицы ``base_link`` ← кадр IMU. Углы, рад: ``pitch`` - нос вниз,
    ``roll`` - левый борт вверх, то есть повороты вокруг осей Y и X корпуса.
    """

    def __init__(self, axes: Sequence[Triple]) -> None:
        self._forward, self._left, self._up = (tuple(float(value) for value in axis) for axis in axes)
        self._at: Optional[float] = None
        self._age = 0.0
        self._angle = self._level = self._rate = (0.0, 0.0)
        self._shake = 0.0
        self._recent: Deque[Tuple[float, float, float]] = deque()

    def feed(self, stamp: float, rate: Triple, force: Triple) -> None:
        """Отсчёт IMU в его осях: угловая скорость, рад/с, и ускорение, м/с²; ``stamp`` - его время, с."""
        gap = math.inf if self._at is None else stamp - self._at
        if gap <= 0.0:
            return
        ahead, aside, rise = (_dot(axis, force) for axis in (self._forward, self._left, self._up))
        plumb = (math.atan2(-ahead, rise), math.atan2(aside, rise))
        steady = abs(math.hypot(ahead, aside, rise) - G) < JERK
        turn = (_dot(self._left, rate), _dot(self._forward, rate))
        if gap > GAP_S:
            if not steady:
                return
            if self._at is None:
                self._level = plumb
            self._angle, self._rate, self._shake = plumb, turn, 0.0
            self._recent.clear()
        else:
            self._age += gap
            self._angle = (self._angle[0] + turn[0] * gap, self._angle[1] + turn[1] * gap)
            if steady:
                self._angle = _pull(self._angle, plumb, gap / min(PLUMB_S, self._age))
            jolt = (turn[0] - self._rate[0]) ** 2 + (turn[1] - self._rate[1]) ** 2
            self._shake += (jolt - self._shake) * gap
            self._rate = _pull(self._rate, turn, gap)
            if self._age < START_S:
                self._level = _pull(self._level, self._angle, gap / START_LEVEL_S)
            elif self._shake > STILL_RATE**2:
                self._level = _pull(self._level, self._angle, gap / LEVEL_S)
        self._at = stamp
        self._recent.append((stamp, self._angle[0] - self._level[0], self._angle[1] - self._level[1]))
        while self._recent[0][0] < stamp - KEEP_S:
            self._recent.popleft()

    def towards(self, azimuths: np.ndarray, since: float) -> Optional[np.ndarray]:
        """Наибольший с момента ``since`` уклон корпуса вниз в каждую сторону ``azimuths``, рад.

        Азимут - на корпусе: 0 - вперёд, плюс - влево. Уклон меньше нуля - этот край приподнят. ``None`` - отсчётов с
        ``since`` нет (IMU молчит или отстал) или корпус «ровно» лежит на боку (перепутаны оси)."""
        recent = [row[1:] for row in self._recent if row[0] >= since]
        if not recent or math.hypot(*self._level) > MOST_LEVEL:
            return None
        pitch, roll = np.array(recent).T
        return (np.outer(pitch, np.cos(azimuths)) - np.outer(roll, np.sin(azimuths))).max(axis=0)


def _dot(axis: Triple, vector: Triple) -> float:
    return axis[0] * vector[0] + axis[1] * vector[1] + axis[2] * vector[2]


def _pull(value: Tuple[float, float], target: Tuple[float, float], share: float) -> Tuple[float, float]:
    """Сдвинуть пару углов к цели на долю ``share`` остатка."""
    return value[0] + (target[0] - value[0]) * share, value[1] + (target[1] - value[1]) * share


class ImuTilt:
    """:class:`HullTilt` по сообщениям ROS: ``learn`` - ``/tf_static``, ``hear`` - ``sensor_msgs/Imu``.

    Подписки заводит узел: одному сообщения дешевле брать из очереди пачкой, другому - по одному. Как IMU стоит на
    корпусе, известно из URDF; пока цепочки ``base_link`` ← кадр IMU нет, наклона тоже нет. Поза берётся один раз:
    камеру на ходу не переставляют.
    """

    def __init__(
        self, base_frame: str = "base_link", lookup: Optional[Callable[[str, str, float], Any]] = None
    ) -> None:
        self._base_frame = base_frame
        self._tilt: Optional[HullTilt] = None
        self._buffer = None
        if lookup is None:
            import tf2_ros  # noqa: PLC0415 - лениво: расчёт и тесты живут без ROS

            self._buffer = tf2_ros.Buffer()
            lookup = Tf2Lookup(self._buffer).latest
        self._lookup = lookup

    def learn(self, message: Any) -> None:
        """Звенья из ``/tf_static``."""
        for transform in message.transforms:
            self._buffer.set_transform_static(transform, "hull_tilt")

    def hear(self, message: Any) -> None:
        """Отсчёт IMU."""
        if self._tilt is None:
            self._tilt = self._placed(message.header.frame_id)
        if self._tilt is not None:
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            rate, force = message.angular_velocity, message.linear_acceleration
            self._tilt.feed(stamp, (rate.x, rate.y, rate.z), (force.x, force.y, force.z))

    def towards(self, azimuths: np.ndarray, since: float) -> Optional[np.ndarray]:
        """См. :meth:`HullTilt.towards`; ``None`` - и пока неизвестно, как стоит IMU."""
        return None if self._tilt is None else self._tilt.towards(azimuths, since)

    def _placed(self, frame: str) -> Optional[HullTilt]:
        try:
            pose = self._lookup(self._base_frame, frame, 0.0)
        except (NoTransform, TransformStale):
            return None
        origin = np.array(pose.translation)
        return HullTilt((np.array([pose.apply(axis) for axis in np.eye(3)]) - origin).T)
