"""Дальномеры у пола для сторожа близости: то, чего лидар не видит (#6972).

Лидар смотрит на 0.56 м от пола, и ящик, ботинок или порог для сторожа не существуют. Дальномеры отдают препятствия
облаком ``/tof/points`` (``rob_box_nav_common.tof_zones``); здесь они становятся точками ``base_footprint`` — такими
же, как точки скана, и решает по ним тот же ``proximity.assess``.

Одного последнего кадра мало. Между двумя датчиками одной стороны у самого корпуса клин, которого не видит ни один:
ящик в 10 см посередине виден не ближе 0.4 м, ножка в 3 см — не ближе 0.5, а стоп — с 0.20. Поэтому точка, ушедшая из
поля датчиков, помнится ещё ``KEEP_S``, у медленного робота — дольше, а пока стоп держится — не стареет: иначе робот
постоял бы у ящика и поехал на него. Где датчик видит сейчас, верим ему: точки в его поле заменяет каждый новый кадр.
Кадров пять в секунду, до сторожа они идут ещё 0.1–0.3 с; всё это время точки едут по колёсной одометрии.

Человек, прошедший вплотную, оставил бы в клине след ботинка, и робот стоял бы, пока держится команда. Но голень над
ботинком видна лидару: ушла она — через секунду забывается и точка при ней.

Преграду, которую видит и лидар, берём от лидара: он точнее. У зоны дальномера на полуметре ±2.5 см вбок, и косяк, мимо
которого робот проходит в 9 см, выходил бы ближе порога стопа — робот вставал бы в дверях.

Плата молчит или отстала — новых точек нет, зона остаётся по лидару; в журнал это пишется один раз на перемену.
"""

from __future__ import annotations

import math
from typing import Any, Dict, Iterable, List, Optional, Sequence, Set, Tuple

import numpy as np

from sensor_msgs.msg import PointCloud2

from rob_box_nav_common import tof_zones as zones
from rob_box_nav_common.tf_lookup import NoTransform, RigidTransform, Tf2Lookup, TransformStale

from rob_box_teleop.proximity import Body

#: Сколько помнится точка, ушедшая из поля датчиков, с. Дольше нельзя: убежавший кот держал бы стоп зря.
KEEP_S = 3.0
#: На этом ходу, м/с, и быстрее срок идёт по часам, медленнее — по пути: узкий предмет посередине уходит из поля в
#: полуметре от корпуса, и на 0.05 м/с до него ещё десять секунд. Стоящий робот помнит вдесятеро дольше.
KEEP_SPEED = 0.2
STANDING_RATE = 0.1
#: Сколько от оси разворота до точки в клине, м: поворот сдвигает её как ход.
WEDGE_ARM_M = 0.5
#: Точка ближе этого к точке скана — ступня при голени, м. Носок выступает на 0.20, и ещё на столько голень на
#: высоте лидара уходит от стоящей ступни за шаг.
LEG_M = 0.45
#: Столько лидар не видит голени — человек ушёл, с.
LEFT_S = 1.0
#: Кадр старше этого не берётся, с; за столько же без свежего кадра датчик считается замолчавшим. Пять кадров подряд:
#: при полусекунде рядовая задержка кадра мигала бы в журнале.
STALE_S = 1.0
#: Ближе этого к точке скана точка дальномера — та же преграда, м: полширины зоны на пределе дальности (6 см) и то,
#: что робот проехал между кадром датчика и сканом.
LIDAR_SEES_M = 0.10
#: Ближе этого к новой точке прежняя — она же, м. Без замены предмет на самом краю поля копился бы в памяти, пока
#: держится стоп: дрожь одометрии выносит его точку из поля, а следующий кадр ставит снова.
SAME_M = 0.01
#: Оси крайних зон, рад от оси датчика: дальше от оси кадр о точке не говорит. Добавка — на округление float32.
VIEW_RAD = (zones.ZONES - 1) / 2 * zones.ZONE_RAD + 1e-4

#: Точки памяти — строки (x, y, z, сколько секунд назад её видел датчик, сколько секунд при ней нет голени);
#: ``nan`` в последней — голени при ней и не было.
AGE, ALONE = 3, 4
NO_ROWS = np.empty((0, 5))


def in_view(points: np.ndarray) -> np.ndarray:
    """Какие точки (в осях датчика) накрывает его кадр."""
    x, y, z = points.T
    return (np.abs(np.arctan2(y, x)) <= VIEW_RAD) & (np.abs(np.arctan2(z, np.hypot(x, y))) <= VIEW_RAD)


def nearest(points: np.ndarray, others: np.ndarray) -> np.ndarray:
    """Сколько от каждой точки до ближайшей из ``others``, м; ``inf`` — их нет."""
    squares = sum((here[:, None] - there) ** 2 for here, there in zip(points.T, others.T))
    return np.sqrt(squares.min(axis=1, initial=math.inf))


def remembered(rows: np.ndarray) -> np.ndarray:
    """Какие строки памяти ещё в силе: срок не вышел, и голень от точки не ушла."""
    return (rows[:, AGE] <= KEEP_S) & ~(rows[:, ALONE] > LEFT_S)


class FloorMemory:
    """Точки у пола в ``base_footprint``: последний кадр каждого датчика и то, что из поля датчиков уже ушло.

    ``axis_x`` — где на продольной оси корпуса ось разворота (``proximity.Body.rotation_center_x``), м.
    """

    def __init__(self, axis_x: float) -> None:
        self._axis_x = axis_x
        self._vel = (0.0, 0.0)
        self._frames: Dict[str, np.ndarray] = {}
        self._gone = NO_ROWS

    def advance(self, elapsed: float, vel: Tuple[float, float], holding: bool, scan: np.ndarray) -> None:
        """Прошло ``elapsed`` с на скорости ``vel`` (м/с, рад/с). ``holding`` — стоп держится, точки не стареют."""
        self._vel = vel
        moving = (abs(vel[0]) + WEDGE_ARM_M * abs(vel[1])) / KEEP_SPEED
        older = 0.0 if holding else elapsed * min(1.0, max(STANDING_RATE, moving))
        for rows in (self._gone, *self._frames.values()):
            rows[:, :3] = self._after(rows[:, :3], elapsed)
            rows[:, AGE] += older
            feet = ~np.isnan(rows[:, ALONE])
            rows[feet, ALONE] = (rows[feet, ALONE] + elapsed) * (nearest(rows[feet, :2], scan) > LEG_M)

    def put(self, sensor: str, pose: RigidTransform, points: np.ndarray, late: float, scan: np.ndarray) -> None:
        """Кадр датчика, снятый ``late`` с назад.

        ``points`` — препятствия в осях датчика, ``pose`` — где он на корпусе, ``scan`` — точки лидара ``(n, 2)``.
        """
        offset = np.array(pose.translation)
        axes = np.array([pose.apply(axis) for axis in np.eye(3)]) - offset
        placed = self._after(points @ axes + offset, late)
        to_scan = nearest(placed[:, :2], scan)
        rows = np.column_stack((placed, np.full(len(placed), late), np.where(to_scan > LEG_M, math.nan, 0.0)))
        rows = rows[(placed[:, 2] >= zones.LOWEST_OBSTACLE_M) & (to_scan > LIDAR_SEES_M)]
        known = np.vstack((self._gone, self._frames.get(sensor, NO_ROWS)))
        seen = in_view((self._after(known[:, :3], -late) - offset) @ axes.T)
        self._gone = known[~seen & remembered(known) & (nearest(known[:, :3], rows[:, :3]) > SAME_M)]
        self._frames[sensor] = rows

    def points(self) -> np.ndarray:
        """``(n, 3)`` — всё, что ещё помнится."""
        rows = np.vstack((self._gone, *self._frames.values()))
        return rows[remembered(rows), :3]

    def _after(self, points: np.ndarray, elapsed: float) -> np.ndarray:
        """Где точки ``(n, 3)`` окажутся через ``elapsed`` с хода; ``elapsed`` < 0 — где они были."""
        path, turn = self._vel[0] * elapsed, self._vel[1] * elapsed
        axis = (self._axis_x + path * math.cos(turn / 2), path * math.sin(turn / 2))
        turned = np.array([[math.cos(turn), -math.sin(turn)], [math.sin(turn), math.cos(turn)]])
        return np.column_stack(((points[:, :2] - axis) @ turned + (self._axis_x, 0.0), points[:, 2]))


class FloorRangefinders:
    """Дальномеры сторожа: подписка на облако, позы датчиков из ``/tf_static``, точки на такт."""

    def __init__(self, node: Any, sensors: Sequence[str], base_frame: str, body: Body) -> None:
        import tf2_ros  # noqa: PLC0415 - TF нужен только живой ноде

        self._node = node
        self._base_frame = base_frame
        self._body = body
        self._tf = tf2_ros.Buffer()
        self._poses: Dict[str, RigidTransform] = {}
        self._memory = FloorMemory(body.rotation_center_x)
        self._arrived: Dict[str, Any] = {}
        self._at = math.inf
        self._points = np.empty((0, 3))
        self._sensors = [zones.FRAME_PREFIX + sensor for sensor in sensors]
        self._heard: Set[str] = set(self._sensors)
        self._heard_since = -math.inf
        self._silent: List[str] = []
        node.create_subscription(PointCloud2, zones.POINTS_TOPIC, self._on_cloud, 10)

    def learn(self, transforms: Iterable[Any]) -> None:
        """Звенья из ``/tf_static``. URDF на роботе могли собрать заново — позы датчиков возьмутся ещё раз."""
        for transform in transforms:
            self._tf.set_transform_static(transform, "proximity_guard")
        self._poses.clear()

    def near(self, now: float, vel: Tuple[float, float], holding: bool, scan: np.ndarray) -> np.ndarray:
        """Точки ``(n, 2)`` на такт ``now``; кадры, пришедшие с прошлого такта, уже в них."""
        scan = self._outside(scan)
        self._memory.advance(max(0.0, now - self._at), vel, holding, scan)
        self._at = now
        for frame, cloud in self._arrived.items():
            late = max(0.0, now - cloud.header.stamp.sec - cloud.header.stamp.nanosec * 1e-9)
            if late > STALE_S:
                continue
            self._heard.add(frame)
            pose = self._pose(frame)
            if pose is not None:
                self._memory.put(frame, pose, zones.read_points(cloud), late, scan)
        self._arrived.clear()
        self._tell_silent(now)
        self._points = self._memory.points()
        return self._points[:, :2]

    @property
    def heights(self) -> np.ndarray:
        """На какой высоте точки последнего ``near``, м, в том же порядке."""
        return self._points[:, 2]

    def saw(self, point: Tuple[float, float]) -> bool:
        """Эта точка последнего ``near`` — от дальномеров, лидар её не видит."""
        return bool((self._points[:, :2] == point).all(axis=1).any())

    def _on_cloud(self, cloud: Any) -> None:
        self._arrived[cloud.header.frame_id] = cloud

    def _outside(self, scan: np.ndarray) -> np.ndarray:
        """Скан без точек на самом корпусе: сторож их не считает, и ящик у бампера они заслонять не должны."""
        x, y = scan.T
        body = self._body
        return scan[(x < body.x_min) | (x > body.x_max) | (y < body.y_min) | (y > body.y_max)]

    def _tell_silent(self, now: float) -> None:
        """Раз в ``STALE_S`` — кто за это время не дал свежего кадра; в журнал — только перемена."""
        if 0.0 <= now - self._heard_since < STALE_S:
            return
        silent = [frame for frame in self._sensors if frame not in self._heard]
        self._heard.clear()
        self._heard_since = now
        if silent == self._silent:
            return
        self._silent = silent
        if silent:
            self._node.get_logger().warning(
                f"🛡️ дальномеры у пола молчат или отстают: {', '.join(silent)} — там зона только по лидару"
            )
        else:
            self._node.get_logger().info("🛡️ дальномеры у пола снова идут все")

    def _pose(self, frame: str) -> Optional[RigidTransform]:
        if frame not in self._poses:
            try:
                self._poses[frame] = Tf2Lookup(self._tf).latest(self._base_frame, frame, 0.0)
            except (NoTransform, TransformStale) as exc:
                self._node.get_logger().warning(
                    f"🛡️ дальномер {frame}: нет TF до {self._base_frame}, его точки не берутся ({exc})",
                    throttle_duration_sec=5.0,
                )
        return self._poses.get(frame)


def connect(node: Any, setting: str, base_frame: str, body: Body) -> Optional[FloorRangefinders]:
    """Дальномеры по значению ``TOF_SENSORS``; выключены или значение незнакомо — ``None``, сторож живёт на лидаре."""
    try:
        sensors = zones.sensors_of(setting)
    except ValueError as exc:
        node.get_logger().error(f"🛡️ {exc} — дальномеры у пола не подключены, зона только по лидару")
        return None
    if not sensors:
        node.get_logger().info("🛡️ дальномеры у пола выключены (TOF_SENSORS): всё ниже луча лидара сторож не видит")
        return None
    node.get_logger().info(f"🛡️ дальномеры у пола: {', '.join(sensors)} — {zones.POINTS_TOPIC}")
    return FloorRangefinders(node, sensors, base_frame, body)
