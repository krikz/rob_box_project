"""Локальный костмап и локальная траектория Nav2 → слои на полу мостика (issue #5660).

Что это. Оператор на мостике видит карту rtabmap, лидар и глобальный путь, но не видит того, чем робот руководствуется
в ближайшие секунды: какие клетки он считает занятыми и раздутыми и куда его ведёт контроллер. Обе вещи Nav2 уже
публикует:

* ``/local_costmap/costmap`` (``nav_msgs/OccupancyGrid``) — окно 5×5 м вокруг робота, 100×100 клеток по 0,05 м,
  2 раза в секунду. Цена клетки — как её отдаёт ``Costmap2DPublisher``: 0 — свободно, 1…98 — раздутие, 99 — робот
  задевает, 100 — препятствие, −1 — неизвестно;
* ``/local_plan`` (``nav_msgs/Path``) — траектория, выбранная контроллером DWB на этом такте.

Почему дёшево. Кадр костмапа — 10 КБ, на мостик уходит не чаще раза в секунду; траектория — несколько десятков
точек не чаще пяти раз в секунду. Узлы Nav2 от этого не делают ничего нового. Подписка на темы робота держится,
только пока слой смотрит хоть один клиент (``streams/ros_demand.py``): слой выключен — через шлюз площадки он не идёт.

Кадр. Обе темы — в кадре локального костмапа (``odom``). Мостик эгоцентричный: клиент кладёт всё относительно
робота, поэтому в каждом кадре едет поза робота в том же кадре.

Откуда поза. Из контура корпуса ``/local_costmap/published_footprint`` (``geometry_msgs/PolygonStamped``): его
публикует тот же узел костмапа, в том же кадре, 5 раз в секунду — четыре угла корпуса, уже повёрнутые по курсу.
Одометрия для этого не годится: на роботе ``/odom`` издаёт ``icp_odometry`` в кадре ``icp_odom``, а костмап лежит
в ``odom`` (замер 13.12.2026: робот в (0,52; 0,10) по одометрии и в (0,00; 0,00) в кадре костмапа). Первая версия
брала позу из ``/odom`` — в симуляторе кадры совпадали, на роботе слой не рисовался вовсе. Одометрия осталась
запасным источником: если контура нет, а её кадр совпал с кадром слоя. Нет ни того, ни другого — позы в кадре нет,
и клиент слой не рисует: положить его некуда.

Подписка на контур — служебная (``LOCAL_POSE_DEMAND``): держится, пока смотрят хоть один из двух слоёв.

Формат (MessagePack map):

``costmap_local``::

    {frame: str, res: float, w: int, h: int, ox: float, oy: float, cells: bin,
     rx: float|nil, ry: float|nil, ryaw: float|nil, ts_ms: int}

``cells`` — ``w·h`` байт построчно от нижнего левого угла (``ox``, ``oy``): 0…100 — цена, 255 — неизвестно.

``nav_local_path``::

    {frame: str, n: int, xy: bin, rx: float|nil, ry: float|nil, ryaw: float|nil, ts_ms: int}

``xy`` — как у ``nav_path``: ``n`` пар little-endian float32. Пустого кадра «траектория погасла» нет: контроллер
просто перестаёт публиковать, и клиент гасит линию, не получив нового кадра за секунду.
"""

from __future__ import annotations

import math
import struct
import time
from typing import Any, Callable, Optional, Sequence

from .nav_path import NavPathThrottle, Point, decimate_path, path_msg_points

#: Костмап на мостик — не чаще раза в столько секунд (Nav2 публикует 2 раза в секунду).
COSTMAP_MIN_PERIOD_S: float = 1.0
#: Траектория контроллера — не чаще пяти раз в секунду.
LOCAL_PATH_MIN_PERIOD_S: float = 0.2
#: Сторона решётки, клеток: больше — не локальный костмап, а что-то чужое; в канал не пускаем.
COSTMAP_MAX_SIDE: int = 256
#: Точек траектории в кадре после прореживания.
LOCAL_PATH_MAX_POINTS: int = 60
#: Неизвестная клетка в ``cells`` (в OccupancyGrid это −1).
COST_UNKNOWN: int = 255
#: Потоки, которым нужна поза робота в кадре костмапа.
LOCAL_LAYER_STREAMS: tuple[str, ...] = ("costmap_local", "nav_local_path")
#: Ключ служебной подписки на контур корпуса. Не поток каталога: клиенты на него не подписываются.
LOCAL_POSE_DEMAND: str = "local_nav_pose"
#: Поза из контура старше — не годится: контур идёт 5 раз в секунду, две секунды тишины — костмап стоит.
FOOTPRINT_MAX_AGE_S: float = 2.0

Pose = tuple[float, float, float]


def footprint_pose(msg: Any) -> Optional[tuple[str, Pose]]:
    """Контур корпуса (``PolygonStamped``) → (кадр, (x, y, yaw)). ``None`` — контур не прямоугольник из 4 углов.

    Порядок углов — как в параметре ``footprint`` Nav2 (``nav2_params.yaml``): два передних, затем два задних.
    Положение — центр прямоугольника (у нашего робота он смещён от ``base_footprint`` на 1,4 мм вперёд), курс —
    от середины задней кромки к середине передней. Порядок углов в конфиге сторожит тест.
    """
    try:
        frame = str(msg.header.frame_id or "")
        corners = [(float(point.x), float(point.y)) for point in msg.polygon.points]
    except (AttributeError, TypeError, ValueError):
        return None
    if len(corners) != 4 or not all(math.isfinite(value) for corner in corners for value in corner):
        return None
    front_x = (corners[0][0] + corners[1][0]) / 2.0
    front_y = (corners[0][1] + corners[1][1]) / 2.0
    rear_x = (corners[2][0] + corners[3][0]) / 2.0
    rear_y = (corners[2][1] + corners[3][1]) / 2.0
    if math.hypot(front_x - rear_x, front_y - rear_y) < 1e-6:
        return None
    yaw = math.atan2(front_y - rear_y, front_x - rear_x)
    return frame, ((front_x + rear_x) / 2.0, (front_y + rear_y) / 2.0, yaw)


def local_layers_demand(has_subscribers: Callable[[str], bool]) -> Callable[[str], bool]:
    """Спрос для ``DemandDrivenSubscriptions``: контур корпуса нужен, пока смотрят хоть один местный слой."""

    def has_demand(ui_name: str) -> bool:
        if ui_name == LOCAL_POSE_DEMAND:
            return any(has_subscribers(name) for name in LOCAL_LAYER_STREAMS)
        return has_subscribers(ui_name)

    return has_demand


def odometry_pose(msg: Any) -> Optional[tuple[str, Pose]]:
    """``nav_msgs/Odometry`` → (кадр, (x, y, yaw)). ``None`` — сообщения нет или оно битое."""
    if msg is None:
        return None
    try:
        frame = str(msg.header.frame_id or "")
        position = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        pose = (float(position.x), float(position.y), float(yaw))
    except (AttributeError, TypeError, ValueError):
        return None
    if not all(math.isfinite(value) for value in pose):
        return None
    return frame, pose


def pose_in_frame(odometry: Optional[tuple[str, Pose]], frame: str) -> Optional[Pose]:
    """Поза робота в кадре ``frame``: только если одометрия в том же кадре."""
    if odometry is None or not frame or odometry[0].lstrip("/") != frame.lstrip("/"):
        return None
    return odometry[1]


def grid_fits(width: int, height: int, cell_count: int) -> bool:
    """Решётка — локальный костмап: стороны в пределах ``COSTMAP_MAX_SIDE`` и клеток ровно ``width·height``."""
    return 0 < width <= COSTMAP_MAX_SIDE and 0 < height <= COSTMAP_MAX_SIDE and cell_count == width * height


def costmap_cells(data: Any, width: int, height: int) -> Optional[bytes]:
    """``OccupancyGrid.data`` → ``width·height`` байт: 0…100 — цена, 255 — неизвестно (−1).

    ``None`` — размер не сходится с решёткой или решётка больше ``COSTMAP_MAX_SIDE``.
    """
    if not grid_fits(width, height, len(data)):
        return None
    # array('b') из rclpy: байты int8 как есть, −1 становится 255.
    to_bytes = getattr(data, "tobytes", None)
    if callable(to_bytes):
        raw = to_bytes()
        if len(raw) == width * height:
            return bytes(raw)
    return bytes(int(value) & 0xFF for value in data)


def _pose_fields(pose: Optional[Pose]) -> dict[str, Optional[float]]:
    rx, ry, ryaw = pose if pose is not None else (None, None, None)
    return {"rx": rx, "ry": ry, "ryaw": ryaw}


def encode_costmap_local(
    *,
    frame: str,
    resolution: float,
    width: int,
    height: int,
    origin_x: float,
    origin_y: float,
    cells: bytes,
    robot: Optional[Pose],
    ts_ms: int,
) -> bytes:
    """Собрать кадр ``costmap_local`` (MessagePack, см. шапку модуля)."""
    import msgpack  # локальный импорт — как в streams/occupancy.py

    return msgpack.packb(
        {
            "frame": str(frame),
            "res": float(resolution),
            "w": int(width),
            "h": int(height),
            "ox": float(origin_x),
            "oy": float(origin_y),
            "cells": bytes(cells),
            **_pose_fields(robot),
            "ts_ms": int(ts_ms),
        },
        use_bin_type=True,
    )


def encode_local_path(*, frame: str, points: Sequence[Point], robot: Optional[Pose], ts_ms: int) -> bytes:
    """Собрать кадр ``nav_local_path`` (MessagePack, см. шапку модуля)."""
    import msgpack

    flat: list[float] = []
    for x, y in points:
        flat.append(float(x))
        flat.append(float(y))
    return msgpack.packb(
        {
            "frame": str(frame),
            "n": len(points),
            "xy": struct.pack(f"<{len(flat)}f", *flat),
            **_pose_fields(robot),
            "ts_ms": int(ts_ms),
        },
        use_bin_type=True,
    )


class LocalNavStreams:
    """Два слоя местной навигации: темы Nav2 → кадры ``costmap_local`` и ``nav_local_path``.

    ``publish_frame(ui_name, payload)`` — отправка клиентам, подписанным на поток. Поза робота в кадре слоя — из
    контура корпуса (``on_footprint``); ``latest_odometry()`` — последнее сообщение ``/odom`` (или ``None``), запасной
    источник, если его кадр совпал с кадром слоя.
    """

    def __init__(
        self,
        publish_frame: Callable[[str, bytes], None],
        latest_odometry: Callable[[], Any],
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._publish_frame = publish_frame
        self._latest_odometry = latest_odometry
        self._clock = clock
        self._costmap_throttle = NavPathThrottle(COSTMAP_MIN_PERIOD_S)
        self._path_throttle = NavPathThrottle(LOCAL_PATH_MIN_PERIOD_S)
        #: Последняя поза из контура корпуса: ((кадр, поза), когда пришла).
        self._footprint: Optional[tuple[tuple[str, Pose], float]] = None

    def on_footprint(self, msg: Any) -> None:
        """ROS ``/local_costmap/published_footprint`` → поза робота в кадре костмапа."""
        pose = footprint_pose(msg)
        if pose is not None:
            self._footprint = (pose, self._clock())

    def robot_pose(self, frame: str) -> Optional[Pose]:
        """Поза робота в кадре ``frame``: свежий контур корпуса, иначе одометрия в том же кадре, иначе ``None``."""
        footprint = self._footprint
        if footprint is not None and self._clock() - footprint[1] <= FOOTPRINT_MAX_AGE_S:
            pose = pose_in_frame(footprint[0], frame)
            if pose is not None:
                return pose
        return pose_in_frame(odometry_pose(self._latest_odometry()), frame)

    def on_costmap(self, msg: Any) -> None:
        """ROS ``/local_costmap/costmap`` → ``costmap_local``, не чаще раза в секунду."""
        info = msg.info
        width = int(info.width)
        height = int(info.height)
        # Порядок важен: чужая решётка не тратит период, а свою перекладываем в байты, только когда кадр уйдёт.
        if not grid_fits(width, height, len(msg.data)):
            return
        if not self._costmap_throttle.admit(self._clock()):
            return
        cells = costmap_cells(msg.data, width, height)
        if cells is None:
            return
        frame = str(msg.header.frame_id or "")
        self._publish_frame(
            "costmap_local",
            encode_costmap_local(
                frame=frame,
                resolution=float(info.resolution),
                width=width,
                height=height,
                origin_x=float(info.origin.position.x),
                origin_y=float(info.origin.position.y),
                cells=cells,
                robot=self.robot_pose(frame),
                ts_ms=int(time.time() * 1000),
            ),
        )

    def on_local_plan(self, msg: Any) -> None:
        """ROS ``/local_plan`` → ``nav_local_path``, не чаще пяти раз в секунду, не больше 60 точек."""
        frame, points = path_msg_points(msg)
        if len(points) < 2:
            return
        if not self._path_throttle.admit(self._clock()):
            return
        self._publish_frame(
            "nav_local_path",
            encode_local_path(
                frame=frame,
                points=decimate_path(points, LOCAL_PATH_MAX_POINTS),
                robot=self.robot_pose(frame),
                ts_ms=int(time.time() * 1000),
            ),
        )
