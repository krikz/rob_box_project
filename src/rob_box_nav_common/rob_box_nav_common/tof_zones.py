"""Дальномеры у пола: расстояния зон → «здесь препятствие» и «досюда свободно» (#6972).

Датчик 8×8 зон видит то, что ниже плоскости лидара (0.56 м). Читают его карты Nav2 и сторож близости. Точка есть
только там, где луч во что-то упёрся, а стереть с карты ушедшее препятствие может лишь луч, который прошёл
насквозь. Одного облака целей поэтому мало, облаков два, оба в кадре датчика (``header.frame_id`` =
``tof_<имя>``), все датчики — одной темой:

* ``/tof/points`` — препятствия: по точке на зону, где цель есть и это не пол;
* ``/tof/clear`` — концы лучей: до цели (и до пола тоже), а где цели нет — до предела дальности.

Зона без данных (``nan``: цель ближе минимума датчика, измерение негодно) не идёт ни туда, ни туда: стирать по ней
нельзя. Зона без цели (``inf``) чистит до предела. Пустое облако целей публикуется — это «препятствий нет», а не
молчание датчика.

Зона — конус 5.6°, а не луч, и расстояние у неё одно. Пол под острым углом датчик видит по ближнему краю зоны, там
сигнал сильнее. Точка ставится на ось зоны, поэтому пол «всплывает» — до 6 см у ровно стоящего робота, до 8 см при
клевке на 2°. Порогом высоты такое не отрезать, не потеряв низкие предметы. Пол вычитается по зонам
(``floor_limits``): цель не ближе, чем зона достала бы до пола при клевке ``FLOOR_TILT_RAD``, — пол. Порог в двери
наклоняет корпус на 3–4°: тогда допуск отсчитывается от наклона, который показывает гироскоп. Это и отсев шума —
``FloorFilter``: ему отдают кадры по одному.

Расчёт один на двоих: в симуляторе расстояния зон даёт Gazebo (``rob_box_sim.tof_cloud``), на роботе — плата датчиков
(``rob_box_perception.tof_clouds``). Порядок зон здесь: строки снизу вверх, в строке — справа налево. Оси кадра
датчика: X — ось датчика, Y — влево, Z — вверх. Почему датчики стоят так —
docs/research/2026-12-22-low-obstacles-tof.md. ROS импортируется только в ``cloud_message``.
"""

from __future__ import annotations

import array
import math
from typing import Any, Optional

import numpy as np

POINTS_TOPIC = "/tof/points"
CLEAR_TOPIC = "/tof/clear"
#: Кадр датчика — это и имя его звена в rob_box.xacro.
FRAME_PREFIX = "tof_"
#: Места датчиков в порядке портов платы. TOF_SENSORS (в симе SIM_TOF) говорит, сколько первых стоит: 2 — оба
#: спереди, 4 — ещё два сзади, 8 — ещё по два на борт.
SENSORS = (
    "front_left",
    "front_right",
    "rear_left",
    "rear_right",
    "left_front",
    "left_rear",
    "right_front",
    "right_rear",
)
#: Куда смотрит датчик на корпусе, рад, плюс — влево. Те же углы у звеньев датчиков в rob_box.xacro.
SENSOR_YAW = {
    name: {"front": 0.0, "rear": math.pi, "left": math.pi / 2, "right": -math.pi / 2}[name.split("_")[0]]
    for name in SENSORS
}
#: Зон на сторону и угол одной зоны, рад: поле 45° из восьми.
ZONES = 8
ZONE_RAD = math.radians(45.0 / ZONES)
#: Клевок корпуса, при котором пол ещё считается полом, рад, и плечо датчика от оси клевка, м: датчик при нём
#: опускается. Допуск больше — теряются низкие предметы, меньше — порог или торможение рисуют стену перед роботом.
FLOOR_TILT_RAD = math.radians(2.0)
TILT_LEVER_M = 0.46
#: Измеренный наклон меньше этого, рад, границу пола не двигает: столько набегает от уклона пола и смещений датчика,
#: а низкие предметы терять незачем.
LEAN_FROM_RAD = math.radians(1.0)
#: Больше этого наклона, рад, на полу не бывает: порог в 40 мм. Робота поднимают — пол тут ни при чём.
MOST_LEAN_RAD = math.radians(8.0)
#: Кадр говорит о последних стольких секундах: копится 0.2, дорога до узла — ещё около 0.1.
FRAME_SPAN_S = 0.35
#: Предел дальности, м (серая цель 17 % в темноте по паспорту ST), высота над полом, м, и наклон вниз, град. Те же
#: высота и наклон стоят у звеньев датчиков в rob_box.xacro.
DEFAULT_RANGE_M = 1.3
DEFAULT_HEIGHT_M = 0.15
DEFAULT_PITCH_DEG = 8.0
#: Ниже этого над полом — не препятствие, м: колесо переедет. То же число — min_obstacle_height в
#: docker/main/config/nav2/tof.yaml.
LOWEST_OBSTACLE_M = 0.05


def sensors_of(setting: str) -> tuple[str, ...]:
    """Датчики по значению ``TOF_SENSORS``; пусто и ``0`` — ни одного, незнакомое значение — ``ValueError``."""
    count = setting.strip() or "0"
    if count not in ("0", "2", "4", "8"):
        raise ValueError(f"TOF_SENSORS={setting}: бывает 0, 2, 4 или 8")
    return SENSORS[: int(count)]


def zone_directions(elevation_shift: float = 0.0, azimuth_shift: float = 0.0) -> np.ndarray:
    """Единичные направления центров зон в кадре датчика, ``(64, 3)``; сдвиг, рад, — к краю зоны."""
    centres = (np.arange(ZONES) - (ZONES - 1) / 2) * ZONE_RAD
    elevation, azimuth = np.meshgrid(centres + elevation_shift, centres + azimuth_shift, indexing="ij")
    axes = (np.cos(elevation) * np.cos(azimuth), np.cos(elevation) * np.sin(azimuth), np.sin(elevation))
    return np.stack(axes, axis=-1).reshape(-1, 3)


def floor_limits(height: float, pitch: float, tilt: float = FLOOR_TILT_RAD) -> np.ndarray:
    """С какого расстояния, м, цель зоны может быть полом; ``inf`` — зона пола не видит.

    ``height`` — датчик над полом, м; ``pitch`` — его наклон вниз, рад; ``tilt`` — клевок корпуса, рад: число или
    свой у каждой зоны."""
    half = ZONE_RAD / 2
    down = []
    for elevation in (-half, 0.0, half):
        for azimuth in (-half, 0.0, half):
            ray = zone_directions(elevation, azimuth)
            down.append(np.arcsin(math.sin(pitch) * ray[:, 0] - math.cos(pitch) * ray[:, 2]))
    steepest = np.max(down, axis=0) + tilt
    lowered = height - TILT_LEVER_M * np.tan(tilt)
    with np.errstate(divide="ignore"):
        return np.where(steepest > 0, lowered / np.sin(np.maximum(steepest, 0.0)), np.inf)


def split(distances: np.ndarray, reach: float, floor: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Препятствия не дальше ``reach`` и концы лучей, м, в кадре датчика; ``floor`` — ``floor_limits``."""
    directions = zone_directions()
    known = ~np.isnan(distances)
    seen = known & (distances <= reach) & (distances < floor)
    ends = np.minimum(distances[known], reach)
    return directions[seen] * distances[seen, None], directions[known] * ends[:, None]


class FloorFilter:
    """``split`` для потока кадров: помнит наклон корпуса и прошлый кадр каждого датчика.

    * **Пол на пороге.** У ровно стоящего робота граница пола одна, на пороге она сдвигается вслед за корпусом.
      ``tilt`` — ``hull_tilt.ImuTilt``; без него, и пока IMU молчит, корпус считается ровным.
    * **Одиночка — шум.** Зоне, у которой нет соседки с препятствием ни в этом кадре, ни в прошлом, верить рано:
      порог 20 мм вблизи даёт такую в одном кадре из пятнадцати, и робот вставал перед ним. Предмет от 7 см занимает
      не меньше двух зон или виден и в следующем кадре.
    """

    def __init__(self, height: float, pitch: float, reach: float = DEFAULT_RANGE_M, tilt: Optional[Any] = None) -> None:
        self._height, self._pitch, self._reach, self._tilt = height, pitch, reach, tilt
        self._level = floor_limits(height, pitch)
        ray = zone_directions()
        down = math.sin(pitch) * ray[:, 0] - math.cos(pitch) * ray[:, 2]
        #: Дальше этого точка зоны ниже ``LOWEST_OBSTACLE_M``: карты и сторож её не возьмут, и соседкой ей не быть.
        with np.errstate(divide="ignore"):
            self._low = np.where(down > 0, (height - LOWEST_OBSTACLE_M) / np.maximum(down, 0.0), np.inf)
        self._before: dict[str, np.ndarray] = {}
        #: Известен ли был наклон корпуса на последнем кадре.
        self.tilt_known = False

    def split(self, sensor: str, stamp: float, distances: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Препятствия и концы лучей кадра датчика ``sensor``; ``stamp`` — когда кадр пришёл, с."""
        limits = np.minimum(self._floor(sensor, stamp), self._low)
        seen = (distances <= self._reach) & (distances < limits)
        around = _around(seen)
        trusted = (around > 1) | self._before.get(sensor, np.zeros_like(seen))
        self._before[sensor] = around > 0
        return split(distances, self._reach, np.where(trusted, limits, 0.0))

    def _floor(self, sensor: str, stamp: float) -> np.ndarray:
        """Граница пола по наклону корпуса за время кадра."""
        if self._tilt is None:
            return self._level
        across = (np.arange(ZONES) - (ZONES - 1) / 2) * ZONE_RAD
        lean = self._tilt.towards(SENSOR_YAW[sensor] + np.tile(across, ZONES), stamp - FRAME_SPAN_S)
        self.tilt_known = lean is not None
        if lean is None or lean.max() <= LEAN_FROM_RAD:
            return self._level
        lean = np.where(lean > LEAN_FROM_RAD, np.minimum(lean, MOST_LEAN_RAD), 0.0)
        return floor_limits(self._height, self._pitch, FLOOR_TILT_RAD + lean)


def _around(seen: np.ndarray) -> np.ndarray:
    """Сколько зон из ``seen`` в квадрате 3×3 вокруг каждой, она сама — тоже."""
    grid = np.pad(seen.reshape(ZONES, ZONES), 1).astype(int)
    rows = grid[:-2] + grid[1:-1] + grid[2:]
    return (rows[:, :-2] + rows[:, 1:-1] + rows[:, 2:]).ravel()


def read_points(cloud) -> np.ndarray:
    """XYZ облака ``PointCloud2`` как ``(n, 3)``; шаг точки и смещения — из самого сообщения."""
    offsets = {field.name: field.offset for field in cloud.fields}
    layout = np.dtype(
        {
            "names": ["x", "y", "z"],
            "formats": ["<f4", "<f4", "<f4"],
            "offsets": [offsets["x"], offsets["y"], offsets["z"]],
            "itemsize": cloud.point_step,
        }
    )
    data = np.frombuffer(cloud.data, dtype=layout, count=cloud.width * cloud.height)
    return np.stack([data["x"], data["y"], data["z"]], axis=1).astype(np.float64)


def cloud_message(header, points: np.ndarray):
    """Точки ``(n, 3)`` как ``PointCloud2`` с кадром и временем из ``header``."""
    from sensor_msgs.msg import PointCloud2, PointField

    fields = [PointField(name=axis, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, axis in enumerate("xyz")]
    return PointCloud2(
        header=header,
        height=1,
        width=len(points),
        fields=fields,
        point_step=12,
        row_step=12 * len(points),
        data=array.array("B", points.astype("<f4").tobytes()),
        is_dense=True,
    )
