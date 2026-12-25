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
(``floor_limits``): цель не ближе, чем зона достала бы до пола при клевке ``FLOOR_TILT_RAD``, — пол.

Расчёт один на двоих: в симуляторе расстояния зон даёт Gazebo (``rob_box_sim.tof_cloud``), на роботе — плата датчиков
(``rob_box_perception.tof_clouds``). Порядок зон здесь: строки снизу вверх, в строке — справа налево. Оси кадра
датчика: X — ось датчика, Y — влево, Z — вверх. Почему датчики стоят так —
docs/research/2026-12-22-low-obstacles-tof.md. ROS импортируется только в ``cloud_message``.
"""

from __future__ import annotations

import array
import math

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
#: Зон на сторону и угол одной зоны, рад: поле 45° из восьми.
ZONES = 8
ZONE_RAD = math.radians(45.0 / ZONES)
#: Клевок корпуса, при котором пол ещё считается полом, рад, и плечо датчика от оси клевка, м: датчик при нём
#: опускается. Допуск больше — теряются низкие предметы, меньше — порог или торможение рисуют стену перед роботом.
FLOOR_TILT_RAD = math.radians(2.0)
TILT_LEVER_M = 0.46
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

    ``height`` — датчик над полом, м; ``pitch`` — его наклон вниз, рад; ``tilt`` — клевок корпуса, рад."""
    half = ZONE_RAD / 2
    down = []
    for elevation in (-half, 0.0, half):
        for azimuth in (-half, 0.0, half):
            ray = zone_directions(elevation, azimuth)
            down.append(np.arcsin(math.sin(pitch) * ray[:, 0] - math.cos(pitch) * ray[:, 2]))
    steepest = np.max(down, axis=0) + tilt
    lowered = height - TILT_LEVER_M * math.tan(tilt)
    with np.errstate(divide="ignore"):
        return np.where(steepest > 0, lowered / np.sin(np.maximum(steepest, 0.0)), np.inf)


def split(distances: np.ndarray, reach: float, floor: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Препятствия не дальше ``reach`` и концы лучей, м, в кадре датчика; ``floor`` — ``floor_limits``."""
    directions = zone_directions()
    known = ~np.isnan(distances)
    seen = known & (distances <= reach) & (distances < floor)
    ends = np.minimum(distances[known], reach)
    return directions[seen] * distances[seen, None], directions[known] * ends[:, None]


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
