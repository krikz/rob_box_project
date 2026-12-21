#!/usr/bin/env python3
"""Глубина OAK-D и метки AprilTag против рулетки — сводка за N секунд одной командой (#6302, «На полу» п. 4).

Человек стоит перед роботом на отмеренном расстоянии, метка — в кадре; скрипт слушает:

* ``/perception/observations`` (``rob_box_perception_msgs/Observation``, публикуют vision-hailo и vision-face):
  ``distance_m`` детекций ``person`` и ``face`` с ``position_valid``, а невалидные — по ``position_status``;
* ``/tf`` (``tf2_msgs/TFMessage``): преобразования «кадр камеры → ``tag36h11:<id>``», которые публикует
  ``apriltag_ros`` в контейнере камеры, — расстояние до центра метки и её координаты в optical frame.

* ``/camera/camera/depth/image_rect_raw`` (16UC1, мм, выровнена к цвету) и ``/camera/camera/color/camera_info``:
  глубина стерео в окне вокруг центра каждой метки — сверка без рулетки и без человека. Поза метки считается по её
  размеру и матрице камеры, глубина — по базе стереопары: два независимых масштаба. Сошлись — верны оба; разошлись —
  неверно одно из двух: глубина (ступенчатая ``low_bandwidth``, не тот режим стерео) или размер метки в конфиге
  (робот 21.12.2026: метка 21 по позе в 1,41 м, по глубине и лидару — в 1,90 м; сторона метки выходит 0,160 м, а не
  0,119). Третий судья — рулетка или лидар. ``--no-tag-depth`` — не подписываться на глубину.

На выходе — медиана, p10/p90 и число замеров по каждому классу и каждой метке; с ``--truth`` — ошибка медианы
против рулетки; по каждой метке — строка «стерео» с разницей глубины и позы. Только чтение.

На Vision Pi (скрипт смонтирован в контейнер vision-hailo как ``/scripts``)::

    docker exec vision-hailo /ros_scripts/ros_tool.sh -t 40 python3 /scripts/tape_check.py --seconds 20 --truth 2.0

``distance_m`` — от оптического центра камеры до центра бокса (ADR-0138), не до носа робота: рулетку мерить от
камеры. Метка — расстояние до её центра (``tag36h11`` 0,119 м, ``apriltag_config.yaml``). В строке «стерео»
сравнивается не расстояние, а ``z`` — глубина вдоль оптической оси: так её хранит кадр глубины.
"""

from __future__ import annotations

import argparse
import math
import re
import sys
import time
from array import array
from collections import Counter, defaultdict, deque
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

#: Кадр метки у apriltag_ros: ``<семейство>:<id>``.
TAG_FRAME = re.compile(r"^(?P<family>tag\w+):(?P<id>\d+)$")
#: Сторона чёрного квадрата метки, м (``docker/vision/config/apriltag/apriltag_config.yaml``, ``size``).
TAG_SIZE_M = 0.119
#: Окно замера глубины — доля видимой стороны метки в каждую сторону от центра: окно целиком внутри метки.
TAG_WINDOW_SHARE = 0.25
#: Поза метки старше кадра глубины на столько секунд — метка ушла из кадра, замер не берём.
TAG_POSE_MAX_AGE_SEC = 0.5
#: Сколько последних поз каждой метки помнить (5 Гц — 10 с): кадр глубины ищет ближайшую по времени.
TAG_POSE_HISTORY = 50
#: Поза ближе этого к кадру глубины — тот же снимок: сводим сразу, не дожидаясь остальных поз.
TAG_POSE_SAME_SHOT_SEC = 0.05
#: Сколько кадров глубины ждут свою позу (5 Гц — 3 с, 1,8 МБ каждый): /tf и глубина приходят не в порядке снимков.
DEPTH_FRAMES_WAITING = 15
#: Окно, где глубина есть меньше чем в половине точек, — «дыра»: замер не берём, считаем отдельно.
MIN_VALID_SHARE = 0.5


@dataclass
class Series:
    """Замеры одного класса или одной метки."""

    values: List[float] = field(default_factory=list)
    invalid: Counter = field(default_factory=Counter)
    xyz: List[Sequence[float]] = field(default_factory=list)

    def add(self, value: float, xyz: Optional[Sequence[float]] = None) -> None:
        self.values.append(float(value))
        if xyz is not None:
            self.xyz.append(tuple(float(c) for c in xyz))


def percentile(values: Sequence[float], q: float) -> float:
    """Перцентиль с линейной интерполяцией (как ``numpy.percentile`` по умолчанию), без numpy."""
    if not values:
        return math.nan
    ordered = sorted(values)
    position = (len(ordered) - 1) * q / 100.0
    low = math.floor(position)
    high = math.ceil(position)
    if low == high:
        return ordered[int(position)]
    return ordered[low] + (ordered[high] - ordered[low]) * (position - low)


def tag_key(child_frame_id: str) -> Optional[str]:
    """``tag36h11:21`` → ``tag36h11:21``; чужие кадры (``base_link``, ``camera_link``) → None."""
    match = TAG_FRAME.match(child_frame_id.strip().lstrip("/"))
    return None if match is None else f"{match['family']}:{int(match['id'])}"


@dataclass
class TagDepth:
    """Глубина стерео в точке метки против ``z`` её позы."""

    tag_z: List[float] = field(default_factory=list)
    stereo_z: List[float] = field(default_factory=list)
    window_px: List[int] = field(default_factory=list)
    skipped: Counter = field(default_factory=Counter)

    def add(self, tag_z: float, stereo_z: float, window_px: int) -> None:
        self.tag_z.append(float(tag_z))
        self.stereo_z.append(float(stereo_z))
        self.window_px.append(int(window_px))


def project(k: Sequence[float], xyz: Sequence[float]) -> Optional[Tuple[float, float]]:
    """Точка optical frame → пиксель ``(u, v)`` по матрице ``K`` (9 чисел построчно); точка за камерой → None."""
    x, y, z = xyz
    if z <= 0.0:
        return None
    return (k[0] * x / z + k[2], k[4] * y / z + k[5])


def tag_window_half_px(fx: float, z: float, tag_size: float = TAG_SIZE_M, share: float = TAG_WINDOW_SHARE) -> int:
    """Половина стороны окна замера, точек: ``share`` видимой стороны метки, но не меньше 2."""
    return max(2, int(fx * tag_size / z * share))


def window_depths_m(
    data, width: int, height: int, step: int, u: float, v: float, half: int, big_endian: bool = False
) -> Optional[Tuple[List[float], int]]:
    """Глубина (м) в окне ``±half`` вокруг ``(u, v)`` кадра 16UC1 в миллиметрах.

    Возвращает ``(значения без нулей, точек в окне)``; ноль в кадре — «нет глубины». Окно, вышедшее за кадр, → None:
    обрезанное окно сместило бы замер с центра метки.
    """
    column, row = int(round(u)), int(round(v))
    left, right, top, bottom = column - half, column + half, row - half, row + half
    if left < 0 or top < 0 or right >= width or bottom >= height:
        return None
    view = memoryview(data)
    values: List[float] = []
    for line in range(top, bottom + 1):
        start = line * step + 2 * left
        chunk = array("H")
        chunk.frombytes(bytes(view[start : start + 2 * (right - left + 1)]))
        if big_endian != (sys.byteorder == "big"):
            chunk.byteswap()
        values.extend(value / 1000.0 for value in chunk if value)
    return values, (right - left + 1) * (bottom - top + 1)


def tag_depth_line(name: str, depth: TagDepth) -> str:
    """Строка «стерео»: ``z`` метки по позе, ``z`` по глубине, разница; пропуски кадров по причинам."""
    parts = [f"{name} стерео:"]
    if depth.stereo_z:
        tag_z = percentile(depth.tag_z, 50)
        stereo_z = percentile(depth.stereo_z, 50)
        delta = percentile([stereo - tag for stereo, tag in zip(depth.stereo_z, depth.tag_z)], 50)
        half = int(percentile(depth.window_px, 50))
        parts.append(
            f"n={len(depth.stereo_z)} z метки {tag_z:.3f} м, z глубины {stereo_z:.3f} м, "
            f"разница {delta:+.3f} м ({100.0 * delta / tag_z:+.1f} %), окно ±{half} точек"
        )
        # Поза метки пропорциональна её размеру из конфига: если права глубина, сторона метки — вот такая.
        parts.append(f"сторона метки по глубине {TAG_SIZE_M * stereo_z / tag_z:.3f} м (в конфиге {TAG_SIZE_M:g})")
    else:
        parts.append("замеров нет")
    if depth.skipped:
        parts.append("пропущено: " + ", ".join(f"{reason} {count}" for reason, count in depth.skipped.most_common()))
    return " ".join(parts)


def nearest_pose(
    history: Iterable[Tuple[float, Sequence[float]]], stamp: float
) -> Optional[Tuple[float, Sequence[float]]]:
    """Поза метки, ближайшая по времени к кадру глубины: ``(разница, с; xyz)``; истории нет → None."""
    best: Optional[Tuple[float, Sequence[float]]] = None
    for pose_stamp, xyz in history:
        age = abs(stamp - pose_stamp)
        if best is None or age < best[0]:
            best = (age, xyz)
    return best


def sample_tag(
    depth: TagDepth,
    xyz: Sequence[float],
    pose_age_sec: float,
    k: Sequence[float],
    info_size: Tuple[int, int],
    image,
) -> None:
    """Один кадр глубины против одной позы метки: замер в ``depth`` либо причина пропуска.

    ``image`` — ``sensor_msgs/Image`` (нужны ``width``, ``height``, ``step``, ``encoding``, ``is_bigendian``, ``data``);
    ``info_size`` — размер кадра из ``camera_info``, по матрице которого считается пиксель.
    """
    if pose_age_sec > TAG_POSE_MAX_AGE_SEC:
        depth.skipped[f"нет позы ближе {TAG_POSE_MAX_AGE_SEC:g} с"] += 1
        return
    if image.encoding not in ("16UC1", "mono16"):
        depth.skipped[f"кодировка {image.encoding}"] += 1
        return
    if (image.width, image.height) != tuple(info_size):
        depth.skipped[f"глубина {image.width}x{image.height} не выровнена к {info_size[0]}x{info_size[1]}"] += 1
        return
    pixel = project(k, xyz)
    if pixel is None:
        depth.skipped["метка за камерой"] += 1
        return
    half = tag_window_half_px(k[0], xyz[2])
    window = window_depths_m(
        image.data, image.width, image.height, image.step, pixel[0], pixel[1], half, bool(image.is_bigendian)
    )
    if window is None:
        depth.skipped["окно за кадром"] += 1
        return
    values, total = window
    if len(values) < MIN_VALID_SHARE * total:
        depth.skipped["дыра в глубине"] += 1
        return
    depth.add(xyz[2], percentile(values, 50), half)


class TagDepthPairing:
    """Сводит кадры глубины с позами меток по времени снимка, в каком бы порядке они ни пришли.

    ``/tf`` и кадр глубины (1,8 МБ) одного снимка идут разными путями: то глубина ждёт позу, то наоборот. Кадр
    сводится с позой сразу, если она из того же снимка; иначе ждёт в очереди и перед выходом из неё берёт ближайшую.
    """

    def __init__(self, waiting: int = DEPTH_FRAMES_WAITING) -> None:
        self.depths: Dict[str, TagDepth] = defaultdict(TagDepth)
        self.frames = 0
        self._poses: Dict[str, deque] = defaultdict(lambda: deque(maxlen=TAG_POSE_HISTORY))
        self._waiting: deque = deque()
        self._limit = waiting
        self._k: Optional[Sequence[float]] = None
        self._size: Tuple[int, int] = (0, 0)

    def set_camera(self, k: Sequence[float], size: Tuple[int, int]) -> None:
        self._k, self._size = tuple(k), tuple(size)

    def add_pose(self, key: str, stamp: float, xyz: Sequence[float]) -> None:
        self._poses[key].append((stamp, tuple(xyz)))
        for entry in self._waiting:
            self._pair(entry, final=False)

    def add_frame(self, stamp: float, image) -> None:
        self.frames += 1
        if len(self._waiting) >= self._limit:
            self._pair(self._waiting.popleft(), final=True)
        entry = (stamp, image, set())
        self._waiting.append(entry)
        self._pair(entry, final=False)

    def flush(self) -> Dict[str, TagDepth]:
        """Конец замера: кадры, не дождавшиеся позы своего снимка, берут ближайшую."""
        while self._waiting:
            self._pair(self._waiting.popleft(), final=True)
        return dict(self.depths)

    def _pair(self, entry, final: bool) -> None:
        stamp, image, done = entry
        for key, history in self._poses.items():
            if key in done:
                continue
            age, xyz = nearest_pose(history, stamp)
            if age > TAG_POSE_SAME_SHOT_SEC and not final:
                continue
            done.add(key)
            if self._k is None:
                self.depths[key].skipped["нет camera_info"] += 1
            else:
                sample_tag(self.depths[key], xyz, age, self._k, self._size, image)


def summary_line(name: str, series: Series, truth: Optional[float]) -> str:
    """Строка сводки: n, медиана, p10/p90; ошибка против рулетки; отказы глубины по причинам."""
    parts = [f"{name}:"]
    if series.values:
        median = percentile(series.values, 50)
        parts.append(
            f"n={len(series.values)} медиана {median:.3f} м (p10 {percentile(series.values, 10):.3f}, "
            f"p90 {percentile(series.values, 90):.3f})"
        )
        if series.xyz:
            columns = list(zip(*series.xyz))
            parts.append("xyz " + "/".join(f"{percentile(list(c), 50):+.3f}" for c in columns))
        if truth is not None:
            parts.append(f"ошибка {median - truth:+.3f} м ({100.0 * (median - truth) / truth:+.1f} %)")
    else:
        parts.append("замеров нет")
    if series.invalid:
        total = len(series.values) + sum(series.invalid.values())
        reasons = ", ".join(f"{status} {count}" for status, count in series.invalid.most_common())
        parts.append(f"без глубины {sum(series.invalid.values())} из {total} ({reasons})")
    return " ".join(parts)


def report(
    observations: Dict[str, Series],
    tags: Dict[str, Series],
    truth: Optional[float],
    tag_depths: Optional[Dict[str, TagDepth]] = None,
) -> List[str]:
    """Сводка целиком: классы детекций, метки, глубина стерео в точке каждой метки — по имени."""
    lines = [summary_line(name, observations[name], truth) for name in sorted(observations)]
    lines += [summary_line(name, tags[name], truth) for name in sorted(tags)]
    lines += [tag_depth_line(name, tag_depths[name]) for name in sorted(tag_depths or {})]
    return lines or ["ни наблюдений, ни меток за время замера"]


def collect(  # pragma: no cover - нужен ROS
    seconds: float,
    classes: Iterable[str],
    tag_depth: bool = True,
    depth_topic: str = "/camera/camera/depth/image_rect_raw",
    camera_info_topic: str = "/camera/camera/color/camera_info",
) -> tuple:
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rob_box_perception_msgs.msg import Observation
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_msgs.msg import TFMessage

    wanted = set(classes)
    observations: Dict[str, Series] = defaultdict(Series)
    tags: Dict[str, Series] = defaultdict(Series)
    pairing = TagDepthPairing()

    def stamp_sec(stamp) -> float:
        return stamp.sec + stamp.nanosec * 1e-9

    def on_observation(msg) -> None:
        if msg.class_name not in wanted:
            return
        series = observations[msg.class_name]
        if msg.position_valid:
            series.add(msg.distance_m, (msg.position.x, msg.position.y, msg.position.z))
        else:
            series.invalid[msg.position_status or "?"] += 1

    def on_tf(msg) -> None:
        for transform in msg.transforms:
            key = tag_key(transform.child_frame_id)
            if key is None:
                continue
            t = transform.transform.translation
            tags[key].add(math.sqrt(t.x * t.x + t.y * t.y + t.z * t.z), (t.x, t.y, t.z))
            pairing.add_pose(key, stamp_sec(transform.header.stamp), (t.x, t.y, t.z))

    def on_camera_info(msg) -> None:
        pairing.set_camera(msg.k, (msg.width, msg.height))

    def on_depth(msg) -> None:
        pairing.add_frame(stamp_sec(msg.header.stamp), msg)

    rclpy.init()
    node = rclpy.create_node("vision_tape_check")
    node.create_subscription(Observation, "/perception/observations", on_observation, qos_profile_sensor_data)
    tf_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
    node.create_subscription(TFMessage, "/tf", on_tf, tf_qos)
    if tag_depth:
        node.create_subscription(CameraInfo, camera_info_topic, on_camera_info, qos_profile_sensor_data)
        node.create_subscription(Image, depth_topic, on_depth, qos_profile_sensor_data)
    deadline = time.monotonic() + seconds
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except Exception as exc:  # noqa: BLE001 - контекст мог закрыть обработчик сигнала (тот же разбег, что #6050)
            if "rcl_shutdown already called" not in str(exc):
                raise
    tag_depths = pairing.flush()
    if tag_depth and pairing.frames == 0:
        for key in tags:
            tag_depths[key] = TagDepth(skipped=Counter({"кадров глубины не было": 1}))
    return dict(observations), dict(tags), tag_depths


def main(argv: Optional[List[str]] = None) -> int:  # pragma: no cover - нужен ROS
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seconds", type=float, default=20.0, help="сколько слушать (20 с)")
    parser.add_argument("--truth", type=float, default=None, help="расстояние по рулетке, м — для ошибки медианы")
    parser.add_argument("--classes", default="person,face", help="классы детекций через запятую (person,face)")
    parser.add_argument(
        "--no-tag-depth", action="store_true", help="не сверять глубину стерео с позой метки (без подписки на глубину)"
    )
    args = parser.parse_args(argv)
    observations, tags, tag_depths = collect(
        args.seconds, [c for c in args.classes.split(",") if c], tag_depth=not args.no_tag_depth
    )
    print(f"tape_check: {args.seconds:.0f} с" + ("" if args.truth is None else f", рулетка {args.truth:.2f} м"))
    for line in report(observations, tags, args.truth, tag_depths):
        print(line)
    return 0


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
