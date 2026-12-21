#!/usr/bin/env python3
"""Облако точек, кубики и план комнаты из записи OAK-D (#5311). Работает на ПК, не на роботе.

    python3 scripts/scan3d/build_cloud.py <каталог записи или seg*> [ещё seg*] --out <каталог>

Вход — mcap от docker/vision/scripts/oak-d/scan3d.sh (`ros2 bag record`): глубина (`compressedDepth` или сырая
16UC1), цвет JPEG, `camera_info`, `/tf_static`, ICP-одометрия `/odom`, лидар `/scan`. Нужен Python с rosbag2_py
и cv2 — например, образ симулятора:

    docker run --rm -v "$PWD:/ws" -w /ws --entrypoint bash rob_box_sim:<тег> \
        -c "source /opt/ros/lyrical/setup.bash && python3 scripts/scan3d/build_cloud.py <запись> --out <выход>"

Что получается в --out:
  cloud.ply        цветные точки (MeshLab, CloudCompare);
  cloud_cubes.ply  те же точки кубиками с гранями — открывает и «3D Viewer» Windows;
  plan.png         план: стены и предметы на высоте лидара — чёрным, цвет — по камере, размеры через робота;
  poses.csv, summary.json.

Как собирается. Каждый кадр глубины — в точки, точки — в оси base_footprint по /tf_static, оттуда — в оси
одометрии по позе ICP на штамп кадра. Сетка --voxel считает, в скольких кадрах видели каждую ячейку; остаются
ячейки, видимые не меньше --min-obs раз: шум стерео на белой стене живёт кадр-два, стена — десятки.
Если запись содержит поворот больше 60°, наклон камеры и сдвиг штампа глубины против одометрии подбираются по
резкости стен в виде сверху (робот, 21.12.2026: наклон 15,5° при 15° в URDF, сдвиг +0,10 с).
"""

from __future__ import annotations

import argparse
import json
import math
from bisect import bisect_left
from dataclasses import dataclass, field
from functools import partial
from pathlib import Path
from typing import Callable

import numpy as np

DEPTH_TOPICS = (
    "/camera/camera/depth/image_rect_raw/compressedDepth",
    "/camera/camera/depth/image_rect_raw",
)
COLOR_TOPIC = "/camera/camera/color/image_raw/compressed"
DEPTH_INFO = "/camera/camera/depth/camera_info"
COLOR_INFO = "/camera/camera/color/camera_info"
# Половина периода RGB на пробе 5 Гц; не относится к сдвигу глубины относительно ICP.
MAX_COLOR_SKEW_NS = 100_000_000

# ---------------------------------------------------------------------------------------------- геометрия


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def transform(translation, rotation_matrix) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, :3] = rotation_matrix
    matrix[:3, 3] = translation
    return matrix


def rotation_y(angle_deg: float, origin: np.ndarray) -> np.ndarray:
    """Поворот вокруг оси Y корпуса через точку origin. Плюс опускает оптическую ось камеры, смотрящей вперёд."""
    angle = math.radians(angle_deg)
    rotation = np.array(
        [
            [math.cos(angle), 0.0, math.sin(angle)],
            [0.0, 1.0, 0.0],
            [-math.sin(angle), 0.0, math.cos(angle)],
        ]
    )
    return transform(origin - rotation @ origin, rotation)


def chain(
    edges: dict[tuple[str, str], np.ndarray], source: str, target: str
) -> np.ndarray:
    """Матрица, переводящая точки кадра target в кадр source, по статическим звеньям TF."""
    neighbours: dict[str, list[tuple[str, np.ndarray]]] = {}
    for (parent, child), matrix in edges.items():
        neighbours.setdefault(parent, []).append((child, matrix))
        neighbours.setdefault(child, []).append((parent, np.linalg.inv(matrix)))
    queue, seen = [(source, np.eye(4))], {source}
    while queue:
        frame, matrix = queue.pop(0)
        if frame == target:
            return matrix
        for other, step in neighbours.get(frame, []):
            if other not in seen:
                seen.add(other)
                queue.append((other, matrix @ step))
    raise ValueError(f"нет цепочки TF {source} -> {target}")


@dataclass
class Odometry:
    """Позы корпуса в осях одометрии: stamp, x, y, yaw (курс развёрнут без скачков)."""

    stamps: np.ndarray
    xy: np.ndarray
    yaw: np.ndarray

    @classmethod
    def from_rows(cls, rows: list[tuple[float, float, float, float]]) -> "Odometry":
        data = np.array(sorted(rows), dtype=np.float64)
        return cls(data[:, 0], data[:, 1:3], np.unwrap(data[:, 3]))

    def covers(self, stamp: float, slack: float = 0.2) -> bool:
        return self.stamps[0] - slack <= stamp <= self.stamps[-1] + slack

    def at(self, stamp: float) -> np.ndarray:
        x = np.interp(stamp, self.stamps, self.xy[:, 0])
        y = np.interp(stamp, self.stamps, self.xy[:, 1])
        yaw = np.interp(stamp, self.stamps, self.yaw)
        rotation = np.array(
            [
                [math.cos(yaw), -math.sin(yaw), 0.0],
                [math.sin(yaw), math.cos(yaw), 0.0],
                [0, 0, 1.0],
            ]
        )
        return transform([x, y, 0.0], rotation)

    def yaw_span_deg(self) -> float:
        return math.degrees(float(self.yaw.max() - self.yaw.min()))


# ---------------------------------------------------------------------------------------------- кадры


def decode_depth(encoding: str, raw: bytes, rows: int = 0, cols: int = 0) -> np.ndarray:
    """Глубина в метрах. `compressedDepth` — 12 байт заголовка image_transport и PNG 16 бит в миллиметрах."""
    import cv2  # noqa: PLC0415 - cv2 нужен только для разбора PNG/JPEG

    if encoding.startswith("compressedDepth") or encoding.startswith(
        "16UC1; compressedDepth"
    ):
        picture = cv2.imdecode(
            np.frombuffer(raw[12:], dtype=np.uint8), cv2.IMREAD_UNCHANGED
        )
        if picture is None or picture.dtype != np.uint16:
            raise ValueError("compressedDepth: не PNG 16 бит")
        return picture.astype(np.float32) / 1000.0
    if encoding in ("16UC1", "mono16"):
        return (
            np.frombuffer(raw, dtype=np.uint16).reshape(rows, cols).astype(np.float32)
            / 1000.0
        )
    if encoding == "32FC1":
        return np.frombuffer(raw, dtype=np.float32).reshape(rows, cols).copy()
    raise ValueError(f"глубина в кодировке {encoding!r} не поддерживается")


def depth_to_points(
    depth: np.ndarray,
    k: np.ndarray,
    info_size: tuple[int, int],
    stride: int,
    min_range: float,
    max_range: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Точки в оптическом кадре камеры (z вперёд) и номера их пикселей. Края предметов отбрасываются."""
    height, width = depth.shape
    scale_u, scale_v = width / info_size[0], height / info_size[1]
    sample = depth[::stride, ::stride]
    vs, us = np.mgrid[0:height:stride, 0:width:stride]
    valid = np.isfinite(sample) & (sample > min_range) & (sample < max_range)
    # «Летящие» точки на краю предмета: глубина рвётся относительно соседей.
    pad = np.pad(sample, 1, mode="edge")
    jump = np.maximum.reduce(
        [
            np.abs(pad[1:-1, 1:-1] - pad[1:-1, :-2]),
            np.abs(pad[1:-1, 1:-1] - pad[1:-1, 2:]),
            np.abs(pad[1:-1, 1:-1] - pad[:-2, 1:-1]),
            np.abs(pad[1:-1, 1:-1] - pad[2:, 1:-1]),
        ]
    )
    valid &= jump < 0.04 * sample + 0.01
    z = sample[valid]
    x = (us[valid] / scale_u - k[0, 2]) / k[0, 0] * z
    y = (vs[valid] / scale_v - k[1, 2]) / k[1, 1] * z
    return np.column_stack([x, y, z]), us[valid], vs[valid]


def sample_colors(
    points_cam: np.ndarray,
    picture: np.ndarray | None,
    k: np.ndarray,
    info_size: tuple[int, int],
):
    """Цвет RGB для точек в кадре цветной камеры; маска — у каких точек цвет есть."""
    keep = np.zeros(len(points_cam), dtype=bool)
    colors = np.full((len(points_cam), 3), 160, dtype=np.uint8)
    if picture is None or not len(points_cam):
        return colors, keep
    sx, sy = picture.shape[1] / info_size[0], picture.shape[0] / info_size[1]
    front = points_cam[:, 2] > 0.05
    pu = np.full(len(points_cam), -1.0)
    pv = np.full(len(points_cam), -1.0)
    pu[front] = (k[0, 0] * points_cam[front, 0] / points_cam[front, 2] + k[0, 2]) * sx
    pv[front] = (k[1, 1] * points_cam[front, 1] / points_cam[front, 2] + k[1, 2]) * sy
    keep = (
        (pu >= 0)
        & (pu < picture.shape[1] - 1)
        & (pv >= 0)
        & (pv < picture.shape[0] - 1)
    )
    colors[keep] = picture[pv[keep].astype(int), pu[keep].astype(int)][:, ::-1]
    return colors, keep


# ---------------------------------------------------------------------------------------------- сетка


def voxel_keys(points: np.ndarray, voxel: float) -> np.ndarray:
    cells = np.floor(points / voxel).astype(np.int64) + 1_000_000
    return (cells[:, 0] << 42) | (cells[:, 1] << 21) | cells[:, 2]


class VoxelAccumulator:
    """Сколько кадров видели каждую ячейку, и средние точка и цвет в ней."""

    def __init__(self, voxel: float) -> None:
        self.voxel = voxel
        self.keys = np.zeros(0, np.int64)
        self.counts = np.zeros(0, np.int64)
        self.sums = np.zeros((0, 3))
        self.color_sums = np.zeros((0, 3))
        self._pending: list[tuple[np.ndarray, np.ndarray, np.ndarray]] = []

    def add_frame(self, points: np.ndarray, colors: np.ndarray) -> None:
        """Один кадр: ячейка засчитывается один раз, сколько бы точек кадра в неё ни попало."""
        if not len(points):
            return
        keys = voxel_keys(points, self.voxel)
        unique, first = np.unique(keys, return_index=True)
        self._pending.append(
            (unique, points[first].astype(np.float64), colors[first].astype(np.float64))
        )
        if len(self._pending) >= 25:
            self._merge()

    def _merge(self) -> None:
        if not self._pending:
            return
        keys = np.concatenate([self.keys] + [item[0] for item in self._pending])
        counts = np.concatenate(
            [self.counts] + [np.ones(len(item[0]), np.int64) for item in self._pending]
        )
        sums = np.vstack([self.sums] + [item[1] for item in self._pending])
        color_sums = np.vstack([self.color_sums] + [item[2] for item in self._pending])
        unique, inverse = np.unique(keys, return_inverse=True)
        self.counts = np.bincount(
            inverse, weights=counts, minlength=len(unique)
        ).astype(np.int64)
        self.sums = np.column_stack(
            [np.bincount(inverse, sums[:, axis], len(unique)) for axis in range(3)]
        )
        self.color_sums = np.column_stack(
            [
                np.bincount(inverse, color_sums[:, axis], len(unique))
                for axis in range(3)
            ]
        )
        self.keys = unique
        self._pending.clear()

    def result(self, min_obs: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        self._merge()
        keep = self.counts >= min_obs
        counts = self.counts[keep]
        points = (self.sums[keep] / counts[:, None]).astype(np.float32)
        colors = np.clip(self.color_sums[keep] / counts[:, None], 0, 255).astype(
            np.uint8
        )
        return points, colors, counts


# ---------------------------------------------------------------------------------------------- сборка


@dataclass
class Frame:
    stamp: float
    depth: Callable[[], np.ndarray]
    color: Callable[[], np.ndarray | None] = lambda: None


@dataclass
class Camera:
    base_from_depth: np.ndarray
    depth_k: np.ndarray
    depth_size: tuple[int, int]
    color_from_depth: np.ndarray = field(default_factory=lambda: np.eye(4))
    color_k: np.ndarray | None = None
    color_size: tuple[int, int] | None = None


@dataclass
class Options:
    stride: int = 2
    voxel: float = 0.025
    min_range: float = 0.35
    max_range: float = 4.0
    min_obs: int = 5
    pitch_delta: float | None = None
    time_offset: float | None = None
    search_frames: int = 72


def frame_in_base(
    frame: Frame, camera: Camera, options: Options
) -> tuple[np.ndarray, np.ndarray]:
    points_cam, _, _ = depth_to_points(
        frame.depth(),
        camera.depth_k,
        camera.depth_size,
        options.stride,
        options.min_range,
        options.max_range,
    )
    colors = np.full((len(points_cam), 3), 160, dtype=np.uint8)
    if camera.color_k is not None:
        in_color = (
            points_cam @ camera.color_from_depth[:3, :3].T
            + camera.color_from_depth[:3, 3]
        )
        colors, keep = sample_colors(
            in_color, frame.color(), camera.color_k, camera.color_size
        )
        if keep.any():
            points_cam, colors = points_cam[keep], colors[keep]
    in_base = (
        points_cam @ camera.base_from_depth[:3, :3].T + camera.base_from_depth[:3, 3]
    )
    return in_base, colors


def wall_sharpness(
    cache, odometry: Odometry, camera: Camera, pitch_delta: float, time_offset: float
) -> float:
    """Чем тоньше стены в виде сверху, тем больше число.

    Точки всех кадров кладутся на сетку 3 см вида сверху с билинейным распределением веса (без него стена,
    совпавшая с границей ячеек, выглядит вдвое толще и поиск прыгает). Мера — сумма квадратов весов на точку.
    Набор точек один для всех проб: полоса высот выбрана до поправки наклона.
    """
    correction = rotation_y(pitch_delta, camera.base_from_depth[:3, 3])
    positions = []
    for stamp, points in cache:
        leveled = points @ correction[:3, :3].T + correction[:3, 3]
        world = odometry.at(stamp + time_offset)
        positions.append((leveled @ world[:3, :3].T + world[:3, 3])[:, :2] / 0.03)
    if not positions:
        return 0.0
    grid = np.vstack(positions)
    corner = np.floor(grid)
    fraction = grid - corner
    corner = corner.astype(np.int64)
    keys, weights = [], []
    for dx, dy in ((0, 0), (1, 0), (0, 1), (1, 1)):
        wx = fraction[:, 0] if dx else 1.0 - fraction[:, 0]
        wy = fraction[:, 1] if dy else 1.0 - fraction[:, 1]
        keys.append((corner[:, 0] + dx) * 1_000_003 + corner[:, 1] + dy)
        weights.append(wx * wy)
    unique, inverse = np.unique(np.concatenate(keys), return_inverse=True)
    mass = np.bincount(inverse, weights=np.concatenate(weights), minlength=len(unique))
    return float(np.sum(mass**2)) / len(grid)


def search_mounting(
    frames: list[Frame], odometry: Odometry, camera: Camera, options: Options
) -> tuple[float, float, dict]:
    """Наклон камеры и сдвиг штампа по резкости стен. Ищется, только если в записи есть поворот больше 60°."""
    pitch_delta = options.pitch_delta if options.pitch_delta is not None else 0.0
    time_offset = options.time_offset if options.time_offset is not None else 0.0
    report: dict = {"searched": False}
    need = options.pitch_delta is None or options.time_offset is None
    if not need or odometry.yaw_span_deg() < 60.0:
        return pitch_delta, time_offset, report
    picks = np.linspace(
        0, len(frames) - 1, num=min(options.search_frames, len(frames))
    ).astype(int)
    cache = []
    for index in sorted(set(picks.tolist())):
        if not odometry.covers(frames[index].stamp):
            continue
        points, _ = frame_in_base(frames[index], camera, options)
        points = points[(points[:, 2] > 0.3) & (points[:, 2] < 1.8)]
        if len(points) >= 100:
            cache.append((frames[index].stamp, points[::4]))
    for _ in range(2):
        if options.time_offset is None:
            scores = [
                (wall_sharpness(cache, odometry, camera, pitch_delta, dt), float(dt))
                for dt in np.arange(-0.8, 0.801, 0.05)
            ]
            time_offset = round(max(scores)[1], 3)
        if options.pitch_delta is None:
            scores = [
                (
                    wall_sharpness(cache, odometry, camera, delta, time_offset),
                    float(delta),
                )
                for delta in np.arange(-8.0, 8.01, 0.5)
            ]
            pitch_delta = round(max(scores)[1], 2)
    report = {"searched": True, "frames": len(cache)}
    return pitch_delta, time_offset, report


@dataclass
class Cloud:
    points: np.ndarray
    colors: np.ndarray
    observations: np.ndarray
    poses: np.ndarray
    pitch_delta: float
    time_offset: float
    camera_pitch_up_deg: float
    search: dict


def build(
    frames: list[Frame], odometry: Odometry, camera: Camera, options: Options
) -> Cloud:
    pitch_delta, time_offset, search = search_mounting(
        frames, odometry, camera, options
    )
    correction = rotation_y(pitch_delta, camera.base_from_depth[:3, 3])
    accumulator = VoxelAccumulator(options.voxel)
    poses = []
    for frame in frames:
        if not odometry.covers(frame.stamp + time_offset):
            continue
        points, colors = frame_in_base(frame, camera, options)
        points = points @ correction[:3, :3].T + correction[:3, 3]
        world = odometry.at(frame.stamp + time_offset)
        accumulator.add_frame(points @ world[:3, :3].T + world[:3, 3], colors)
        poses.append(
            (
                frame.stamp,
                world[0, 3],
                world[1, 3],
                math.atan2(world[1, 0], world[0, 0]),
            )
        )
    points, colors, observations = accumulator.result(options.min_obs)
    axis = (correction @ camera.base_from_depth)[:3, :3] @ np.array([0.0, 0.0, 1.0])
    return Cloud(
        points,
        colors,
        observations,
        np.array(poses),
        pitch_delta,
        time_offset,
        round(math.degrees(math.asin(float(np.clip(axis[2], -1, 1)))), 2),
        search,
    )


# ---------------------------------------------------------------------------------------------- файлы


def write_ply_points(path: Path, points: np.ndarray, colors: np.ndarray) -> None:
    data = np.empty(
        len(points),
        dtype=[
            ("x", "<f4"),
            ("y", "<f4"),
            ("z", "<f4"),
            ("r", "u1"),
            ("g", "u1"),
            ("b", "u1"),
        ],
    )
    data["x"], data["y"], data["z"] = points[:, 0], points[:, 1], points[:, 2]
    data["r"], data["g"], data["b"] = colors[:, 0], colors[:, 1], colors[:, 2]
    header = (
        "ply\nformat binary_little_endian 1.0\n"
        f"element vertex {len(points)}\nproperty float x\nproperty float y\nproperty float z\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"
    )
    with open(path, "wb") as handle:
        handle.write(header.encode("ascii"))
        handle.write(data.tobytes())


CUBE_CORNERS = np.array(
    [
        [-1, -1, -1],
        [1, -1, -1],
        [1, 1, -1],
        [-1, 1, -1],
        [-1, -1, 1],
        [1, -1, 1],
        [1, 1, 1],
        [-1, 1, 1],
    ],
    dtype=np.float64,
)
CUBE_TRIANGLES = np.array(
    [
        [0, 2, 1],
        [0, 3, 2],
        [4, 5, 6],
        [4, 6, 7],
        [0, 1, 5],
        [0, 5, 4],
        [1, 2, 6],
        [1, 6, 5],
        [2, 3, 7],
        [2, 7, 6],
        [3, 0, 4],
        [3, 4, 7],
    ],
    dtype=np.int32,
)


def write_ply_cubes(
    path: Path, points: np.ndarray, colors: np.ndarray, size: float
) -> int:
    """Точки сеткой size — кубиками с гранями: такой PLY открывают и просмотрщики, не умеющие голые точки."""
    keys = voxel_keys(points, size)
    unique, inverse = np.unique(keys, return_inverse=True)
    counts = np.bincount(inverse, minlength=len(unique)).astype(np.float64)
    cells = np.floor(points / size)
    centres = np.column_stack(
        [
            np.bincount(inverse, cells[:, axis], len(unique)) / counts
            for axis in range(3)
        ]
    )
    centres = (np.round(centres) + 0.5) * size
    mean_colors = np.column_stack(
        [
            np.bincount(inverse, colors[:, axis].astype(np.float64), len(unique))
            / counts
            for axis in range(3)
        ]
    ).astype(np.uint8)
    vertices = (centres[:, None, :] + CUBE_CORNERS[None, :, :] * size / 2).reshape(
        -1, 3
    )
    faces = (
        CUBE_TRIANGLES[None, :, :]
        + (np.arange(len(centres), dtype=np.int32) * 8)[:, None, None]
    ).reshape(-1, 3)
    vertex_data = np.empty(
        len(vertices),
        dtype=[
            ("x", "<f4"),
            ("y", "<f4"),
            ("z", "<f4"),
            ("r", "u1"),
            ("g", "u1"),
            ("b", "u1"),
        ],
    )
    vertex_data["x"], vertex_data["y"], vertex_data["z"] = (
        vertices[:, 0],
        vertices[:, 1],
        vertices[:, 2],
    )
    repeated = np.repeat(mean_colors, 8, axis=0)
    vertex_data["r"], vertex_data["g"], vertex_data["b"] = (
        repeated[:, 0],
        repeated[:, 1],
        repeated[:, 2],
    )
    face_data = np.empty(
        len(faces), dtype=[("n", "u1"), ("a", "<i4"), ("b", "<i4"), ("c", "<i4")]
    )
    face_data["n"] = 3
    face_data["a"], face_data["b"], face_data["c"] = (
        faces[:, 0],
        faces[:, 1],
        faces[:, 2],
    )
    header = (
        "ply\nformat binary_little_endian 1.0\n"
        f"element vertex {len(vertex_data)}\nproperty float x\nproperty float y\nproperty float z\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\n"
        f"element face {len(face_data)}\nproperty list uchar int vertex_indices\nend_header\n"
    )
    with open(path, "wb") as handle:
        handle.write(header.encode("ascii"))
        handle.write(vertex_data.tobytes())
        handle.write(face_data.tobytes())
    return len(centres)


def free_distances(
    lidar_xy: np.ndarray, centre: np.ndarray, band: float = 0.15
) -> dict[str, float | None]:
    """Свободно от точки centre до ближайшего препятствия по лидару: вперёд, назад, влево, вправо (оси одометрии)."""
    result: dict[str, float | None] = {}
    for name, axis, sign in (
        ("front", 0, 1),
        ("back", 0, -1),
        ("left", 1, 1),
        ("right", 1, -1),
    ):
        across = 1 - axis
        strip = lidar_xy[np.abs(lidar_xy[:, across] - centre[across]) < band]
        delta = (strip[:, axis] - centre[axis]) * sign
        delta = delta[delta > 0.25]
        if len(delta) < 10:
            result[name] = None
            continue
        histogram, edges = np.histogram(delta, bins=np.arange(0.25, 8.0, 0.03))
        strong = np.where(histogram >= max(5, histogram.max() * 0.25))[0]
        result[name] = (
            round(float(edges[strong[0]] + 0.015), 3) if len(strong) else None
        )
    return result


def label(
    image: np.ndarray, text: str, origin: tuple[int, int], color: tuple[int, int, int]
) -> None:
    """Подпись на белой плашке: на чёрной стене иначе не читается."""
    import cv2  # noqa: PLC0415

    (width, height), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
    x, y = origin
    cv2.rectangle(
        image,
        (x - 3, y - height - 4),
        (x + width + 3, y + base + 2),
        (255, 255, 255),
        -1,
    )
    cv2.putText(
        image, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2, cv2.LINE_AA
    )


def render_plan(
    points: np.ndarray,
    colors: np.ndarray,
    lidar_xy: np.ndarray | None,
    centre: np.ndarray,
    scans: int,
    cell: float = 0.025,
    scale: int = 5,
    radius: float = 4.0,
) -> tuple[np.ndarray, dict]:
    """План сверху (BGR): цвет — камера на высоте 0,4–2,0 м, чёрное — лидар, синие линии — свободно через робота.

    Вверх на картинке — +X осей одометрии `/odom`, влево — +Y. Это курс робота на старте ICP-одометрии, а не
    на начало записи: в записи 21.12 14:54Z первая поза повёрнута на 19,4°.
    """
    import cv2  # noqa: PLC0415

    source = lidar_xy if lidar_xy is not None and len(lidar_xy) else points[:, :2]
    near = source[np.hypot(source[:, 0] - centre[0], source[:, 1] - centre[1]) < radius]
    x_lo, x_hi = np.percentile(near[:, 0], [0.5, 99.5]) + np.array([-0.4, 0.4])
    y_lo, y_hi = np.percentile(near[:, 1], [0.5, 99.5]) + np.array([-0.4, 0.4])
    rows, cols = int((x_hi - x_lo) / cell) + 1, int((y_hi - y_lo) / cell) + 1

    def grid_index(xy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        return (rows - 1 - (xy[:, 0] - x_lo) / cell).astype(int), (
            cols - 1 - (xy[:, 1] - y_lo) / cell
        ).astype(int)

    plan = np.full((rows, cols, 3), 255.0)
    band = (points[:, 2] > 0.4) & (points[:, 2] < 2.0)
    r, c = grid_index(points[band, :2])
    inside = (r >= 0) & (r < rows) & (c >= 0) & (c < cols)
    flat = r[inside] * cols + c[inside]
    count = np.bincount(flat, minlength=rows * cols).astype(np.float64)
    bgr = colors[band][inside][:, ::-1].astype(np.float64)
    sums = np.column_stack(
        [np.bincount(flat, bgr[:, axis], rows * cols) for axis in range(3)]
    )
    seen = count > 0
    alpha = np.clip(count / 6.0, 0.3, 1.0)[:, None]
    flat_plan = plan.reshape(-1, 3)
    flat_plan[seen] = (
        255.0 * (1 - alpha[seen]) + sums[seen] / count[seen, None] * alpha[seen]
    )
    walls = np.zeros((rows, cols), dtype=bool)
    if lidar_xy is not None and len(lidar_xy):
        r, c = grid_index(near)
        inside = (r >= 0) & (r < rows) & (c >= 0) & (c < cols)
        hits = np.bincount(r[inside] * cols + c[inside], minlength=rows * cols).reshape(
            rows, cols
        )
        walls = hits >= max(3, round(0.05 * scans))
        plan[walls] = (20, 20, 20)
    image = cv2.resize(
        plan.astype(np.uint8),
        (cols * scale, rows * scale),
        interpolation=cv2.INTER_NEAREST,
    )

    def pixel(x: float, y: float) -> tuple[int, int]:
        return int((cols - 1 - (y - y_lo) / cell) * scale), int(
            (rows - 1 - (x - x_lo) / cell) * scale
        )

    for gx in np.arange(math.ceil(x_lo * 2) / 2, x_hi, 0.5):
        cv2.line(
            image,
            (0, pixel(gx, 0)[1]),
            (image.shape[1], pixel(gx, 0)[1]),
            (215, 215, 215),
            1,
        )
    for gy in np.arange(math.ceil(y_lo * 2) / 2, y_hi, 0.5):
        cv2.line(
            image,
            (pixel(0, gy)[0], 0),
            (pixel(0, gy)[0], image.shape[0]),
            (215, 215, 215),
            1,
        )
    image[np.kron(walls, np.ones((scale, scale), dtype=bool))] = (20, 20, 20)
    distances = (
        free_distances(lidar_xy, centre)
        if lidar_xy is not None and len(lidar_xy)
        else {}
    )
    blue = (200, 90, 30)
    if distances.get("front") and distances.get("back"):
        top = pixel(centre[0] + distances["front"], centre[1])
        bottom = pixel(centre[0] - distances["back"], centre[1])
        cv2.line(image, top, bottom, blue, 2)
        label(
            image,
            f"{distances['front'] + distances['back']:.2f} m",
            (top[0] + 10, top[1] + 30),
            blue,
        )
    if distances.get("left") and distances.get("right"):
        left = pixel(centre[0], centre[1] + distances["left"])
        right = pixel(centre[0], centre[1] - distances["right"])
        cv2.line(image, left, right, blue, 2)
        label(
            image,
            f"{distances['left'] + distances['right']:.2f} m",
            (left[0] + 10, left[1] + 30),
            blue,
        )
    robot = pixel(centre[0], centre[1])
    cv2.circle(image, robot, 10, (40, 40, 220), 3)
    bar = int(1.0 / cell * scale)
    cv2.rectangle(
        image,
        (8, image.shape[0] - 48),
        (24 + bar + 120, image.shape[0] - 6),
        (255, 255, 255),
        -1,
    )
    cv2.line(
        image, (16, image.shape[0] - 16), (16 + bar, image.shape[0] - 16), (0, 0, 0), 4
    )
    cv2.putText(
        image,
        "1 m, grid 0.5 m",
        (16, image.shape[0] - 26),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (0, 0, 0),
        1,
        cv2.LINE_AA,
    )
    return image, {
        "free_m": distances,
        "size_px": [image.shape[1], image.shape[0]],
        "cell_m": cell,
    }


# ---------------------------------------------------------------------------------------------- чтение записи


@dataclass
class Recording:
    frames: list[Frame]
    odometry: Odometry
    camera: Camera
    lidar_xy: np.ndarray | None
    scans: int
    report: dict


def bag_paths(inputs: list[str]) -> list[str]:
    """Каталог записи scan3d.sh (seg0, seg1, …) раскрывается в куски; каталог куска берётся как есть."""
    result = []
    for item in inputs:
        path = Path(item)
        if (path / "metadata.yaml").exists():
            result.append(str(path))
            continue
        segments = sorted(
            (p for p in path.glob("seg*") if (p / "metadata.yaml").exists()),
            key=lambda p: int(p.name[3:] or 0),
        )
        if not segments:
            raise FileNotFoundError(f"{item}: нет ни metadata.yaml, ни кусков seg*")
        result.extend(str(p) for p in segments)
    return result


def recorded_frames(depth_raw, color_raw, decode_color) -> tuple[list[Frame], int]:
    """Пары по отсортированным штампам в нс. Без пары в допуске оставляем глубину без JPEG."""
    stamps = [row[0] for row in color_raw]
    frames = []
    missing = 0
    for stamp, _, encoding, raw, rows, cols in depth_raw:
        frame = Frame(
            stamp / 1_000_000_000, partial(decode_depth, encoding, raw, rows, cols)
        )
        right = bisect_left(stamps, stamp)
        # При равной разнице берём более ранний кадр, как и прежде.
        candidates = range(max(0, right - 1), min(len(stamps), right + 1))
        best = min(
            candidates, key=lambda index: abs(stamps[index] - stamp), default=None
        )
        if best is None or abs(stamps[best] - stamp) > MAX_COLOR_SKEW_NS:
            missing += 1
        else:
            frame.color = partial(decode_color, color_raw[best][2])
        frames.append(frame)
    return frames, missing


def read_recording(inputs: list[str], lidar_every: int = 3) -> Recording:
    import cv2  # noqa: PLC0415
    import rosbag2_py  # noqa: PLC0415 - чтение mcap — только здесь, остальное работает без ROS
    from rclpy.serialization import deserialize_message  # noqa: PLC0415
    from rosidl_runtime_py.utilities import get_message  # noqa: PLC0415

    static_edges: dict[tuple[str, str], np.ndarray] = {}
    odom_rows, odom_child = [], None
    depth_raw, color_raw, infos, scans = [], [], {}, []
    for bag in bag_paths(inputs):
        reader = rosbag2_py.SequentialReader()
        reader.open(
            rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
            rosbag2_py.ConverterOptions("", ""),
        )
        types = {
            topic.name: get_message(topic.type)
            for topic in reader.get_all_topics_and_types()
        }
        while reader.has_next():
            topic, data, _ = reader.read_next()
            if topic == "/tf_static":
                for item in deserialize_message(data, types[topic]).transforms:
                    t, q = item.transform.translation, item.transform.rotation
                    static_edges[(item.header.frame_id, item.child_frame_id)] = (
                        transform([t.x, t.y, t.z], quat_to_matrix(q.x, q.y, q.z, q.w))
                    )
            elif topic == "/odom":
                message = deserialize_message(data, types[topic])
                if message.pose.covariance[0] >= 9999.0:
                    continue
                q = message.pose.pose.orientation
                yaw = math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
                )
                stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
                odom_rows.append(
                    (
                        stamp,
                        message.pose.pose.position.x,
                        message.pose.pose.position.y,
                        yaw,
                    )
                )
                odom_child = message.child_frame_id
            elif topic in DEPTH_TOPICS:
                message = deserialize_message(data, types[topic])
                stamp = (
                    message.header.stamp.sec * 1_000_000_000
                    + message.header.stamp.nanosec
                )
                if hasattr(message, "format"):
                    depth_raw.append(
                        (
                            stamp,
                            message.header.frame_id,
                            "compressedDepth",
                            bytes(message.data),
                            0,
                            0,
                        )
                    )
                else:
                    depth_raw.append(
                        (
                            stamp,
                            message.header.frame_id,
                            message.encoding,
                            bytes(message.data),
                            message.height,
                            message.width,
                        )
                    )
            elif topic == COLOR_TOPIC:
                message = deserialize_message(data, types[topic])
                color_raw.append(
                    (
                        message.header.stamp.sec * 1_000_000_000
                        + message.header.stamp.nanosec,
                        message.header.frame_id,
                        bytes(message.data),
                    )
                )
            elif topic in (DEPTH_INFO, COLOR_INFO) and topic not in infos:
                message = deserialize_message(data, types[topic])
                infos[topic] = (
                    message.header.frame_id,
                    np.array(message.k).reshape(3, 3),
                    (message.width, message.height),
                )
            elif topic == "/scan":
                message = deserialize_message(data, types[topic])
                scans.append(
                    (
                        message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
                        message.header.frame_id,
                        message.angle_min,
                        message.angle_increment,
                        message.range_min,
                        message.range_max,
                        np.array(message.ranges, dtype=np.float32),
                    )
                )
    if not depth_raw or not odom_rows or DEPTH_INFO not in infos:
        raise ValueError(
            f"в записи нет глубины, одометрии или camera_info: кадров {len(depth_raw)}, поз {len(odom_rows)}"
        )
    odometry = Odometry.from_rows(odom_rows)
    depth_raw.sort(key=lambda row: row[0])
    color_raw.sort(key=lambda row: row[0])
    depth_frame = depth_raw[0][1]
    camera = Camera(
        chain(static_edges, odom_child, depth_frame),
        infos[DEPTH_INFO][1],
        infos[DEPTH_INFO][2],
    )
    if color_raw and COLOR_INFO in infos:
        camera.color_k, camera.color_size = infos[COLOR_INFO][1], infos[COLOR_INFO][2]
        if color_raw[0][1] != depth_frame:
            camera.color_from_depth = chain(static_edges, color_raw[0][1], depth_frame)

    def decode_jpeg(raw: bytes):
        return cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_COLOR)

    frames, unpaired = recorded_frames(depth_raw, color_raw, decode_jpeg)
    lidar_xy, used = None, 0
    if scans:
        base_from_laser = chain(static_edges, odom_child, scans[0][1])
        collected = []
        for stamp, _, angle_min, increment, range_min, range_max, ranges in scans[
            ::lidar_every
        ]:
            if not odometry.covers(stamp, slack=0.0):
                continue
            angles = angle_min + increment * np.arange(len(ranges))
            valid = (
                np.isfinite(ranges)
                & (ranges > max(range_min, 0.15))
                & (ranges < min(range_max, 8.0))
            )
            local = np.column_stack(
                [
                    ranges[valid] * np.cos(angles[valid]),
                    ranges[valid] * np.sin(angles[valid]),
                    np.zeros(int(valid.sum())),
                ]
            )
            world = odometry.at(stamp) @ base_from_laser
            collected.append((local @ world[:3, :3].T + world[:3, 3])[:, :2])
            used += 1
        lidar_xy = np.vstack(collected) if collected else None
    report = {
        "bags": len(bag_paths(inputs)),
        "depth_frames": len(frames),
        "color_frames": len(color_raw),
        "depth_frames_without_timed_rgb": unpaired,
        "rgb_pair_tolerance_ms": MAX_COLOR_SKEW_NS // 1_000_000,
        "poses": len(odom_rows),
        "scans_used": used,
        "depth_frame": depth_frame,
        "base_frame": odom_child,
        "camera_height_m": round(float(camera.base_from_depth[2, 3]), 3),
        "seconds": round(float(odometry.stamps[-1] - odometry.stamps[0]), 1),
        "yaw_span_deg": round(odometry.yaw_span_deg(), 1),
    }
    return Recording(frames, odometry, camera, lidar_xy, used, report)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument(
        "inputs", nargs="+", help="каталог записи scan3d.sh или каталоги кусков seg*"
    )
    parser.add_argument("--out", required=True)
    parser.add_argument(
        "--stride", type=int, default=2, help="брать каждый N-й пиксель глубины"
    )
    parser.add_argument("--voxel", type=float, default=0.025, help="сетка облака, м")
    parser.add_argument(
        "--max-range", type=float, default=4.0, help="дальше — шум стерео OAK-D Lite"
    )
    parser.add_argument(
        "--min-obs", type=int, default=5, help="ячейку видели не меньше стольких кадров"
    )
    parser.add_argument(
        "--pitch-delta",
        type=float,
        default=None,
        help="поправка наклона камеры, град (+ ниже URDF)",
    )
    parser.add_argument(
        "--time-offset",
        type=float,
        default=None,
        help="сдвиг штампа глубины к одометрии, с",
    )
    parser.add_argument(
        "--cube", type=float, default=0.035, help="ребро кубика в cloud_cubes.ply, м"
    )
    args = parser.parse_args(argv)

    import cv2  # noqa: PLC0415

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    recording = read_recording(args.inputs)
    options = Options(
        stride=args.stride,
        voxel=args.voxel,
        max_range=args.max_range,
        min_obs=args.min_obs,
        pitch_delta=args.pitch_delta,
        time_offset=args.time_offset,
    )
    cloud = build(recording.frames, recording.odometry, recording.camera, options)
    if not len(cloud.points):
        raise SystemExit(
            "облако пустое: глубина не совпала по времени с одометрией или --min-obs слишком велик"
        )
    write_ply_points(out / "cloud.ply", cloud.points, cloud.colors)
    cubes = write_ply_cubes(
        out / "cloud_cubes.ply", cloud.points, cloud.colors, args.cube
    )
    np.savetxt(
        out / "poses.csv",
        cloud.poses,
        delimiter=",",
        header="stamp,x,y,yaw",
        comments="",
        fmt="%.4f",
    )
    centre = cloud.poses[:, 1:3].mean(axis=0)
    plan, plan_report = render_plan(
        cloud.points, cloud.colors, recording.lidar_xy, centre, recording.scans
    )
    cv2.imwrite(str(out / "plan.png"), plan)
    summary = {
        **recording.report,
        "points": int(len(cloud.points)),
        "cubes": cubes,
        "voxel_m": args.voxel,
        "min_obs": args.min_obs,
        "pitch_delta_deg": cloud.pitch_delta,
        "camera_pitch_up_deg": cloud.camera_pitch_up_deg,
        "time_offset_s": cloud.time_offset,
        "search": cloud.search,
        "bounds_m": [
            np.round(cloud.points.min(axis=0), 2).tolist(),
            np.round(cloud.points.max(axis=0), 2).tolist(),
        ],
        "plan": plan_report,
    }
    (out / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps(summary, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
