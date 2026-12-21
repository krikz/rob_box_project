"""Сборка облака и плана 3D-съёмки OAK-D (scripts/scan3d/build_cloud.py, #5311) — без ROS и без робота.

Синтетическая комната 3 × 2,5 м: камера на высоте 0,57 м смотрит вверх, робот крутится на месте, глубина
считается лучами до стен. Проверяется то, что важно владельцу: стены облака стоят там, где стены комнаты;
неверный наклон камеры в URDF и сдвиг штампа глубины находятся по самим кадрам; шумная точка, видимая одним
кадром, в облако не попадает; файлы PLY читаются; план показывает свободное место через робота.
"""

from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location("scan3d_build_cloud", REPO_ROOT / "scripts" / "scan3d" / "build_cloud.py")
bc = importlib.util.module_from_spec(SPEC)
sys.modules["scan3d_build_cloud"] = bc
SPEC.loader.exec_module(bc)

ROOM_X = (-1.5, 1.5)
ROOM_Y = (-1.25, 1.25)
CEILING = 2.4
WIDTH, HEIGHT = 160, 90
K = np.array([[115.0, 0.0, 80.0], [0.0, 115.0, 45.0], [0.0, 0.0, 1.0]])
CAMERA_XYZ = np.array([-0.108, 0.0, 0.571])
# Оптический кадр (z вперёд, x вправо, y вниз) в осях корпуса при нулевом наклоне.
OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def base_from_camera(pitch_up_deg: float) -> np.ndarray:
    return bc.rotation_y(-pitch_up_deg, CAMERA_XYZ) @ bc.transform(CAMERA_XYZ, OPTICAL)


def render_depth(world_from_camera: np.ndarray) -> np.ndarray:
    """Глубина вдоль оптической оси до стен, пола и потолка коробки."""
    vs, us = np.mgrid[0:HEIGHT, 0:WIDTH]
    rays = np.stack([(us - K[0, 2]) / K[0, 0], (vs - K[1, 2]) / K[1, 1], np.ones_like(us, float)], axis=-1)
    directions = rays @ world_from_camera[:3, :3].T
    origin = world_from_camera[:3, 3]
    best = np.full(us.shape, np.inf)
    for axis, bounds in ((0, ROOM_X), (1, ROOM_Y), (2, (0.0, CEILING))):
        for plane in bounds:
            with np.errstate(divide="ignore", invalid="ignore"):
                t = (plane - origin[axis]) / directions[..., axis]
            best = np.where((t > 1e-6) & (t < best), t, best)
    return best.astype(np.float32)


def spinning_robot(true_pitch: float, stamp_lag: float = 0.0, frames: int = 72):
    """Робот на месте делает оборот; кадр глубины помечен временем на stamp_lag раньше настоящего."""
    rows, recorded = [], []
    for index in range(frames * 4 + 8):
        stamp = index * 0.05
        rows.append((stamp, 0.0, 0.0, math.radians(360.0 * stamp / (frames * 0.2))))
    odometry = bc.Odometry.from_rows(rows)
    mount = base_from_camera(true_pitch)
    for index in range(frames):
        true_stamp = 0.1 + index * 0.2
        depth = render_depth(odometry.at(true_stamp) @ mount)
        recorded.append(bc.Frame(true_stamp - stamp_lag, lambda d=depth: d))
    return recorded, odometry


def wall_distance(points: np.ndarray) -> np.ndarray:
    return np.min(
        np.abs(
            np.column_stack(
                [points[:, 0] - ROOM_X[0], points[:, 0] - ROOM_X[1], points[:, 1] - ROOM_Y[0], points[:, 1] - ROOM_Y[1]]
            )
        ),
        axis=1,
    )


def walls_of(cloud) -> np.ndarray:
    band = (cloud.points[:, 2] > 0.4) & (cloud.points[:, 2] < 1.8)
    return cloud.points[band]


def test_walls_of_the_cloud_stand_on_the_walls_of_the_room():
    frames, odometry = spinning_robot(true_pitch=15.0)
    camera = bc.Camera(base_from_camera(15.0), K, (WIDTH, HEIGHT))
    cloud = bc.build(frames, odometry, camera, bc.Options(pitch_delta=0.0, time_offset=0.0, min_obs=3))
    walls = walls_of(cloud)
    assert len(walls) > 2000
    assert np.percentile(wall_distance(walls), 95) < 0.03
    assert cloud.camera_pitch_up_deg == pytest.approx(15.0, abs=0.01)
    # Потолка камера в этой комнате не видит: верхний луч упирается в стену раньше.
    assert cloud.points[:, 2].min() > 0.3


def test_wrong_pitch_in_urdf_is_found_from_the_frames():
    """URDF говорит 15°, камера на деле смотрит вверх на 12°: поиск находит 12°, стены снова тонкие."""
    frames, odometry = spinning_robot(true_pitch=12.0)
    camera = bc.Camera(base_from_camera(15.0), K, (WIDTH, HEIGHT))
    blind = bc.build(frames, odometry, camera, bc.Options(pitch_delta=0.0, time_offset=0.0, min_obs=3))
    found = bc.build(frames, odometry, camera, bc.Options(time_offset=0.0, min_obs=3))
    assert found.search["searched"]
    assert found.camera_pitch_up_deg == pytest.approx(12.0, abs=0.6)
    assert np.percentile(wall_distance(walls_of(found)), 95) < 0.035
    assert np.percentile(wall_distance(walls_of(blind)), 95) > np.percentile(wall_distance(walls_of(found)), 95)


def test_depth_stamp_lag_is_found_from_the_frames():
    frames, odometry = spinning_robot(true_pitch=15.0, stamp_lag=0.3)
    camera = bc.Camera(base_from_camera(15.0), K, (WIDTH, HEIGHT))
    cloud = bc.build(frames, odometry, camera, bc.Options(pitch_delta=0.0, min_obs=3))
    assert cloud.time_offset == pytest.approx(0.3, abs=0.06)
    assert np.percentile(wall_distance(walls_of(cloud)), 95) < 0.035


def test_no_search_without_a_turn():
    """Прямой проезд не даёт ни наклона, ни сдвига: берутся заданные или нули, поиск не идёт."""
    rows = [(t * 0.1, t * 0.01, 0.0, 0.0) for t in range(50)]
    odometry = bc.Odometry.from_rows(rows)
    frames = [bc.Frame(1.0, lambda: render_depth(odometry.at(1.0) @ base_from_camera(15.0)))]
    camera = bc.Camera(base_from_camera(15.0), K, (WIDTH, HEIGHT))
    cloud = bc.build(frames, odometry, camera, bc.Options(min_obs=1))
    assert not cloud.search["searched"]
    assert (cloud.pitch_delta, cloud.time_offset) == (0.0, 0.0)


def test_a_voxel_seen_by_one_frame_is_noise():
    accumulator = bc.VoxelAccumulator(0.05)
    wall = np.array([[1.0, 0.0, 1.0]])
    grey = np.array([[100, 100, 100]], dtype=np.uint8)
    for _ in range(6):
        accumulator.add_frame(wall + np.random.default_rng(0).normal(0, 0.002, (1, 3)), grey)
    accumulator.add_frame(np.array([[0.3, 0.3, 1.0]]), grey)
    # Одна точка, попавшая в ячейку дважды за кадр, считается один раз.
    accumulator.add_frame(np.array([[-1.0, 0.0, 1.0], [-1.0, 0.001, 1.0]]), grey)
    points, colors, counts = accumulator.result(min_obs=3)
    assert len(points) == 1
    assert points[0] == pytest.approx([1.0, 0.0, 1.0], abs=0.01)
    assert counts.tolist() == [6]
    assert colors[0].tolist() == [100, 100, 100]
    _, _, all_counts = accumulator.result(min_obs=1)
    assert sorted(all_counts.tolist()) == [1, 1, 6]


def test_edges_between_near_and_far_are_dropped():
    depth = np.full((20, 20), 2.0, dtype=np.float32)
    depth[:, 10:] = 3.5
    points, us, _ = bc.depth_to_points(depth, K, (20, 20), 1, 0.35, 4.0)
    assert not np.any((us == 9) | (us == 10))
    assert len(points) == 20 * 18


def _ply_header(path: Path) -> tuple[list[str], bytes]:
    raw = path.read_bytes()
    end = raw.index(b"end_header\n") + len(b"end_header\n")
    return raw[:end].decode("ascii").splitlines(), raw[end:]


def test_point_ply_holds_every_point_with_colour(tmp_path):
    points = np.array([[0.0, 0.0, 0.0], [1.0, 2.0, 3.0]], dtype=np.float32)
    colors = np.array([[255, 0, 0], [0, 0, 255]], dtype=np.uint8)
    bc.write_ply_points(tmp_path / "cloud.ply", points, colors)
    header, body = _ply_header(tmp_path / "cloud.ply")
    assert "element vertex 2" in header and "format binary_little_endian 1.0" in header
    data = np.frombuffer(body, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
    assert data["z"].tolist() == [0.0, 3.0] and data["b"].tolist() == [0, 255]


def test_cube_ply_has_twelve_triangles_per_cube(tmp_path):
    points = np.array([[0.01, 0.01, 0.01], [0.012, 0.011, 0.01], [1.0, 1.0, 1.0]], dtype=np.float32)
    colors = np.full((3, 3), 200, dtype=np.uint8)
    cubes = bc.write_ply_cubes(tmp_path / "cubes.ply", points, colors, 0.05)
    header, body = _ply_header(tmp_path / "cubes.ply")
    assert cubes == 2
    assert "element vertex 16" in header and "element face 24" in header
    assert len(body) == 16 * 15 + 24 * 13


def test_recording_folder_expands_to_its_segments(tmp_path):
    for name in ("seg10", "seg2", "seg0"):
        (tmp_path / "scan" / name).mkdir(parents=True)
        (tmp_path / "scan" / name / "metadata.yaml").write_text("x")
    (tmp_path / "scan" / "seg3").mkdir()
    paths = bc.bag_paths([str(tmp_path / "scan")])
    assert [Path(p).name for p in paths] == ["seg0", "seg2", "seg10"]
    assert bc.bag_paths([str(tmp_path / "scan" / "seg2")]) == [str(tmp_path / "scan" / "seg2")]
    with pytest.raises(FileNotFoundError):
        bc.bag_paths([str(tmp_path)])


def test_free_space_through_the_robot_is_measured_to_the_walls():
    rng = np.random.default_rng(1)
    sides = []
    for x in np.linspace(*ROOM_X, 200):
        sides += [(x, ROOM_Y[0]), (x, ROOM_Y[1])]
    for y in np.linspace(*ROOM_Y, 200):
        sides += [(ROOM_X[0], y), (ROOM_X[1], y)]
    lidar = np.array(sides) + rng.normal(0, 0.005, (len(sides), 2))
    lidar = np.vstack([lidar] * 5)
    free = bc.free_distances(lidar, np.array([0.2, -0.1]))
    assert free["front"] == pytest.approx(1.3, abs=0.04)
    assert free["back"] == pytest.approx(1.7, abs=0.04)
    assert free["left"] == pytest.approx(1.35, abs=0.04)
    assert free["right"] == pytest.approx(1.15, abs=0.04)


def test_compressed_depth_round_trip():
    cv2 = pytest.importorskip("cv2")
    millimetres = np.array([[0, 1000], [2500, 65535]], dtype=np.uint16)
    ok, png = cv2.imencode(".png", millimetres)
    assert ok
    depth = bc.decode_depth("compressedDepth", bytes(12) + png.tobytes())
    assert depth.ravel().tolist() == pytest.approx([0.0, 1.0, 2.5, 65.535])
    assert bc.decode_depth("16UC1", millimetres.tobytes(), 2, 2).tolist() == depth.tolist()
    with pytest.raises(ValueError):
        bc.decode_depth("rgb8", b"")


def test_plan_marks_walls_black_and_the_robot():
    pytest.importorskip("cv2")
    frames, odometry = spinning_robot(true_pitch=15.0)
    camera = bc.Camera(base_from_camera(15.0), K, (WIDTH, HEIGHT))
    cloud = bc.build(frames, odometry, camera, bc.Options(pitch_delta=0.0, time_offset=0.0, min_obs=3))
    lidar = cloud.points[(cloud.points[:, 2] > 0.5) & (cloud.points[:, 2] < 0.7), :2]
    plan, report = bc.render_plan(cloud.points, cloud.colors, lidar, np.zeros(2), scans=20)
    assert plan.ndim == 3 and plan.shape[2] == 3
    assert report["free_m"]["front"] + report["free_m"]["back"] == pytest.approx(3.0, abs=0.08)
    assert report["free_m"]["left"] + report["free_m"]["right"] == pytest.approx(2.5, abs=0.08)
    dark = np.all(plan < 40, axis=2).mean()
    assert 0.01 < dark < 0.3


@pytest.mark.parametrize(
    ("offset_ns", "expected"),
    [
        (-100_000_001, None),
        (-100_000_000, b"first"),
        (200_000_000, None),
        (400_000_000, b"last"),
        (500_000_001, None),
    ],
)
def test_missing_and_boundary_rgb_keep_the_depth(monkeypatch, offset_ns, expected):
    start = 1_797_864_800_000_000_000
    raw = [(start + offset_ns, "optical", "16UC1", b"depth", 1, 1)]
    rgb = [(start, "optical", b"first"), (start + 400_000_000, "optical", b"last")]
    pixels = np.ones((1, 1), dtype=np.float32)
    monkeypatch.setattr(bc, "decode_depth", lambda *args: pixels)
    decoded = []

    def decode(raw_jpeg):
        decoded.append(raw_jpeg)
        return raw_jpeg

    frames, missing = bc.recorded_frames(raw, rgb, decode)
    assert missing == int(expected is None)
    assert len(frames) == 1 and frames[0].depth() is pixels
    assert decoded == []
    assert frames[0].color() == expected
    assert decoded == ([] if expected is None else [expected])


def test_rgb_tie_prefers_earlier_and_no_color_stream_keeps_all_frames():
    stamps = [100_000_000, 200_000_000]
    depth = [(t, "optical", "16UC1", b"raw", 1, 1) for t in stamps]
    rgb = [(0, "optical", b"older"), (200_000_000, "optical", b"newer")]
    frames, missing = bc.recorded_frames(depth, rgb, bytes)
    assert missing == 0 and [frame.color() for frame in frames] == [b"older", b"newer"]
    frames, missing = bc.recorded_frames(depth, [], bytes)
    assert missing == 2 and [frame.color() for frame in frames] == [None, None]


def test_color_outage_keeps_surface_in_camera_coordinates(monkeypatch):
    depth = np.ones((4, 4), dtype=np.float32)
    monkeypatch.setattr(bc, "decode_depth", lambda *args: depth)
    raw = [(1_000_000_000, "optical", "16UC1", b"depth", 4, 4)]
    colors = [(0, "optical", b"old JPEG")]
    frames, missing = bc.recorded_frames(raw, colors, lambda _: pytest.fail("stale JPEG was decoded"))
    k = np.array([[8.0, 0.0, 1.5], [0.0, 8.0, 1.5], [0.0, 0.0, 1.0]])
    camera = bc.Camera(np.eye(4), k, (4, 4), color_k=k, color_size=(4, 4))
    points, rgb = bc.frame_in_base(frames[0], camera, bc.Options(stride=1))
    expected, _, _ = bc.depth_to_points(depth, k, (4, 4), 1, 0.35, 4.0)
    assert missing == 1 and len(points) == 16
    np.testing.assert_array_equal(points, expected)
    np.testing.assert_array_equal(rgb, np.full((16, 3), 160, np.uint8))
