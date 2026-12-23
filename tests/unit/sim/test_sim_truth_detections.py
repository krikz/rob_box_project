"""Детектор по правде мира (#4369, ADR-0169 §7.1): что камера видит среди коробок и что он об этом расскажет."""

from __future__ import annotations

import math

import numpy as np
import pytest
from rob_box_perception.observation_geometry import estimate_position
from rob_box_sim.geometry2d import Box, Pose2D
from rob_box_sim.robot_camera import CAMERA, CAMERA_HFOV, CAMERA_Z
from rob_box_sim.truth_detections import COLUMN_PX, FOCAL_PX, IMAGE_WIDTH, DetectorParams, TruthCamera

EXACT = DetectorParams(noise_m=0.0, miss_share=0.0, false_per_frame=0.0)
#: Камера стоит в начале координат и смотрит вдоль x.
ROBOT = CAMERA.inverse()
DESK = Box("desk", 3.0, 0.0, 0.6, 1.4, 1.0)
WALL = Box("wall", 2.0, 0.0, 0.1, 4.0, 1.0)


def _camera(*boxes: Box, params: DetectorParams = EXACT) -> TruthCamera:
    return TruthCamera(boxes, {"desk": "dining table"}, params, seed=1)


def _shifted(box: Box, y: float) -> Box:
    return Box(box.name, box.cx, y, box.sx, box.sy, box.height)


def test_point_is_on_the_face_toward_the_camera():
    camera = _camera(DESK)
    [found] = camera.frame(5.0, camera.look(ROBOT), ROBOT, "ok").detections
    assert found.class_name == "dining table"
    assert (found.place.x, found.place.y) == pytest.approx((2.7, 0.0), abs=0.01)


@pytest.mark.parametrize("yaw", [0.0, 0.5, -0.5])
def test_frame_reaches_from_corner_to_corner(yaw):
    desk = Box("desk", 3.0, 0.3, 0.6, 1.4, 1.0, yaw=yaw)
    [sight] = _camera(desk).look(ROBOT).sights
    corners_px = [IMAGE_WIDTH / 2 - FOCAL_PX * y / x for x, y in desk.corners()]
    edges_px = sight.center_px - sight.width_px / 2, sight.center_px + sight.width_px / 2
    assert edges_px == pytest.approx((min(corners_px), max(corners_px)), abs=COLUMN_PX)


@pytest.mark.parametrize("y", [-1.0, 0.0, 1.0])
def test_point_is_the_one_the_robot_would_get(y):
    """Середина обращённой к камере грани — и здесь, и у ``estimate_position`` робота по той же глубине."""
    view = _camera(_shifted(DESK, y), Box("far wall", 5.0, 0.0, 0.1, 9.0, 1.0)).look(ROBOT)
    [sight] = view.sights
    depth_mm = np.tile(np.repeat(view.depth_m * 1000.0, COLUMN_PX), (40, 1)).astype(np.uint16)
    intrinsics = (FOCAL_PX, FOCAL_PX, IMAGE_WIDTH / 2, 20.0)
    right, _, ahead = estimate_position(depth_mm, intrinsics, (sight.center_px, 20.0, sight.width_px, 20.0)).position
    assert (sight.depth_m, sight.left_m) == pytest.approx((2.7, y), abs=0.05)
    assert (ahead, -right) == pytest.approx((sight.depth_m, sight.left_m), abs=0.01)


def test_wall_hides_what_is_behind_it():
    assert _camera(DESK, WALL).look(ROBOT).sights == ()


@pytest.mark.parametrize("wall_y", [2.0, -2.0], ids=["left half", "right half"])
def test_half_hidden_desk_shows_half(wall_y):
    [sight] = _camera(DESK, _shifted(WALL, wall_y)).look(ROBOT).sights
    assert sight.share == pytest.approx(0.5, abs=0.02)
    assert sight.left_m * wall_y < 0.0


def test_desk_past_the_edge_of_the_frame_shows_a_part():
    edge_y = 2.7 * math.tan(CAMERA_HFOV / 2)
    [sight] = _camera(_shifted(DESK, edge_y)).look(ROBOT).sights
    assert 0.3 < sight.share < 0.7
    assert sight.center_px - sight.width_px / 2 == 0.0


def test_box_below_the_camera_is_not_seen_and_hides_nothing():
    low = Box("desk", 2.0, 0.0, 0.1, 4.0, CAMERA_Z - 0.01)
    [sight] = _camera(low, DESK).look(ROBOT).sights
    assert sight.depth_m == pytest.approx(2.7, abs=0.01)


def test_nothing_is_seen_behind_the_back():
    assert _camera(Box("desk", -2.0, 0.0, 0.6, 1.4, 1.0)).look(ROBOT).sights == ()


@pytest.mark.parametrize(
    "box, params",
    [
        (Box("desk", 6.5, 0.0, 0.6, 1.4, 1.0), DetectorParams(0.0, 0.0, 0.0, range_m=6.0)),
        (_shifted(DESK, 2.7 * math.tan(CAMERA_HFOV / 2)), DetectorParams(0.0, 0.0, 0.0, min_visible_share=0.8)),
    ],
    ids=["too far", "too little is visible"],
)
def test_detector_does_not_find(box, params):
    camera = _camera(box, params=params)
    assert camera.frame(5.0, camera.look(ROBOT), ROBOT, "ok").detections == ()


def test_localization_error_reaches_the_point():
    """Кадр снят из истинной позы, а точку робот ставит оттуда, где себя считает."""
    camera = _camera(DESK)
    lost = Pose2D(10.0, 5.0, math.pi / 2)
    frame = camera.frame(5.0, camera.look(ROBOT), lost.compose(ROBOT), "ok")
    assert frame.camera == pytest.approx((10.0, 5.0, math.pi / 2))
    [found] = frame.detections
    assert (found.place.x, found.place.y) == pytest.approx((10.0, 7.7), abs=0.01)


def test_robot_without_a_place_tells_what_it_sees_but_not_where():
    camera = _camera(DESK)
    frame = camera.frame(5.0, camera.look(ROBOT), None, "no_transform")
    assert (frame.camera, frame.camera_status) == (None, "no_transform")
    assert [(one.class_name, one.place) for one in frame.detections] == [("dining table", None)]


def test_misses_false_frames_and_noise_are_as_asked():
    camera = _camera(DESK, params=DetectorParams(noise_m=0.1, miss_share=0.25, false_per_frame=0.1))
    view = camera.look(ROBOT)
    found = [one for _ in range(4000) for one in camera.frame(5.0, view, ROBOT, "ok").detections]
    [sight] = view.sights
    real = [one for one in found if one.center_px == sight.center_px]
    assert len(real) / 4000 == pytest.approx(0.75, abs=0.03)
    assert (len(found) - len(real)) / 4000 == pytest.approx(0.1, abs=0.02)
    assert np.std([one.place.x for one in real]) == pytest.approx(0.1, abs=0.01)
