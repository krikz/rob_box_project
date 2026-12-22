"""Детекции камеры → кадр слоя; клетка карты (ADR-0169 §2.3, #4369)."""

from __future__ import annotations

import math

import pytest

from rob_box_perception.map_layer import Detection, MapFrame, ViewParams, frame_from_detections

from .scene import free_grid, pose

VIEW = ViewParams()
WIDTH = 1280.0
CAMERA = pose(0.0, 0.0)


def _frame(*detections: Detection) -> MapFrame:
    return frame_from_detections(7.0, CAMERA, detections, WIDTH, VIEW)


def _box(class_name: str = "couch", center_px: float = 640.0, width_px: float = 200.0, **fields) -> Detection:
    place = {"x": 2.0, "y": 0.5, "distance_m": 2.1, "depth_m": 2.0, **fields}
    return Detection(class_name, center_px, width_px, **place)


@pytest.mark.parametrize(
    "center_px, width_px, cut",
    [
        (640.0, 200.0, False),
        (110.0, 200.0, True),
        (1170.0, 200.0, True),
        (125.0, 200.0, False),
        (640.0, 1100.0, True),
    ],
    ids=["посередине", "упёрлась слева", "упёрлась справа", "у края", "во весь кадр"],
)
def test_box_cut_off_by_the_frame(center_px, width_px, cut):
    (observation,) = _frame(_box(center_px=center_px, width_px=width_px)).observations
    assert observation.cut_off is cut


def test_thing_becomes_an_observation():
    """fx камеры — 919 px: рамка 460 px в двух метрах — предмет в метр."""
    frame = _frame(_box(width_px=459.5, map_status="no_transform"))
    (observation,) = frame.observations
    assert (frame.stamp, frame.camera, frame.blockers) == (7.0, CAMERA, ())
    assert (observation.class_name, observation.x, observation.y, observation.distance_m) == ("couch", 2.0, 0.5, 2.1)
    assert (observation.position_valid, observation.map_status) == (True, "no_transform")
    assert observation.extent_m == pytest.approx(1.0, abs=0.01)


def test_person_becomes_a_blocker():
    """Пеленг — плюсом влево, как курс."""
    frame = _frame(_box("person", 0.0), _box("person", WIDTH), _box("person", WIDTH / 2.0))
    left, right, middle = frame.blockers
    assert frame.observations == ()
    assert left.bearing == pytest.approx(-right.bearing)
    assert math.degrees(left.bearing) == pytest.approx(34.85, abs=0.3)
    assert math.degrees(left.half_width) == pytest.approx(4.2, abs=0.2)
    assert (middle.bearing, middle.distance_m) == (pytest.approx(0.0), 2.1)


def test_person_without_a_place_blocks_at_any_distance():
    """Глубины нет: ``Observation.msg`` отдаёт −1 и NaN."""
    lost = {"x": math.nan, "y": math.nan, "distance_m": -1.0, "depth_m": math.nan, "position_valid": False}
    (blocker,) = _frame(_box("person", **lost)).blockers
    assert blocker.distance_m == 0.0


@pytest.mark.parametrize(
    "x, y, is_free",
    [(0.0, 0.0, True), (1.0, 1.0, False), (2.0, 2.0, False), (3.0, 3.0, True), (50.0, 0.0, False), (-50.0, 0.0, False)],
    ids=["пол", "стена", "не снято", "почти свободно", "за картой справа", "за картой слева"],
)
def test_only_seen_floor_is_free(x, y, is_free):
    grid = free_grid([(1.0, 1.0, 100), (2.0, 2.0, -1), (3.0, 3.0, 20)])
    assert grid.is_free(x + 0.01, y + 0.01, VIEW.occupied_from) is is_free


def test_wrong_camera_is_refused():
    with pytest.raises(ValueError, match="camera_hfov_rad"):
        ViewParams(camera_hfov_rad=4.0)
