"""Поза станции зарядки по меткам на потолке (#6302): раскладка, поза робота по меткам, поза станции в корпусе."""

from __future__ import annotations

import json
import math

import pytest

from rob_box_perception.ceiling_relocalization import CeilingTag, compose2d, tag_in_map
from rob_box_perception.dock_ceiling_pose import (
    dock_in_base,
    mean_pose,
    parse_dock_layout,
    robot_in_dock,
    static_chain,
)
from rob_box_perception.tag_relocalization import Transform

HALF = math.sqrt(0.5)
LAYOUT = {
    "version": 1,
    "frame": "dock",
    "family": "36h11",
    "tags": {
        "100": {"x": -0.17, "y": 0.065, "z": 2.5, "yaw": 0.0},
        "101": {"x": 0.28, "y": 0.065, "z": 2.5, "yaw": 0.4},
    },
}


def _tag_in_base(tag: CeilingTag, robot: tuple[float, float, float]) -> Transform:
    """Что увидит робот из позы ``robot``: метка смотрит вниз, ось x - курс верха плюс 90 градусов, ось z - вверх."""
    dx, dy = tag.x - robot[0], tag.y - robot[1]
    c, s = math.cos(robot[2]), math.sin(robot[2])
    axis = tag.yaw + math.pi / 2 - robot[2]
    # x метки -> axis, z -> +Z корпуса: это поворот вокруг вертикали.
    return Transform(c * dx + s * dy, -s * dx + c * dy, tag.z, (0.0, 0.0, math.sin(axis / 2), math.cos(axis / 2)))


def test_layout_is_read_in_the_dock_frame():
    tags = parse_dock_layout(json.dumps(LAYOUT))
    assert tags[101] == CeilingTag(0.28, 0.065, 2.5, 0.4)


@pytest.mark.parametrize(
    ("change", "reason"),
    [
        ({"frame": "map"}, "кадр раскладки 'map'"),
        ({"tags": {}}, "нет меток"),
        ({"tags": {"100": {"x": 1.0, "y": 0.0, "z": 2.5}}}, "метка 100: нет поля 'yaw'"),
        ({"tags": {"100": {"x": float("nan"), "y": 0.0, "z": 2.5, "yaw": 0.0}}}, "метка 100: не число"),
    ],
)
def test_bad_layout_is_refused_with_a_reason(change, reason):
    """По раскладке робот едет назад: битая или чужая - отказ, а не догадка."""
    with pytest.raises(ValueError, match=reason):
        parse_dock_layout(json.dumps({**LAYOUT, **change}))


@pytest.mark.parametrize("robot", [(0.0, 0.0, 0.0), (0.9, -0.12, 0.2), (1.0, 0.05, math.pi), (0.4, 0.1, -3.0)])
def test_robot_pose_is_recovered_from_any_tag_and_from_both(robot):
    tags = parse_dock_layout(json.dumps(LAYOUT))
    seen = [(tag_id, _tag_in_base(tag, robot)) for tag_id, tag in tags.items()]
    for part in (seen[:1], seen[1:], seen):
        x, y, yaw = robot_in_dock(tags, part)
        assert (x, y) == pytest.approx(robot[:2], abs=1e-9)
        assert math.cos(yaw - robot[2]) == pytest.approx(1.0, abs=1e-12)


def test_simulated_view_agrees_with_the_relocalization_math():
    """Тест видит метку так же, как рабочий модуль: обратная к ней функция возвращает метку на место."""
    tag, robot = CeilingTag(0.28, 0.065, 2.5, 0.4), (0.9, -0.12, 0.2)
    back = tag_in_map(robot, _tag_in_base(tag, robot))
    assert (back.x, back.y, back.yaw) == pytest.approx((tag.x, tag.y, tag.yaw), abs=1e-9)


def test_foreign_ceiling_tags_are_skipped():
    tags = parse_dock_layout(json.dumps(LAYOUT))
    stranger = (7, Transform(0.0, 0.0, 2.0))
    assert robot_in_dock(tags, [stranger]) is None
    known = (100, _tag_in_base(tags[100], (0.5, 0.0, 0.0)))
    assert robot_in_dock(tags, [stranger, known])[0] == pytest.approx(0.5)


def test_dock_pose_in_base_closes_the_loop_and_looks_into_the_station():
    """Станция в кадре dock - начало координат, курс внутрь (назад у стоящего робота)."""
    assert dock_in_base((0.0, 0.0, 0.0)) == pytest.approx((0.0, 0.0, math.pi))
    for robot in ((0.9, -0.12, 0.2), (1.0, 0.05, math.pi)):
        x, y, yaw = compose2d(robot, dock_in_base(robot))
        assert (x, y) == pytest.approx((0.0, 0.0), abs=1e-9)
        assert math.cos(yaw - math.pi) == pytest.approx(1.0, abs=1e-12)


def test_mean_course_does_not_break_at_pi():
    x, y, yaw = mean_pose([(0.0, 0.0, math.pi - 0.02), (0.2, 0.4, -math.pi + 0.04)])
    assert (x, y) == pytest.approx((0.1, 0.2))
    assert math.degrees(abs(yaw)) == pytest.approx(180.0 - math.degrees(0.01), abs=1e-6)


def test_static_chain_goes_through_links_and_stops_on_a_gap():
    quarter = (0.0, 0.0, HALF, HALF)
    links = {
        "base_link": ("base_footprint", Transform(0.0, 0.0, 0.11)),
        "ceiling_camera_link": ("base_link", Transform(-0.17, 0.065, 0.46)),
        "ceiling_camera_optical_frame": ("ceiling_camera_link", Transform(0.0, 0.0, 0.0, quarter)),
    }
    found = static_chain(links, "base_footprint", "ceiling_camera_optical_frame")
    assert (found.x, found.y, found.z) == pytest.approx((-0.17, 0.065, 0.57))
    assert found.rotate((1.0, 0.0, 0.0)) == pytest.approx((0.0, 1.0, 0.0), abs=1e-9)
    assert static_chain(links, "map", "ceiling_camera_optical_frame") is None
    assert static_chain({"a": ("b", Transform(0, 0, 0)), "b": ("a", Transform(0, 0, 0))}, "map", "a") is None
