"""Миры сима: файлы worlds/*.sdf = генератор, и размеры те, что заявлены.

План docs/research/2026-11-04-gazebo-sim-navigation.md §5, §6 шаг 3. Проверяется
геометрия, которую увидит Gazebo (коробки, прочитанные обратно из SDF), а не текст.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest
import yaml
from rob_box_sim.geometry2d import ROBOT_BODY_BOTTOM_Z, SIM_LIDAR_Z, Pose2D, clearance
from rob_box_sim.world_sdf import boxes_from_sdf, gap_between, load_world_boxes

from rob_box_sim import worlds_catalog as wc

REPO = Path(__file__).resolve().parents[3]
WORLDS = REPO / "src" / "rob_box_sim" / "worlds"
LIDAR_RANGE_MAX = 10.0  # rob_box.xacro, сим-ветка gpu_lidar


@pytest.mark.parametrize("name", sorted(wc.CATALOG))
def test_committed_world_equals_generator(name):
    committed = (WORLDS / f"{name}.sdf").read_text(encoding="utf-8").replace("\r\n", "\n")
    assert committed == wc.CATALOG[name].sdf(), f"перегенерируй: python3 -m rob_box_sim.worlds_catalog {WORLDS}"


@pytest.mark.parametrize("name", sorted(wc.CATALOG))
def test_spawn_point_is_free(name):
    boxes = load_world_boxes(WORLDS / f"{name}.sdf")
    assert clearance(Pose2D(0, 0, 0), boxes) > 0.1


def test_polygon_gaps_are_as_declared():
    boxes = load_world_boxes(WORLDS / "polygon.sdf")
    for x, gap in wc.POLYGON_GAPS:
        assert gap_between(boxes, x) == [pytest.approx(gap)], x


def test_turn90_corridor_width():
    boxes = load_world_boxes(WORLDS / "turn90.sdf")
    # ветка A: поперёк по Y на x=1; ветка B: поперёк по X на y=3
    a = [b for b in boxes if b.sx > b.sy and b.cx - b.sx / 2 <= 1.0 <= b.cx + b.sx / 2]
    a_edges = sorted(b.cy for b in a)
    assert a_edges[1] - a_edges[0] - 0.1 == pytest.approx(wc.TURN90_WIDTH)
    b = [b for b in boxes if b.sy > b.sx and b.cy - b.sy / 2 <= 3.0 <= b.cy + b.sy / 2]
    b_edges = sorted(x.cx for x in b)
    assert b_edges[1] - b_edges[0] - 0.1 == pytest.approx(wc.TURN90_WIDTH)


def test_corridor_ends_out_of_lidar_range_on_drive_segment():
    boxes = load_world_boxes(WORLDS / "corridor.sdf")
    ends = [b for b in boxes if b.sy < 2 and b.sx < 0.2]
    assert len(ends) == 2
    for x in (0.0, 10.0):  # участок езды сценариев
        for e in ends:
            assert abs(e.cx - x) > LIDAR_RANGE_MAX


def test_low_obstacle_is_below_lidar_but_hits_body():
    boxes = load_world_boxes(WORLDS / "low_obstacle.sdf")
    low = [b for b in boxes if b.height < 0.5]
    assert len(low) == 1
    assert ROBOT_BODY_BOTTOM_Z < low[0].height < SIM_LIDAR_Z
    # и стоит на прямой от спавна к цели (5, 0)
    assert abs(low[0].cy) < low[0].sy / 2 and 0 < low[0].cx < 5


def test_low_behind_is_the_same_trouble_on_the_way_back():
    (low,) = [b for b in load_world_boxes(WORLDS / "low_behind.sdf") if b.height < 0.5]
    assert ROBOT_BODY_BOTTOM_Z < low.height < SIM_LIDAR_Z
    # на прямой от спавна к цели (-2.8, 0)
    assert abs(low.cy) < low.sy / 2 and -2.8 < low.cx < 0


def test_sdf_parser_composes_model_link_collision_poses():
    text = """<sdf version="1.8"><world name="w">
      <model name="m"><pose>1 0 0 0 0 1.5707963</pose>
        <link name="l"><pose>2 0 0 0 0 0</pose>
          <collision name="c"><pose>0 0 0.25 0 0 0</pose>
            <geometry><box><size>1 2 0.5</size></box></geometry></collision>
          <collision name="p"><geometry><plane><normal>0 0 1</normal></plane></geometry></collision>
        </link></model></world></sdf>"""
    (box,) = boxes_from_sdf(text)
    assert (box.cx, box.cy) == pytest.approx((1.0, 2.0), abs=1e-6)
    assert box.yaw == pytest.approx(math.pi / 2, abs=1e-6)
    assert box.height == pytest.approx(0.5)


def test_compose_selects_world_by_env_and_mounts_worlds():
    class _L(yaml.SafeLoader):
        pass

    _L.add_constructor("!override", lambda loader, node: loader.construct_sequence(node))
    compose = yaml.load((REPO / "docker" / "sim" / "compose.yaml").read_text(encoding="utf-8"), Loader=_L)  # noqa: S506
    gz = compose["services"]["gazebo"]
    assert "world:=/sim_worlds/${SIM_WORLD:-polygon}.sdf" in gz["command"]
    assert "../../src/rob_box_sim/worlds:/sim_worlds:ro" in gz["volumes"]


def test_single_link_world_keeps_same_geometry():
    """Большой мир (карта робота) пишется одним звеном — геометрия та же, что по звену на коробку."""
    from rob_box_sim.world_sdf import render_world

    world = wc.CATALOG["polygon"]
    many = sorted((round(b.cx, 3), round(b.cy, 3), b.sx, b.sy, b.height) for b in boxes_from_sdf(world.sdf()))
    one_text = render_world("p", world.boxes, "x", single_link=True)
    one = sorted((round(b.cx, 3), round(b.cy, 3), b.sx, b.sy, b.height) for b in boxes_from_sdf(one_text))
    assert one == many
    assert one_text.count("<link ") == 2  # пол + walls


def test_dead_end_turn_circle_is_about_rear_axle_not_base_footprint():
    """Разворот в симе идёт вокруг задней оси, не вокруг base_footprint (#4377, #4475).

    Круг углов вокруг base_footprint — 0.4306 м, и тест, который мерил его, говорил
    «в тупике 1.1 м свободно» (~0.12 м до стены). HIL 09.11: центр (−0.144, 0.000),
    нос заметает 0.5426 м — до стены тупика 7.5 мм, а не 12 см.
    """
    from rob_box_sim.geometry2d import ROBOT_FOOTPRINT as fp

    about_base = max(
        math.hypot(x, y) for x in (fp.x_min, fp.x_max) for y in (fp.y_min, fp.y_max)
    )
    assert about_base == pytest.approx(0.4306, abs=1e-3)
    assert wc.TURN_CENTER_X == pytest.approx(-0.144)
    assert wc.turn_swept_radius() == pytest.approx(0.5426, abs=1e-3)
    assert wc.turn_swept_radius() > about_base


def test_dead_end_robot_can_turn_by_body_but_not_with_big_padding():
    """Тупик: круг вокруг задней оси почти касается стены; padding 0.10 его пересекает.

    Зазор корпуса на спавне (base_footprint стоит) > 0.1 м — это не зазор разворота.
    Зазор разворота считает turn_body_clearance: ось стоит, корпус ходит вокруг нее.
    """
    from rob_box_sim.geometry2d import ROBOT_FOOTPRINT as fp

    boxes = load_world_boxes(WORLDS / "dead_end.sdf")
    side = [b for b in boxes if b.sx > b.sy]
    assert len(side) == 2
    inner = min(abs(b.cy) - b.sy / 2 for b in side)
    assert 2 * inner == pytest.approx(wc.DEAD_END_WIDTH, abs=1e-3)
    end = max((b for b in boxes if b.sy > b.sx), key=lambda b: b.cx)
    assert end.cx - end.sx / 2 - fp.x_max == pytest.approx(wc.DEAD_END_FRONT, abs=1e-3)
    swept = wc.turn_swept_radius()
    assert inner - swept == pytest.approx(
        0.0074, abs=1e-3
    )  # по корпусу — миллиметры, не 0.12 м
    assert inner - swept > 0  # корпус стену не пересекает
    assert inner - (swept + 0.10 * math.sqrt(2)) < 0  # padding 0.10: по costmap — нет
    assert wc.turn_body_clearance(boxes) == pytest.approx(inner - swept, abs=1e-3)
    for yaw in (0.0, 0.7, 1.5708, 2.4, 3.1416):
        assert clearance(Pose2D(0, 0, yaw), boxes) > 0.1  # спавн, не разворот
