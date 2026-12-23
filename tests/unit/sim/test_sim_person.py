"""Человек стенда слежения (#6080): ходьба, модель, мост, launch и compose говорят об одном и том же."""

from __future__ import annotations

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
SIM_PACKAGE = REPO / "src" / "rob_box_sim"
sys.path.insert(0, str(SIM_PACKAGE))

from rob_box_sim import walking_person  # noqa: E402
from rob_box_sim.follow_scene import CAMERA_Z  # noqa: E402
from rob_box_sim.geometry2d import SIM_LIDAR_Z  # noqa: E402

MODEL = ET.parse(SIM_PACKAGE / "config" / "person.sdf").find("model")
BRIDGE = yaml.safe_load((SIM_PACKAGE / "config" / "bridge_person.yaml").read_text(encoding="utf-8"))
LAUNCH = (SIM_PACKAGE / "launch" / "sim.launch.py").read_text(encoding="utf-8")


# ── Ходьба ───────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("value", "point"), [("1.5,0", (1.5, 0.0)), (" -1, 2.5 ", (-1.0, 2.5)), ("", None)])
def test_place_of_the_person_comes_from_the_environment(value, point):
    assert walking_person.spawn_point({"SIM_PERSON": value}) == point
    assert walking_person.spawn_point({}) is None


@pytest.mark.parametrize("value", ["1.5", "1,2,3", "дверь"])
def test_broken_place_is_an_error_not_a_scene_without_the_person(value):
    with pytest.raises(ValueError, match="SIM_PERSON="):
        walking_person.spawn_point({"SIM_PERSON": value})


def test_person_waits_walks_the_legs_and_stands_at_the_end():
    walk = walking_person.Walk(((1.0, 0.0), (3.0, 0.0), (3.0, 1.0)), speed=0.5, start=10.0)
    assert walk.end == 16.0
    assert walk.at(9.0) == ((1.0, 0.0), (0.0, 0.0))
    assert walk.at(12.0) == ((2.0, 0.0), (0.5, 0.0))
    assert walk.at(15.0) == (pytest.approx((3.0, 0.5)), pytest.approx((0.0, 0.5)))
    assert walk.at(99.0) == ((3.0, 1.0), (0.0, 0.0))


def test_command_brings_the_person_back_to_the_route():
    """Модель ведут скоростью: без возврата ошибка каждого шага копилась бы, и человек ушёл бы с маршрута."""
    walk = walking_person.Walk(((0.0, 0.0), (10.0, 0.0)), speed=0.5, start=0.0)
    assert walk.command(4.0, (2.0, 0.0)) == pytest.approx((0.5, 0.0))
    vx, vy = walk.command(4.0, (1.9, 0.1))
    assert vx > 0.5 and vy < 0.0
    x, y, t, step = -0.2, 0.3, 0.0, 0.05
    while t < 5.0:
        vx, vy = walk.command(t, (x, y))
        x, y, t = x + vx * step, y + vy * step, t + step
    assert (x, y) == pytest.approx((2.5, 0.0), abs=0.03)


# ── Модель и мост ────────────────────────────────────────────────────────────


def test_model_is_a_visible_pillar_that_pushes_nobody():
    link = MODEL.find("link")
    assert MODEL.findall(".//collision") == []
    assert link.findtext("gravity") == "false"  # без коллизии пол не держит
    cylinder = link.find("visual/geometry/cylinder")
    assert float(cylinder.findtext("radius")) == walking_person.PERSON_RADIUS_M
    middle, half = float(link.findtext("pose").split()[2]), float(cylinder.findtext("length")) / 2
    # Лидару и камере он виден, а до пола не достаёт: видимая геометрия пола ни с чем не пересекается.
    assert 0.0 < middle - half < 0.05
    assert middle + half > max(SIM_LIDAR_Z, CAMERA_Z) + 0.5


def test_bridge_joins_the_topics_of_the_model_and_of_the_bench():
    name = MODEL.get("name")
    plugins = {plugin.get("name").rpartition("::")[2]: plugin for plugin in MODEL.findall("plugin")}
    assert set(plugins) == {"VelocityControl", "OdometryPublisher"}
    speed, place = BRIDGE
    # VelocityControl слушает /model/<имя модели>/cmd_vel
    assert (speed["ros_topic_name"], speed["gz_topic_name"], speed["direction"]) == (
        walking_person.PERSON_CMD_TOPIC,
        f"/model/{name}/cmd_vel",
        "ROS_TO_GZ",
    )
    assert (place["ros_topic_name"], place["gz_topic_name"], place["direction"]) == (
        walking_person.PERSON_ODOM_TOPIC,
        plugins["OdometryPublisher"].findtext("odom_topic"),
        "GZ_TO_ROS",
    )


def test_person_appears_by_the_variable_and_never_on_the_hil_stand():
    text = (REPO / "docker" / "sim" / "compose.yaml").read_text(encoding="utf-8")
    compose = yaml.safe_load(text.replace("!override", ""))
    assert compose["x-sim-env"]["SIM_PERSON"] == "${SIM_PERSON:-}"  # по умолчанию человека нет
    block = LAUNCH[LAUNCH.index("person_at = spawn_point(os.environ)") : LAUNCH.index("def spawner(name)")]
    assert "[] if person_at is None else [" in block
    assert block.count("condition=UnlessCondition(hil),") == block.count("Node(") == 2
    assert f'"-name", "{MODEL.get("name")}"' in block
    assert '"config", "person.sdf"' in block and '"config", "bridge_person.yaml"' in block
