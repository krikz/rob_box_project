"""Дальномеры у пола в симе (#6972): URDF, мост, launch, compose и карты Nav2 говорят об одном и том же.

Датчики в собранном URDF проверяет src/rob_box_description/test/test_xacro_sim_arg.py (ему нужен xacro из ROS), расчёт
облаков - test_sim_tof_cloud.py. Здесь - согласие имён и чисел, без ROS и docker.
"""

from __future__ import annotations

import math
import re
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "src" / "rob_box_sim"))

from rob_box_sim import tof_cloud  # noqa: E402

XACRO = (REPO / "src" / "rob_box_description" / "urdf" / "rob_box.xacro").read_text(encoding="utf-8")
LAUNCH = (REPO / "src" / "rob_box_sim" / "launch" / "sim.launch.py").read_text(encoding="utf-8")
BRIDGE = yaml.safe_load((REPO / "src" / "rob_box_sim" / "config" / "bridge_tof.yaml").read_text(encoding="utf-8"))
NAV2_OVERLAY = REPO / "src" / "rob_box_sim" / "config" / "nav2" / "tof.yaml"
ROBOT_NAV2 = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"


def _compose(name: str) -> dict:
    return yaml.safe_load((REPO / "docker" / "sim" / name).read_text(encoding="utf-8").replace("!override", ""))


def _costmap(path: Path, name: str) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))[name][name]["ros__parameters"]


def _optenv(name: str) -> str:
    return re.search(rf"\$\(optenv {name} ([^)]+)\)", XACRO).group(1)


def test_bridge_carries_every_sensor_of_the_urdf_into_one_topic():
    sensors = re.findall(r'<xacro:sim_tof_sensor name="(\w+)"', XACRO)
    assert len(sensors) == len(set(sensors)) == 8
    # облако gpu_lidar - в <тема датчика>/points
    assert "<topic>tof/${name}</topic>" in XACRO
    assert sorted(entry["gz_topic_name"] for entry in BRIDGE) == sorted(f"/tof/{name}/points" for name in sensors)
    for entry in BRIDGE:
        assert entry["ros_topic_name"] == tof_cloud.RAW_TOPIC
        assert (entry["ros_type_name"], entry["direction"]) == ("sensor_msgs/msg/PointCloud2", "GZ_TO_ROS")


def test_defaults_of_the_urdf_compose_and_the_cloud_node_agree():
    environment = _compose("compose.yaml")["x-sim-env"]
    assert environment["SIM_TOF"] == "${SIM_TOF:-}"  # без флага датчиков нет, как на роботе
    defaults = {
        "SIM_TOF_HEIGHT": ("--height", tof_cloud.DEFAULT_HEIGHT_M),
        "SIM_TOF_PITCH_DEG": ("--pitch-deg", tof_cloud.DEFAULT_PITCH_DEG),
        "SIM_TOF_RANGE": ("--range", tof_cloud.DEFAULT_RANGE_M),
    }
    for name, (option, value) in defaults.items():
        assert environment[name] == f"${{{name}:-{_optenv(name)}}}"
        assert float(_optenv(name)) == value
        # узел вычитает пол и чистит карту по той же высоте, наклону и дальности, с какими датчик стоит в URDF
        assert f'"{option}", os.environ.get("{name}", "{_optenv(name)}")' in LAUNCH


def test_rays_of_the_urdf_lie_on_the_centres_and_borders_of_the_zones():
    properties = dict(re.findall(r'<xacro:property name="(tof_ray\w+)" value="([^"]+)"/>', XACRO))
    assert int(properties["tof_rays"]) == tof_cloud.RAYS
    edge = float(re.fullmatch(r"\$\{radians\(([\d.]+)\)\}", properties["tof_ray_edge"]).group(1))
    assert math.radians(edge) == pytest.approx(tof_cloud.ZONES * tof_cloud.ZONE_RAD / 2)


def test_one_variable_turns_on_the_sensors_and_their_clouds_but_not_on_the_hil_stand():
    # Аргумент launch оверлей съёмки (compose.video.yaml, своя команда) потерял бы: датчики есть, облаков нет.
    # HIL: карты строит nav2 робота, а кадров tof_* в его URDF нет - облака там некому и не к чему привязать.
    assert '<xacro:arg name="sim_tof" default="$(optenv SIM_TOF none)"/>' in XACRO
    condition = """"'", os.environ.get("SIM_TOF", ""), "' in ('2', '4', '8') and '", hil, "' != 'true'","""
    assert condition in LAUNCH
    block = LAUNCH[LAUNCH.index("bridge_tof = Node(") : LAUNCH.index("# HIL: сырой /clock Gazebo")]
    assert block.count("condition=tof,") == 2


def test_nav2_reads_the_topics_of_the_cloud_node():
    local = _costmap(NAV2_OVERLAY, "local_costmap")["voxel_layer"]
    layer = _costmap(NAV2_OVERLAY, "global_costmap")["tof_layer"]
    for sources in (local, layer):
        mark, clear = sources["tof_mark"], sources["tof_clear"]
        assert (mark["topic"], mark["marking"], mark["clearing"]) == (tof_cloud.POINTS_TOPIC, True, False)
        assert (clear["topic"], clear["marking"], clear["clearing"]) == (tof_cloud.CLEAR_TOPIC, False, True)
        # все датчики - одной темой: с нулевым сроком карта помнила бы один последний из восьми
        assert mark["observation_persistence"] > 0 and clear["observation_persistence"] > 0
        # пол целью не считается, а конец чистящего луча в полу не отбрасывается
        assert mark["min_obstacle_height"] > 0 > clear["min_obstacle_height"]
        assert clear["max_obstacle_height"] >= 2.0  # умолчание источника - 0.0: чистки не было бы вовсе


def test_floor_is_below_the_mark_threshold_of_the_maps():
    """Высота в картах - от base_footprint, а пол выше него на tof_floor_z: порог - 5 см над полом, не над нулём."""
    floor = float(re.search(r'<xacro:property name="tof_floor_z" value="([^"]+)"/>', XACRO).group(1))
    front_axles = re.findall(r'<xacro:wheel name="\w+_front_wheel"[^>]*?origin_xyz="\S+ \S+ (\S+)"', XACRO)
    assert [float(z) for z in front_axles] == [floor, floor]  # base_link поднят на радиус, а оси колёс - ещё выше
    for sources in (
        _costmap(NAV2_OVERLAY, "local_costmap")["voxel_layer"],
        _costmap(NAV2_OVERLAY, "global_costmap")["tof_layer"],
    ):
        assert 0.05 <= sources["tof_mark"]["min_obstacle_height"] - floor < 0.055


def test_overlay_adds_to_the_layers_of_the_robot_and_drops_none():
    robot_local, robot_global = _costmap(ROBOT_NAV2, "local_costmap"), _costmap(ROBOT_NAV2, "global_costmap")
    local, layers = _costmap(NAV2_OVERLAY, "local_costmap"), _costmap(NAV2_OVERLAY, "global_costmap")
    assert (
        local["voxel_layer"]["observation_sources"].split()[:-2]
        == robot_local["voxel_layer"]["observation_sources"].split()
    )
    assert [name for name in layers["plugins"] if name != "tof_layer"] == robot_global["plugins"]
    # до слоя инфляции: он раздувает то, что положили слои перед ним
    assert layers["plugins"][-2:] == ["tof_layer", "inflation_layer"]
    voxels = ("plugin", "origin_z", "z_resolution", "z_voxels", "max_obstacle_height", "mark_threshold")
    assert {key: layers["tof_layer"][key] for key in voxels} == {key: robot_local["voxel_layer"][key] for key in voxels}
