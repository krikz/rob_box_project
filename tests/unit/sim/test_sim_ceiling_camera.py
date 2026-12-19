"""Потолочная камера сима (#5877): согласие URDF, моста, launch, compose, hil.conf/hil.sh и оверлея Vision Pi.

Сам сенсор в собранном URDF проверяет src/rob_box_description/test/test_xacro_sim_arg.py (ему нужен xacro из ROS).
Здесь - то, что проверяется без ROS и без docker: тексты, которые обязаны говорить об одном и том же. Робот берёт
кадр потолочной камеры из /ceiling_camera/image_raw (usb_cam) и считает позы меток по camera_info калибровки 11.12;
сим отдаёт кадр в те же темы, с тем же кадром TF и теми же внутренними параметрами.
"""

from __future__ import annotations

import math
import re
from pathlib import Path

import numpy as np
import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
XACRO = REPO / "src" / "rob_box_description" / "urdf" / "rob_box.xacro"
LAUNCH = REPO / "src" / "rob_box_sim" / "launch" / "sim.launch.py"
BRIDGE = REPO / "src" / "rob_box_sim" / "config" / "bridge_ceiling_camera.yaml"
SIM = REPO / "docker" / "sim"
VISION = REPO / "docker" / "vision"
CALIBRATION = VISION / "config" / "ceiling-camera" / "ceiling_camera.yaml"
FEED = VISION / "scripts" / "ceiling-camera" / "ceiling_tag_feed.py"
DETECTOR_LAUNCH = VISION / "config" / "ceiling-camera" / "launch" / "ceiling_apriltag.launch.py"
OVERLAY = VISION / "compose.hil-ceiling.yaml"
HIL_CONF = REPO / "scripts" / "hil" / "hil.conf"
HIL_SH = REPO / "scripts" / "hil" / "hil.sh"


def _sensor_block() -> str:
    text = XACRO.read_text(encoding="utf-8")
    start = text.index('<xacro:arg name="sim_ceiling_camera"')
    return text[start : text.index("</xacro:if>", start)]


def _rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Поворот URDF/SDF: R = Rz(yaw) · Ry(pitch) · Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _calibration() -> dict:
    return yaml.safe_load(CALIBRATION.read_text(encoding="utf-8"))


# ── сенсор в URDF ────────────────────────────────────────────────────────────


def test_sensor_exists_only_under_its_own_flag_inside_the_sim_block():
    text = XACRO.read_text(encoding="utf-8")
    block = _sensor_block()
    assert '<xacro:arg name="sim_ceiling_camera" default="$(optenv SIM_CEILING_CAMERA false)"/>' in block
    assert "<xacro:if value=\"${'$(arg sim_ceiling_camera)'.lower() in ('true', '1')}\">" in block
    # внутри общего сим-блока: боевой URDF (эталон golden) сенсора не получает ни при каком окружении
    sim_start = text.index('<xacro:if value="${is_sim}">', text.index("<sensor name=\"imu_sensor\"") - 2000)
    assert sim_start < text.index('<sensor name="ceiling_camera_sensor"')
    assert block.count("<sensor ") == 1


def test_sensor_hangs_on_the_ceiling_camera_link_and_speaks_in_its_optical_frame():
    block = _sensor_block()
    assert '<gazebo reference="ceiling_camera_link">' in block
    assert "<ignition_frame_id>ceiling_camera_optical_frame</ignition_frame_id>" in block
    assert "<topic>ceiling_camera/image_raw</topic>" in block
    assert "<format>L8</format>" in block
    assert "<update_rate>$(optenv SIM_CEILING_CAMERA_HZ 5)</update_rate>" in block


def test_frame_size_and_intrinsics_are_the_calibration_of_the_robot_camera():
    block = _sensor_block()
    calibration = _calibration()
    width, height = calibration["image_width"], calibration["image_height"]
    assert f"<width>{width}</width>" in block and f"<height>{height}</height>" in block
    k = calibration["camera_matrix"]["data"]
    fx, cx, fy, cy = k[0], k[2], k[4], k[5]
    intrinsics = {name: float(re.search(rf"<{name}>([^<]+)</{name}>", block).group(1)) for name in ("fx", "fy", "cx", "cy", "s")}
    assert intrinsics == pytest.approx({"fx": fx, "fy": fy, "cx": cx, "cy": cy, "s": 0.0}, abs=1e-6)
    # горизонтальный угол - тот же fx: рендер без intrinsics всё равно дал бы тот же масштаб
    fov = float(re.search(r"<horizontal_fov>([^<]+)</horizontal_fov>", block).group(1))
    assert fov == pytest.approx(2 * math.atan(width / (2 * fx)), abs=1e-4)
    # projection_matrix (её берёт apriltag_node) совпадает с camera_matrix калибровки
    p = calibration["projection_matrix"]["data"]
    assert (p[0], p[2], p[5], p[6]) == (fx, cx, fy, cy)


def test_image_axes_are_the_axes_of_the_optical_frame_of_the_robot():
    """Камера Gazebo смотрит по своему +X, верх кадра - её +Z, правый край - её -Y. Оптический кадр ROS:
    x - вправо по кадру, y - вниз, z - по оси взгляда. Обе позы - от ceiling_camera_link."""
    block = _sensor_block()
    pose = [float(v) for v in re.search(r"<pose>([^<]+)</pose>", block).group(1).split()]
    assert pose[:3] == [0.0, 0.0, 0.0]
    sensor = _rpy_matrix(*pose[3:])
    look, up, right = sensor @ [1, 0, 0], sensor @ [0, 0, 1], sensor @ [0, -1, 0]

    text = XACRO.read_text(encoding="utf-8")
    call = re.search(r'<xacro:usb_camera name="ceiling_camera"[^>]*/>', text).group(0)
    assert 'origin_rpy="0 0 0"' in call  # звено стоит ровно, как base_link: ось Z вверх
    optical_rpy = [float(v) for v in re.search(r'optical_rpy="([^"]+)"', call).group(1).split()]
    optical = _rpy_matrix(*optical_rpy)
    image_right, image_down, axis = optical @ [1, 0, 0], optical @ [0, 1, 0], optical @ [0, 0, 1]

    assert look == pytest.approx([0, 0, 1], abs=1e-6)  # в потолок
    assert look == pytest.approx(axis, abs=1e-3)
    assert right == pytest.approx(image_right, abs=1e-3)
    assert up == pytest.approx(-image_down, abs=1e-3)
    assert up == pytest.approx([1, 0, 0], abs=1e-3)  # верх кадра - по ходу робота


# ── мост, launch и кормушка робота ────────────────────────────────────────────


def _bridge() -> dict[str, dict]:
    return {entry["ros_topic_name"]: entry for entry in yaml.safe_load(BRIDGE.read_text(encoding="utf-8"))}


def test_bridge_gives_the_robot_the_topics_its_feed_reads():
    bridge = _bridge()
    feed = FEED.read_text(encoding="utf-8")
    image = re.search(r'declare_parameter\("input_image", "([^"]+)"\)', feed).group(1)
    info = re.search(r'declare_parameter\("input_camera_info", "([^"]+)"\)', feed).group(1)
    assert set(bridge) == {image, info}
    assert bridge[image]["ros_type_name"] == "sensor_msgs/msg/Image"
    assert bridge[info]["ros_type_name"] == "sensor_msgs/msg/CameraInfo"
    for entry in bridge.values():
        assert entry["direction"] == "GZ_TO_ROS"
    # сенсор пишет в ceiling_camera/image_raw; camera_info Fortress кладёт рядом: <каталог темы>/camera_info
    assert bridge[image]["gz_topic_name"] == "/ceiling_camera/image_raw"
    assert bridge[info]["gz_topic_name"] == "/ceiling_camera/camera_info"


def test_launch_starts_the_bridge_only_with_the_flag():
    launch = LAUNCH.read_text(encoding="utf-8")
    block = launch[launch.index("bridge_ceiling_camera = Node("):launch.index("# HIL: сырой /clock Gazebo")]
    assert '"bridge_ceiling_camera.yaml"' in block
    assert 'condition=IfCondition(LaunchConfiguration("ceiling_camera"))' in block
    assert '"use_sim_time": False' in block
    declared = launch[launch.index('"ceiling_camera",'):]
    assert declared.index('default_value="false"') < declared.index("DeclareLaunchArgument(")
    assert "        bridge_ceiling_camera,\n" in launch


# ── compose песочницы, hil.conf и hil.sh ─────────────────────────────────────


def test_sim_compose_passes_the_flag_to_the_urdf_and_to_the_launch():
    compose = yaml.safe_load((SIM / "compose.yaml").read_text(encoding="utf-8").replace("!override", ""))
    environment = compose["x-sim-env"]
    assert environment["SIM_CEILING_CAMERA"] == "${SIM_CEILING_CAMERA:-false}"
    assert environment["SIM_CEILING_CAMERA_HZ"] == "${SIM_CEILING_CAMERA_HZ:-5}"
    gazebo = compose["services"]["gazebo"]
    assert "ceiling_camera:=${SIM_CEILING_CAMERA:-false}" in gazebo["command"]
    hil = yaml.safe_load((SIM / "compose.hil.yaml").read_text(encoding="utf-8").replace("!override", ""))
    assert "ceiling_camera:=${SIM_CEILING_CAMERA:-false}" in hil["services"]["gazebo"]["command"]


def test_hil_conf_defaults_are_off_and_the_rate_of_the_urdf():
    conf = HIL_CONF.read_text(encoding="utf-8")
    values = dict(re.findall(r'^: "\$\{(HIL_SIM_CEILING_CAMERA[A-Z_]*):=([^}]*)\}"$', conf, re.M))
    assert values == {"HIL_SIM_CEILING_CAMERA": "false", "HIL_SIM_CEILING_CAMERA_HZ": "5"}
    assert "<update_rate>$(optenv SIM_CEILING_CAMERA_HZ 5)</update_rate>" in _sensor_block()


def test_hil_passes_the_flag_to_the_sandbox_and_brings_the_overlay_to_vision():
    script = HIL_SH.read_text(encoding="utf-8")
    assert "SIM_CEILING_CAMERA=%s SIM_CEILING_CAMERA_HZ=%s" in script
    assert '"$REPO_ROOT/docker/vision/compose.hil-ceiling.yaml" "$VISION_CEILING_OVERLAY"' in script
    assert "VISION_CEILING_DETECTIONS=/ceiling_camera/apriltag/detections" in script
    assert "NS = \"/ceiling_camera/apriltag\"" in DETECTOR_LAUNCH.read_text(encoding="utf-8")


# ── оверлей Vision Pi ─────────────────────────────────────────────────────────


def test_overlay_changes_only_how_ceiling_camera_starts():
    services = yaml.safe_load(OVERLAY.read_text(encoding="utf-8"))["services"]
    assert set(services) == {"ceiling-camera"}
    service = services["ceiling-camera"]
    # образ, тома, устройства и сеть - боевые: закрепление образов hil.sh и off работают как с узлами зрения
    assert set(service) == {"environment", "command", "healthcheck"}
    assert service["environment"] == ["HIL_CEILING_SOURCE=sim"]


def test_overlay_runs_the_detector_without_usb_cam():
    service = yaml.safe_load(OVERLAY.read_text(encoding="utf-8"))["services"]["ceiling-camera"]
    command = service["command"]
    assert command[0] == "/ros_scripts/ros_with_namespace.sh"  # сеанс zenoh узла службы, как у боевой команды
    joined = " ".join(command)
    assert "ros2 launch /config/ceiling-camera/launch/ceiling_apriltag.launch.py" in joined
    assert "usb_cam" not in joined and "start_ceiling_camera.sh" not in joined
    # ./config чекаута платы смонтирован в /config: launch детектора берётся оттуда
    base = yaml.safe_load((VISION / "docker-compose.yaml").read_text(encoding="utf-8"))["services"]["ceiling-camera"]
    assert "./config:/config:ro" in base["volumes"]
    assert DETECTOR_LAUNCH.is_file()
    test = " ".join(service["healthcheck"]["test"])
    assert "[c]eiling_tag_feed" in test and "[a]priltag_node" in test and "usb_cam" not in test


def test_overlay_gives_the_console_the_jpeg_usb_cam_gives_on_the_robot():
    """#5887: консоль площадки показывает потолок по /ceiling_camera/image_raw/compressed - на роботе его отдаёт
    usb_cam (image_transport). На стенде usb_cam нет: JPEG делает republish из кадра сима."""
    service = yaml.safe_load(OVERLAY.read_text(encoding="utf-8"))["services"]["ceiling-camera"]
    joined = " ".join(service["command"])
    assert "image_transport republish raw compressed" in joined
    assert "-r in:=/ceiling_camera/image_raw" in joined
    assert "-r out/compressed:=/ceiling_camera/image_raw/compressed" in joined
    # republish - фоном, главный процесс контейнера - детектор (его ждёт healthcheck и hil.sh on)
    assert joined.index("republish") < joined.index("exec ros2 launch")
    assert "[i]mage_transport/republish" in " ".join(service["healthcheck"]["test"])


def test_overlay_is_not_picked_up_by_the_deploy():
    """Деплой берёт docker/*/docker-compose*.yaml; оверлей стенда туда попадать не должен."""
    assert not OVERLAY.name.startswith("docker-compose")
    assert OVERLAY.name.startswith("compose.hil")
