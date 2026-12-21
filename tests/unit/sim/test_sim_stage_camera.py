"""Камера за роботом для съёмки (#5773): счёт кадров и согласие настроек между URDF, compose, launch и hil.conf.

Сам сенсор проверяет src/rob_box_description/test/test_xacro_sim_arg.py (ему нужен xacro из ROS). Здесь - то, что
проверяется без ROS и без docker: модуль ``stage_camera`` и тексты, которые обязаны говорить об одном и том же.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest
import yaml

from rob_box_sim import stage_camera as sc

REPO = Path(__file__).resolve().parents[3]
XACRO = REPO / "src" / "rob_box_description" / "urdf" / "rob_box.xacro"
LAUNCH = REPO / "src" / "rob_box_sim" / "launch" / "sim.launch.py"
SIM = REPO / "docker" / "sim"
HIL_CONF = REPO / "scripts" / "hil" / "hil.conf"
HIL_SH = REPO / "scripts" / "hil" / "hil.sh"

PARAMETERS = ("HZ", "WIDTH", "HEIGHT", "FOV", "BACK", "SIDE", "UP", "AHEAD")


def _xacro_defaults() -> dict[str, str]:
    text = XACRO.read_text(encoding="utf-8")
    return dict(re.findall(r"\$\(optenv SIM_CHASE_CAMERA_([A-Z]+) ([^)]+)\)", text))


def _stage_services() -> dict:
    return yaml.safe_load((SIM / "compose.stage.yaml").read_text(encoding="utf-8"))["services"]


# ── счёт кадров ──────────────────────────────────────────────────────────────


@pytest.mark.parametrize("value, enabled", [("true", True), ("TRUE", True), ("1", True), (" true ", True),
                                            ("false", False), ("0", False), ("yes", False), ("", False)])
def test_flag_is_read_like_xacro_reads_it(value, enabled):
    assert sc.chase_camera_enabled({"SIM_CHASE_CAMERA": value}) is enabled


def test_flag_is_off_without_the_variable():
    assert sc.chase_camera_enabled({}) is False


@pytest.mark.parametrize("rate, step", [(10, 0.1), (20, 0.05), (15, 0.066), (30, 0.033), (12.5, 0.08), (7, 0.142)])
def test_frame_step_is_whole_milliseconds(rate, step):
    """Замер 14.12.2026 на песочнице: при заданных 15 Гц сенсор Fortress дал 15,19 кадра на секунду sim-времени
    (273 кадра за 17,975 с) - шаг 66 мс, а не 66,67."""
    assert sc.frame_step_s(rate) == pytest.approx(step, abs=1e-9)


def test_frame_number_and_time_agree():
    assert sc.frame_time_s(0, 10) == 0.0
    assert sc.frame_time_s(4320, 10) == pytest.approx(432.0)
    assert sc.frame_time_s(273, 15) == pytest.approx(18.018)
    assert sc.frame_at(432.0, 10) == 4320
    assert sc.frame_at(432.099, 10) == 4320
    assert sc.frame_at(432.1, 10) == 4321
    assert sc.frame_at(17.975, 15) == 272
    for index in (0, 1, 7, 1000, 86399):
        assert sc.frame_at(sc.frame_time_s(index, 15), 15) == index


@pytest.mark.parametrize("call", [lambda: sc.frame_step_s(0), lambda: sc.frame_step_s(-5), lambda: sc.frame_step_s(2000),
                                  lambda: sc.frame_time_s(-1, 10), lambda: sc.frame_at(-0.1, 10)])
def test_nonsense_is_refused(call):
    with pytest.raises(ValueError):
        call()


def test_frame_file_name_is_the_scoped_name_of_the_sensor():
    """Fortress пишет «модель::звено::сенсор_номер.png»; звено камеры слито с корневым base_footprint."""
    assert sc.frame_name(12) == "rob_box::base_footprint::chase_camera_12.png"
    xacro = XACRO.read_text(encoding="utf-8")
    assert '<sensor name="chase_camera" type="camera">' in xacro
    assert '<robot name="rob_box"' in xacro


# ── согласие текстов ─────────────────────────────────────────────────────────


def test_sensor_publishes_to_the_topic_the_launch_subscribes_to():
    xacro = XACRO.read_text(encoding="utf-8")
    assert f"<topic>{sc.CHASE_CAMERA_TOPIC}</topic>" in xacro
    launch = LAUNCH.read_text(encoding="utf-8")
    assert "from rob_box_sim.stage_camera import CHASE_CAMERA_TOPIC, chase_camera_enabled" in launch
    assert 'f"exec gz topic -e -t {CHASE_CAMERA_TOPIC} > /dev/null"' in launch
    # подписчик стоит в описании запуска до spawn: камера появляется вместе с роботом, подписчик уже ждёт
    assert launch.index("*chase_actions,") < launch.index("        spawn,\n        RegisterEventHandler")
    assert "chase_actions = [chase_subscriber] if chase_camera_enabled(os.environ) else []" in launch


def test_killed_subscriber_comes_back_by_itself():
    """Стенд 14.12.2026: подписчика убил чужой pkill, камера молчала 134 с, а после возврата sim-время стояло 48 с."""
    launch = LAUNCH.read_text(encoding="utf-8")
    block = launch[launch.index("chase_subscriber = ExecuteProcess("):launch.index("chase_actions = ")]
    assert "respawn=True" in block and "respawn_delay=1.0" in block


def test_stand_step_that_kills_old_camera_subscribers_spares_the_stage_one():
    """``building_remote.sh push`` гасит подписчиков камер прогона Depot; подписчик камеры съёмки под шаблон не попадает."""
    script = (REPO / "scripts" / "hil" / "building" / "building_remote.sh").read_text(encoding="utf-8")
    patterns = re.findall(r"pkill -f '([^']*gz-transport-topic[^']*)'", script)
    assert len(patterns) == 1 and "pkill -f gz-transport-topic" not in script
    process = "/opt/ros/lyrical/opt/gz_transport_vendor/libexec/gz/transport15/gz-transport-topic -e -t {}"
    assert re.search(patterns[0], process.format("/sim/video/video_top"))
    assert re.search(patterns[0], process.format("/sim/video/video_chase"))
    assert not re.search(patterns[0], process.format(sc.CHASE_CAMERA_TOPIC))


def test_camera_is_off_unless_the_overlay_turns_it_on():
    xacro = XACRO.read_text(encoding="utf-8")
    assert '<xacro:arg name="sim_chase_camera" default="$(optenv SIM_CHASE_CAMERA false)"/>' in xacro
    base = yaml.safe_load((SIM / "compose.hil.yaml").read_text(encoding="utf-8").replace("!override", ""))["services"]
    assert "SIM_CHASE_CAMERA" not in str(base["gazebo"].get("environment", {}))
    assert "SIM_CHASE_CAMERA" not in (SIM / "compose.yaml").read_text(encoding="utf-8")


def test_overlay_gives_the_camera_to_whoever_builds_the_sim_urdf():
    """В HIL сим-URDF строит RSP внутри gazebo, в обычном симе - сервис robot-state-publisher: флаг и размеры
    получают оба, иначе в одном из режимов камеры не будет."""
    services = _stage_services()
    assert set(services) == {"gazebo", "robot-state-publisher"}
    for name in services:
        environment = services[name]["environment"]
        assert environment["SIM_CHASE_CAMERA"] == "true", name
        assert set(environment) == {"SIM_CHASE_CAMERA", *(f"SIM_CHASE_CAMERA_{key}" for key in PARAMETERS)}, name
    assert "command" not in services["gazebo"]  # мир и аргументы launch остаются от compose.yaml / compose.hil.yaml


def test_overlay_defaults_are_the_defaults_of_the_urdf():
    in_xacro = _xacro_defaults()
    environment = _stage_services()["gazebo"]["environment"]
    for key in PARAMETERS:
        match = re.fullmatch(rf"\$\{{SIM_CHASE_CAMERA_{key}:-([^}}]+)\}}", str(environment[f"SIM_CHASE_CAMERA_{key}"]))
        assert match, (key, environment[f"SIM_CHASE_CAMERA_{key}"])
        assert float(match.group(1)) == float(in_xacro[key]), key


def test_frames_go_to_the_directory_the_overlay_mounts():
    volumes = _stage_services()["gazebo"]["volumes"]
    assert len(volumes) == 1
    source, target = re.fullmatch(r"(\$\{SIM_STAGE_DIR:\?[^}]+\}):(/[a-z_]+)", volumes[0]).groups()
    assert source.startswith("${SIM_STAGE_DIR:?")  # без каталога compose отказывает, а не пишет кадры в контейнер
    path = _xacro_defaults()["DIR"]
    assert path == f"{target}/frames/chase"
    # /sim_video занят гейтом мира Depot (scripts/hil/checks/world_check.py): съёмке нужен свой том
    assert target != "/sim_video"


def test_hil_conf_defaults_are_the_defaults_of_the_urdf():
    conf = HIL_CONF.read_text(encoding="utf-8")
    in_conf = dict(re.findall(r'^: "\$\{(HIL_SIM_STAGE[A-Z_]*):=([^}]*)\}"$', conf, re.M))
    assert in_conf["HIL_SIM_STAGE"] == "false"
    in_xacro = _xacro_defaults()
    assert in_conf["HIL_SIM_STAGE_HZ"] == in_xacro["HZ"]
    assert in_conf["HIL_SIM_STAGE_WIDTH"] == in_xacro["WIDTH"]
    assert in_conf["HIL_SIM_STAGE_HEIGHT"] == in_xacro["HEIGHT"]
    assert in_conf["HIL_SIM_STAGE_DIR"].startswith("/")


def test_hil_passes_every_stage_setting_to_the_sandbox():
    script = HIL_SH.read_text(encoding="utf-8")
    assert "SIM_STAGE_DIR=%s SIM_CHASE_CAMERA_HZ=%s SIM_CHASE_CAMERA_WIDTH=%s SIM_CHASE_CAMERA_HEIGHT=%s" in script
    assert "-f docker/sim/compose.stage.yaml" in script
    assert (SIM / "compose.stage.yaml").is_file()
