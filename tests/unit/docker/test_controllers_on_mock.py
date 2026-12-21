"""Проверка контроллеров Main на mock-железе — scripts/ci/check_controllers_on_mock.py (#6302).

Сам прогон (ros2_control_node + spawner) идёт в CI заданием «Controllers on mock» в окружении ROS. Здесь — без ROS:
URDF для mock собирается из эталона робота верно, список интерфейсов vesc_nexus читается из исходника, состав и
порядок контроллеров совпадают со spawn_controllers.sh робота.
"""

from __future__ import annotations

import importlib.util
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "scripts" / "ci" / "check_controllers_on_mock.py"
SPAWN = REPO / "docker" / "main" / "scripts" / "ros2_control" / "spawn_controllers.sh"
WORKFLOW = REPO / ".github" / "workflows" / "G-Run Tests.yml"


def _module():
    spec = importlib.util.spec_from_file_location("check_controllers_on_mock", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


CHECK = _module()


def _system(urdf: str) -> ET.Element:
    return ET.fromstring(urdf).find("ros2_control")


def test_golden_urdf_is_the_real_robot_with_vesc_nexus():
    system = _system(CHECK.GOLDEN_URDF.read_text(encoding="utf-8"))
    assert system.find("hardware/plugin").text == "vesc_nexus/VescSystemHardwareInterface"
    assert len(system.findall("joint")) == 4


def test_mock_urdf_swaps_the_plugin_and_adds_what_vesc_nexus_exports_itself():
    golden = CHECK.GOLDEN_URDF.read_text(encoding="utf-8")
    system = _system(CHECK.mock_urdf(golden, ["battery/voltage", "battery/battery_voltage"]))
    assert system.find("hardware/plugin").text == CHECK.MOCK_PLUGIN
    for joint in system.findall("joint"):
        states = {element.get("name"): element for element in joint.findall("state_interface")}
        assert set(states) == {"position", "velocity", "effort"}, joint.get("name")
        for element in states.values():
            assert element.find("param[@name='initial_value']").text == "0.0"
        # Команда и пределы ±15 рад/с (#6390, #6733: потолок колеса 18,8 рад/с) — как в URDF робота.
        command = joint.find("command_interface[@name='velocity']")
        assert command.find("param[@name='max']").text == "15.0"
    sensors = system.findall("sensor")
    assert [sensor.get("name") for sensor in sensors] == ["battery"]
    battery = {element.get("name"): element for element in sensors[0].findall("state_interface")}
    assert set(battery) == {"voltage", "battery_voltage"}
    assert battery["battery_voltage"].find("param[@name='initial_value']").text == repr(CHECK.BATTERY_VOLTAGE)


def test_battery_interfaces_come_from_the_vesc_nexus_source(tmp_path):
    source = tmp_path / "hardware.cpp"
    source.write_text(
        'unlisted.emplace_back(joint.name, doubleInterface(name));\n'
        'unlisted.emplace_back("battery", doubleInterface("voltage"));\n'
        'unlisted.emplace_back( "battery", doubleInterface( "battery_voltage" ) );\n',
        encoding="utf-8",
    )
    assert CHECK.battery_interfaces(source) == ["battery/voltage", "battery/battery_voltage"]
    assert CHECK.battery_interfaces(tmp_path / "missing.cpp") == list(CHECK.FALLBACK_BATTERY_INTERFACES)


def test_controllers_are_spawned_as_on_the_robot():
    spawned = re.findall(r"^ros2 run controller_manager spawner (\S+) --param-file", SPAWN.read_text(encoding="utf-8"), re.M)
    assert tuple(spawned) == CHECK.CONTROLLERS


def test_voltage_is_read_from_the_echo():
    assert CHECK.voltage_of("header:\n  frame_id: ''\nvoltage: 41.5\ntemperature: .nan\n") == 41.5
    assert CHECK.voltage_of("voltage: .nan\n") is None
    assert CHECK.voltage_of("") is None


def test_ci_runs_the_check():
    workflow = WORKFLOW.read_text(encoding="utf-8")
    assert "scripts/ci/check_controllers_on_mock.py" in workflow
    assert "docker/main/config/controllers/**" in workflow


def test_every_checked_topic_is_echoed_with_its_type():
    # Без типа `ros2 topic echo --once` сразу выходит с кодом 1, пока тема не видна в графе (CI 21.12, Сокол).
    source = SCRIPT.read_text(encoding="utf-8")
    checked = set(re.findall(r'echo_once\(\s*"([^"]+)"', source)) | set(
        re.findall(r'for topic in \(([^)]*)\)', source)[0].replace('"', "").replace(" ", "").split(",")
    )
    checked.discard("")
    assert checked == set(CHECK.TOPIC_TYPES), checked
