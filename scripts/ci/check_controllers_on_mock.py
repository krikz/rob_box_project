#!/usr/bin/env python3
"""Контроллеры Main на mock-железе ros2_control: конфиг робота против контроллеров версии (#6302).

Зачем. Параметры контроллера проверяет только сам контроллер при загрузке — в CI до сих пор этого не делал никто.
Набор №3 (21.12.2026) довёз до робота ``battery_state_broadcaster``, который ros2_controllers 6.11 не загрузил:
«parameter 'batteries' is not initialized» (#6682). Эта проверка поднимает ``ros2_control_node`` и ``spawner`` так
же, как служба ``ros2-control`` на Main (``docker/main/scripts/ros2_control/start_ros2_control.sh`` и
``spawn_controllers.sh``): тот же ``controller_manager.yaml``, тот же порядок и ключ ``--param-file``. Отличие одно —
железо: вместо ``vesc_nexus/VescSystemHardwareInterface`` — ``mock_components/GenericSystem``.

URDF — эталон ``src/rob_box_description/test/golden/rob_box_real.urdf`` (его сверяет с xacro
``test_xacro_sim_arg.py``). Интерфейсы, которые vesc_nexus добавляет сам («unlisted»: ``effort`` у колёс,
``battery/voltage``, ``battery/battery_voltage``), дописываются в URDF: GenericSystem отдаёт только объявленные.
Список батареи берётся из исходника подмодуля ``src/vesc_nexus`` (строки ``unlisted.emplace_back("battery",
doubleInterface("…"))``); подмодуля нет — прежний список.

Годно, если каждый ``spawner`` вышел с кодом 0 (контроллер загружен, настроен и активен), в
``/battery_state_broadcaster/battery_state`` пришло напряжение mock-батареи, а ``/diff_drive_controller/odom`` и
``/joint_states`` идут.

Запуск — в окружении ROS 2 с ros2_control и контроллерами (CI: задание «Controllers on mock» в
``.github/workflows/G-Run Tests.yml``)::

    source /opt/ros/lyrical/setup.bash
    python3 scripts/ci/check_controllers_on_mock.py [--config docker/main/config/controllers/controller_manager.yaml]

Код 0 — годно, 1 — нет (с хвостом журнала ``ros2_control_node``), 2 — окружение без ROS.
"""

from __future__ import annotations

import argparse
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Optional, Sequence

ROOT = Path(__file__).resolve().parents[2]
GOLDEN_URDF = ROOT / "src" / "rob_box_description" / "test" / "golden" / "rob_box_real.urdf"
CONTROLLER_CONFIG = ROOT / "docker" / "main" / "config" / "controllers" / "controller_manager.yaml"
VESC_NEXUS_SOURCE = ROOT / "src" / "vesc_nexus" / "src" / "vesc_nexus" / "src" / "vesc_system_hardware_interface.cpp"

#: Состав и порядок — как в docker/main/scripts/ros2_control/spawn_controllers.sh.
CONTROLLERS = ("joint_state_broadcaster", "diff_drive_controller", "battery_state_broadcaster")
MOCK_PLUGIN = "mock_components/GenericSystem"
#: Напряжение mock-батареи, В: его и ждём в /battery_state_broadcaster/battery_state.
BATTERY_VOLTAGE = 41.5
#: Интерфейсы батареи vesc_nexus, если исходника подмодуля нет (vesc_nexus 91e7aaa).
FALLBACK_BATTERY_INTERFACES = ("battery/voltage", "battery/battery_voltage")
#: Состояния колеса, которые vesc_nexus отдаёт всегда (объявленные в URDF или «unlisted»).
WHEEL_STATES = ("position", "velocity", "effort")

SPAWN_TIMEOUT_S = 90
ECHO_TIMEOUT_S = 30

PUBLISHER_CODE = """
import sys
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

rclpy.init()
node = rclpy.create_node("mock_robot_description")
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
publisher = node.create_publisher(String, "/robot_description", qos)
message = String()
message.data = open(sys.argv[1], encoding="utf-8").read()
publisher.publish(message)
rclpy.spin(node)
"""


def say(text: str) -> None:
    print(f"[controllers-on-mock] {text}", flush=True)


def battery_interfaces(source: Path = VESC_NEXUS_SOURCE) -> List[str]:
    """Интерфейсы, которые vesc_nexus добавляет под своим префиксом: ``prefix/name`` из ``emplace_back``."""
    if not source.exists():
        return list(FALLBACK_BATTERY_INTERFACES)
    text = source.read_text(encoding="utf-8")
    found = re.findall(r'emplace_back\(\s*"([^"]+)"\s*,\s*doubleInterface\(\s*"([^"]+)"\s*\)', text)
    return [f"{prefix}/{name}" for prefix, name in found] or list(FALLBACK_BATTERY_INTERFACES)


def _initial_value(element: ET.Element, value: float) -> None:
    if element.find("param[@name='initial_value']") is None:
        param = ET.SubElement(element, "param", name="initial_value")
        param.text = repr(value)


def mock_urdf(golden: str, extra_interfaces: Sequence[str], battery_voltage: float = BATTERY_VOLTAGE) -> str:
    """URDF робота с mock-железом: плагин GenericSystem, состояния колёс и датчики vesc_nexus дописаны."""
    root = ET.fromstring(golden)
    systems = root.findall("ros2_control")
    if len(systems) != 1:
        raise ValueError(f"в URDF ждали один <ros2_control>, нашли {len(systems)}")
    system = systems[0]
    plugin = system.find("hardware/plugin")
    if plugin is None:
        raise ValueError("в <ros2_control> нет <hardware><plugin>")
    plugin.text = MOCK_PLUGIN
    for joint in system.findall("joint"):
        declared = {element.get("name"): element for element in joint.findall("state_interface")}
        for name in WHEEL_STATES:
            element = declared.get(name)
            if element is None:
                element = ET.SubElement(joint, "state_interface", name=name)
            _initial_value(element, 0.0)
    sensors: Dict[str, ET.Element] = {}
    for full_name in extra_interfaces:
        prefix, _, name = full_name.partition("/")
        if not name:
            raise ValueError(f"интерфейс без префикса: {full_name!r}")
        sensor = sensors.get(prefix)
        if sensor is None:
            sensor = ET.SubElement(system, "sensor", name=prefix)
            sensors[prefix] = sensor
        _initial_value(ET.SubElement(sensor, "state_interface", name=name), battery_voltage)
    return ET.tostring(root, encoding="unicode")


def ros_environment(rmw: str) -> Dict[str, str]:
    env = dict(os.environ)
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    env.setdefault("ROS_DOMAIN_ID", "77")
    env["RMW_IMPLEMENTATION"] = rmw
    # Сессия zenoh платы (ZENOH_SESSION_CONFIG_URI) ищет роутер робота — здесь свой, по умолчанию localhost:7447.
    env.pop("ZENOH_SESSION_CONFIG_URI", None)
    return env


def has_library(name: str) -> bool:
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if prefix and (Path(prefix) / "lib" / f"lib{name}.so").exists():
            return True
    return False


def start(command: Sequence[str], env: Dict[str, str], log: Path) -> subprocess.Popen:
    handle = log.open("w", encoding="utf-8")
    return subprocess.Popen(
        list(command), env=env, stdout=handle, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True
    )


def stop(process: Optional[subprocess.Popen]) -> None:
    if process is None or process.poll() is not None:
        return
    for sig, wait_s in ((signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=wait_s)
            return
        except subprocess.TimeoutExpired:
            continue


def run(command: Sequence[str], env: Dict[str, str], timeout: float) -> subprocess.CompletedProcess:
    try:
        return subprocess.run(
            list(command), env=env, capture_output=True, text=True, timeout=timeout, stdin=subprocess.DEVNULL
        )
    except subprocess.TimeoutExpired as error:
        output = error.stdout.decode() if isinstance(error.stdout, bytes) else (error.stdout or "")
        return subprocess.CompletedProcess(list(command), 124, output, "timeout")


#: Типы тем проверки. С типом ``ros2 topic echo --once`` ждёт сообщение до срока; без типа он сразу выходит с кодом 1,
#: пока тема не видна в графе («Could not determine the type», CI 21.12: прогон 50771887402, Сокол).
TOPIC_TYPES = {
    "/battery_state_broadcaster/battery_state": "sensor_msgs/msg/BatteryState",
    "/diff_drive_controller/odom": "nav_msgs/msg/Odometry",
    "/joint_states": "sensor_msgs/msg/JointState",
}
RETRY_PAUSE_S = 3.0


def echo_once(topic: str, env: Dict[str, str], attempts: int = 2) -> subprocess.CompletedProcess:
    """Одно сообщение темы с явным типом; вторая попытка через паузу — если первая не дождалась."""
    command = ["ros2", "topic", "echo", "--once", topic, TOPIC_TYPES[topic]]
    result = run(command, env, ECHO_TIMEOUT_S)
    for _ in range(attempts - 1):
        if result.returncode == 0 and result.stdout.strip():
            break
        time.sleep(RETRY_PAUSE_S)
        result = run(command, env, ECHO_TIMEOUT_S)
    return result


def first_lines(result: subprocess.CompletedProcess, count: int = 6) -> str:
    lines = [line for line in (result.stdout + result.stderr).splitlines() if line.strip()]
    return " | ".join(lines[:count])


def voltage_of(echo: str) -> Optional[float]:
    match = re.search(r"^voltage:\s*([-+0-9.eE]+|\.nan)\s*$", echo, flags=re.M)
    if not match or match.group(1) == ".nan":
        return None
    return float(match.group(1))


def tail(path: Path, lines: int = 40) -> str:
    try:
        return "\n".join(path.read_text(encoding="utf-8", errors="replace").splitlines()[-lines:])
    except OSError:
        return ""


def shown(path: Path) -> str:
    return str(path.relative_to(ROOT)) if path.is_relative_to(ROOT) else str(path)


def check(config: Path, golden: Path, rmw: str, workdir: Path) -> int:
    urdf_path = workdir / "rob_box_mock.urdf"
    interfaces = battery_interfaces()
    urdf_path.write_text(mock_urdf(golden.read_text(encoding="utf-8"), interfaces), encoding="utf-8")
    say(f"URDF: {shown(golden)} → {MOCK_PLUGIN}, интерфейсы vesc_nexus: {', '.join(interfaces)}")
    say(f"конфиг: {shown(config)}; RMW: {rmw}")
    env = ros_environment(rmw)
    processes: List[subprocess.Popen] = []
    failures: List[str] = []
    manager_log = workdir / "ros2_control_node.log"
    try:
        if rmw == "rmw_zenoh_cpp":
            processes.append(start(["ros2", "run", "rmw_zenoh_cpp", "rmw_zenohd"], env, workdir / "rmw_zenohd.log"))
            time.sleep(2)
        processes.append(
            start(
                [
                    "ros2", "run", "controller_manager", "ros2_control_node",
                    "--ros-args", "--params-file", str(config),
                    "--remap", "controller_manager/robot_description:=/robot_description",
                ],
                env,
                manager_log,
            )
        )
        processes.append(start([sys.executable, "-c", PUBLISHER_CODE, str(urdf_path)], env, workdir / "publisher.log"))
        for name in CONTROLLERS:
            result = run(
                [
                    "ros2", "run", "controller_manager", "spawner", name, "--param-file", str(config),
                    "--controller-manager-timeout", "60",
                ],
                env,
                SPAWN_TIMEOUT_S,
            )
            lines = [line for line in (result.stdout + result.stderr).splitlines() if line.strip()]
            if result.returncode == 0:
                say(f"{name}: active")
            else:
                failures.append(f"{name}: spawner код {result.returncode}")
                say(f"{name}: НЕ поднялся (код {result.returncode})")
                for line in lines[-6:]:
                    say(f"    {line}")
        battery = echo_once("/battery_state_broadcaster/battery_state", env)
        volts = voltage_of(battery.stdout) if battery.returncode == 0 else None
        if volts is None or abs(volts - BATTERY_VOLTAGE) > 1e-3:
            failures.append(
                f"/battery_state_broadcaster/battery_state: напряжение {volts}, ждали {BATTERY_VOLTAGE} "
                f"(код {battery.returncode}: {first_lines(battery)})"
            )
        else:
            say(f"/battery_state_broadcaster/battery_state: voltage {volts}")
        for topic in ("/diff_drive_controller/odom", "/joint_states"):
            result = echo_once(topic, env)
            if result.returncode == 0 and result.stdout.strip():
                say(f"{topic}: идёт")
            else:
                failures.append(
                    f"{topic}: сообщений за {ECHO_TIMEOUT_S} с нет (код {result.returncode}: {first_lines(result)})"
                )
    finally:
        for process in reversed(processes):
            stop(process)
    if failures:
        say("FAIL: " + "; ".join(failures))
        errors = [line for line in tail(manager_log, 400).splitlines() if "[ERROR]" in line or "[FATAL]" in line]
        if errors:
            say("ошибки ros2_control_node:")
            for line in errors[-10:]:
                say(f"    {line}")
        say("хвост журнала ros2_control_node:")
        print(tail(manager_log), flush=True)
        return 1
    say("OK: все контроллеры active, темы идут")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--config", type=Path, default=CONTROLLER_CONFIG, help="controller_manager.yaml")
    parser.add_argument("--urdf", type=Path, default=GOLDEN_URDF, help="URDF робота (эталон)")
    parser.add_argument(
        "--rmw", choices=("auto", "rmw_fastrtps_cpp", "rmw_zenoh_cpp"), default="auto",
        help="auto: Fast DDS, если установлен, иначе zenoh со своим роутером",
    )
    parser.add_argument("--keep", type=Path, help="каталог для журналов и URDF (по умолчанию временный)")
    arguments = parser.parse_args(argv)
    if not os.environ.get("AMENT_PREFIX_PATH"):
        say("нет окружения ROS 2: source /opt/ros/<distro>/setup.bash")
        return 2
    rmw = arguments.rmw
    if rmw == "auto":
        rmw = "rmw_fastrtps_cpp" if has_library("rmw_fastrtps_cpp") else "rmw_zenoh_cpp"
    if arguments.keep:
        arguments.keep.mkdir(parents=True, exist_ok=True)
        return check(arguments.config.resolve(), arguments.urdf.resolve(), rmw, arguments.keep)
    with tempfile.TemporaryDirectory(prefix="controllers-on-mock-") as workdir:
        return check(arguments.config.resolve(), arguments.urdf.resolve(), rmw, Path(workdir))


if __name__ == "__main__":
    sys.exit(main())
