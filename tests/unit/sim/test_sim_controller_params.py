"""Параметры контроллеров сима доходят до узлов контроллеров (controller_manager 6.x, Lyrical, #6302).

controller_manager 6.x создаёт узел контроллера без глобальных аргументов и не передаёт ему свои --params-file:
файлы параметров контроллеру называет spawner (--param-file). Без них diff_drive_controller не инициализируется
(«wheel_separation … doesn't comply with floating point range»), а файл launch_ros из parameters=[…] у spawner
подменяет их целиком.
"""

import ast
import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
LAUNCH = REPO / "src" / "rob_box_sim" / "launch" / "sim.launch.py"
ROS2_CONTROL_XACRO = REPO / "src" / "rob_box_description" / "urdf" / "rob_box_ros2_control.xacro"
SIM_DRIVE = REPO / "src" / "rob_box_sim" / "config" / "sim_drive.yaml"


def _launch_constants() -> dict:
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
    constants = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and isinstance(node.value, ast.Constant):
            for target in node.targets:
                if isinstance(target, ast.Name):
                    constants[target.id] = node.value.value
    return constants


def _xacro_default(name: str) -> str:
    text = ROS2_CONTROL_XACRO.read_text(encoding="utf-8")
    match = re.search(rf'<xacro:arg name="{name}" default="([^"]*)"/>', text)
    assert match, name
    return match.group(1)


def test_launch_names_the_same_files_as_the_gz_ros2_control_plugin():
    constants = _launch_constants()
    assert constants["CONTROLLERS_YAML"] == _xacro_default("controllers_yaml")
    sim_drive_default = _xacro_default("sim_drive_yaml")
    assert sim_drive_default == f"/ws/install/rob_box_sim/share/rob_box_sim/config/{constants['SIM_DRIVE_YAML_NAME']}"
    assert SIM_DRIVE.is_file()


def test_spawners_pass_parameter_files_to_controllers():
    launch = LAUNCH.read_text(encoding="utf-8")
    spawner_block = launch[launch.index("    def spawner(name):"):launch.index("    jsb = ExecuteProcess(")]
    assert '"--param-file", CONTROLLERS_YAML, "--param-file", sim_drive_yaml' in spawner_block
    # parameters=[…] у spawner launch_ros отдаёт файлом --params-file, и spawner 6.x передаёт его контроллеру
    # вместо файлов выше.
    spawner_code = "\n".join(line.split("#", 1)[0] for line in spawner_block.splitlines())
    assert "parameters=" not in spawner_code
    assert 'ros_arguments=["-p", "use_sim_time:=true"]' in spawner_block
    jsb_block = launch[launch.index("    jsb = ExecuteProcess("):launch.index('    ddc = spawner("diff_drive_controller")')]
    assert '"--param-file", CONTROLLERS_YAML,' in jsb_block
