"""«Стой» знает все действия, которыми Nav2 везёт робота (#7002).

Голосовое «стой» снимало только ``navigate_to_pose``, а поворот на месте и короткий шаг переехали на действия
``behavior_server`` (#6137) - и «стой» перестал их останавливать. Список действий теперь один
(``rob_box_nav_common.motion_halt.MOTION_ACTIONS``); здесь его сверяют со всеми, кто знает о движении: с конфигом Nav2,
с тулами навигации и со сторожем локализации.
"""

import ast
import re
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
NAV2_PARAMS = REPO / "docker/main/config/nav2/nav2_params.yaml"
MOTION_HALT = REPO / "src/rob_box_nav_common/rob_box_nav_common/motion_halt.py"
NAV_BEHAVIORS = REPO / "src/rob_box_mcp_tools/rob_box_mcp_tools/tools/nav_behaviors.py"
LOCALIZATION_GUARD = REPO / "src/rob_box_teleop/rob_box_teleop/localization_guard_runner.py"
COMMAND_NODE = REPO / "src/rob_box_voice/rob_box_voice/command_node.py"
VOICE_PACKAGE = REPO / "src/rob_box_voice/package.xml"
CONSOLE_HALT = REPO / "src/rob_box_quest/rob_box_quest/robot_halt.py"
CONSOLE_PACKAGE = REPO / "src/rob_box_quest/package.xml"

#: Плагины ``behavior_server``, которые робота не двигают.
STANDING_BEHAVIORS = {"wait"}


def _constants(path):
    """Значения верхнего уровня модуля без импорта ROS: строки и кортежи (в том числе из имён выше)."""
    values = {}

    def value(node):
        if isinstance(node, ast.Constant):
            return node.value
        if isinstance(node, ast.Tuple):
            return tuple(value(item) for item in node.elts)
        if isinstance(node, ast.Name) and node.id in values:
            return values[node.id]
        raise ValueError(ast.dump(node))

    for statement in ast.parse(path.read_text(encoding="utf-8")).body:
        target = statement.targets[0] if isinstance(statement, ast.Assign) else getattr(statement, "target", None)
        if isinstance(target, ast.Name) and getattr(statement, "value", None) is not None:
            try:
                values[target.id] = value(statement.value)
            except ValueError:
                continue  # не константа (вызов, словарь) - здесь не нужна
    return values


def _motion_actions():
    return _constants(MOTION_HALT)["MOTION_ACTIONS"]


def test_every_moving_behavior_of_nav2_is_stopped():
    config = yaml.safe_load(NAV2_PARAMS.read_text(encoding="utf-8"))
    plugins = set(config["behavior_server"]["ros__parameters"]["behavior_plugins"])
    assert plugins, "у behavior_server нет плагинов: проверка опустела"
    assert plugins - STANDING_BEHAVIORS <= set(_motion_actions())


def test_every_behavior_the_navigation_tools_start_is_stopped():
    started = _constants(NAV_BEHAVIORS)["BEHAVIOR_ACTIONS"]
    assert started and set(started) <= set(_motion_actions())


def test_every_trip_the_localization_guard_cancels_is_stopped():
    trips = {action for action, _service in _constants(LOCALIZATION_GUARD)["NAV_CANCEL_SERVICES"]}
    assert trips and trips <= set(_motion_actions())
    assert "follow_path" in _motion_actions()


def _starts_docking(folder):
    """Поднимает ли что-нибудь в каталоге сервер стыковки Nav2 (комментарии не в счёт)."""
    files = [path for pattern in ("*.yaml", "*.sh", "*.py") for path in folder.rglob(pattern)]
    lines = (line.split("#", 1)[0] for path in files for line in path.read_text(encoding="utf-8").splitlines())
    return any(re.search(r"\b(opennav_docking|docking_server)\b", line) for line in lines)


def test_docking_is_stopped_before_the_trip_it_drives():
    """Сервер стыковки (#6302) сам ведёт поездку к станции: снять её раньше него - он начнёт поездку снова.

    Сейчас сервер есть только в симе. Появится на роботе - его действия обязаны стоять в списке первыми.
    """
    assert _starts_docking(REPO / "docker/sim"), "проверка не узнаёт сервер стыковки"
    if _starts_docking(REPO / "docker/main"):
        assert _motion_actions()[:2] == ("dock_robot", "undock_robot")


@pytest.mark.parametrize("node, package", [(COMMAND_NODE, VOICE_PACKAGE), (CONSOLE_HALT, CONSOLE_PACKAGE)])
def test_the_voice_and_the_console_stop_through_the_shared_halt(node, package):
    code = node.read_text(encoding="utf-8")
    assert "from rob_box_nav_common.motion_halt import MotionHalt" in code
    assert "_action/cancel_goal" not in code, "своего списка отмен у «стой» нет - только MOTION_ACTIONS"
    assert "<exec_depend>rob_box_nav_common</exec_depend>" in package.read_text(encoding="utf-8")
