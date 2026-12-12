"""Healthcheck служб не зовёт команду ``ros2`` (#5516, #2703 п.1).

Команда ``ros2 <node|topic|...>`` в healthcheck - это запуск интерпретатора Python на каждую пробу и запрос
к демону ros2cli. Демон один на плату (``127.0.0.1:11511``, сеть хоста). От запросов он не выходит по сроку
простоя, а когда он сломан (``Fault 1: !rclpy.ok()``), проба краснеет при живом узле. До этой правки так
работал ``perception`` на Main Pi: ``ros2 node list | grep -q perception_bridge`` раз в 15 секунд.

Скрипты ``healthcheck*.sh`` держит ``src/rob_box_perception/test/unit/test_healthcheck_shell_lint.py``;
здесь - команды, записанные прямо в compose.

Docker не нужен.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
COMPOSE_FILES = sorted(
    path
    for pattern in ("docker/**/*compose*.yaml", "docker/**/*compose*.yml", "scripts/**/*compose*.yaml")
    for path in REPO_ROOT.glob(pattern)
)

# Вызов CLI, а не слово в шаблоне pgrep: ``pgrep -f 'ros2 run rob_box_quest'`` команду не запускает.
ROS_CLI_CALL = re.compile(
    r"(?<![\w./-])ros2\s+(topic|node|service|action|param|lifecycle|daemon|interface|doctor|control|bag)\b"
)


class _ComposeLoader(yaml.SafeLoader):
    """Файлы-наложения несут теги ``!override`` и ``!reset``: для чтения healthcheck они не важны."""


def _construct_tagged(loader: yaml.SafeLoader, _suffix: str, node: yaml.Node):
    if isinstance(node, yaml.MappingNode):
        return loader.construct_mapping(node, deep=True)
    if isinstance(node, yaml.SequenceNode):
        return loader.construct_sequence(node, deep=True)
    return loader.construct_scalar(node)


_ComposeLoader.add_multi_constructor("!", _construct_tagged)


def _healthchecks(path: Path) -> dict[str, str]:
    """Служба -> команда healthcheck одной строкой."""
    data = yaml.load(path.read_text(encoding="utf-8"), Loader=_ComposeLoader) or {}
    commands = {}
    for name, service in (data.get("services") or {}).items():
        test = ((service or {}).get("healthcheck") or {}).get("test")
        if test:
            commands[name] = " ".join(test) if isinstance(test, list) else str(test)
    return commands


def test_compose_files_are_found() -> None:
    names = {path.relative_to(REPO_ROOT).as_posix() for path in COMPOSE_FILES}
    assert {
        "docker/main/docker-compose.yaml",
        "docker/vision/docker-compose.yaml",
        "docker/sound/docker-compose.yaml",
    } <= names


@pytest.mark.parametrize("path", COMPOSE_FILES, ids=lambda path: path.relative_to(REPO_ROOT).as_posix())
def test_healthcheck_does_not_call_ros_cli(path: Path) -> None:
    offenders = {name: command for name, command in _healthchecks(path).items() if ROS_CLI_CALL.search(command)}
    assert not offenders, f"healthcheck зовёт команду ros2: {offenders}"


def test_pattern_sees_a_cli_call_and_skips_pgrep_pattern() -> None:
    assert ROS_CLI_CALL.search("bash -c 'source /ws/install/setup.bash && ros2 node list | grep -q x'")
    assert ROS_CLI_CALL.search("ros2 topic echo /scan --once")
    assert not ROS_CLI_CALL.search("pgrep -f 'ros2 run rob_box_quest' >/dev/null || exit 1")


def test_perception_checks_the_bridge_process() -> None:
    """Проба ``perception`` - процесс узла, как у ``sensor-bridge`` на Sound Pi (тот же образ, тот же узел)."""
    main = _healthchecks(REPO_ROOT / "docker" / "main" / "docker-compose.yaml")
    sound = _healthchecks(REPO_ROOT / "docker" / "sound" / "docker-compose.yaml")
    assert main["perception"] == "CMD-SHELL pgrep -f '[p]erception_bridge' || exit 1"
    assert main["perception"] == sound["sensor-bridge"]
