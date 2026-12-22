"""В каждом образе Lyrical пакеты ROS одной синхронизации (#6302).

Ядро в ``ros:lyrical-ros-base`` собрано раньше пакетов, которые ставят слои образа. Разные синхронизации ROS
расходятся в ABI: в образе сима 19.12.2026 (rcl/rclcpp/rosidl от 06.06, controller_manager/gz_ros2_control от 16.12)
``spawner`` падал на «undefined symbol has_buffer_fields_service_msgs__msg__ServiceEventInfo», а ``gz_ros2_control``
— на SIGSEGV в ``Configure``. ``apt-get install`` уже стоящие пакеты не обновляет: зависимости ROS без версий.

Правило: после каждого слоя, ставящего пакеты ROS, образ приходит к одной синхронизации — ``dist-upgrade`` в
самом слое перед ``install`` или отдельным слоем после всех установок (``docker/sim/Dockerfile``).
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
ROS_PACKAGE = re.compile(r"ros-(\$\{ROS_DISTRO\}|lyrical)-")
#: Образы не ROS: проба кеша apt сборочной машины (git и curl).
SKIP = {"docker/build/test/Dockerfile"}


def _dockerfiles() -> list[Path]:
    return sorted(
        path
        for path in (REPO / "docker").rglob("Dockerfile*")
        if path.is_file() and path.relative_to(REPO).as_posix() not in SKIP
    )


def _run_blocks(text: str) -> list[str]:
    """Инструкции RUN целиком: строки с ``\\`` в конце и комментарии внутри продолжения (Docker их пропускает)."""
    lines = text.split("\n")
    blocks = []
    index = 0
    while index < len(lines):
        if re.match(r"^\s*RUN\b", lines[index]):
            start = index
            while index + 1 < len(lines) and (
                lines[index].rstrip().endswith("\\") or lines[index].strip().startswith("#")
            ):
                index += 1
            blocks.append("\n".join(lines[start:index + 1]))
        index += 1
    return blocks


def _install_commands(block: str) -> list[str]:
    """Команды ``apt-get install`` слоя с их аргументами — до следующего ``&&``, ``||``, ``;`` или конца слоя.

    Пакет ROS считается только здесь: слой, который сверяет версии через ``dpkg-query ros-…`` и ставит одни
    инструменты сборки (Nav2 из исходников, #6302), пакетов ROS не ставит.
    """
    joined = re.sub(r"\\\s*\n", " ", block)
    joined = "\n".join(line for line in joined.split("\n") if not line.strip().startswith("#"))
    return re.findall(r"apt-get\s+install\b(.*?)(?=&&|\|\||;|$)", joined, flags=re.S)


def _installs_ros(block: str) -> bool:
    return any(ROS_PACKAGE.search(command) for command in _install_commands(block))


def _upgrades_before_install(block: str) -> bool:
    upgrade = block.find("dist-upgrade")
    return upgrade != -1 and upgrade < block.find("apt-get install")


@pytest.mark.parametrize("dockerfile", _dockerfiles(), ids=lambda path: path.relative_to(REPO).as_posix())
def test_ros_packages_end_up_in_one_sync(dockerfile: Path) -> None:
    blocks = _run_blocks(dockerfile.read_text(encoding="utf-8"))
    for number, block in enumerate(blocks):
        if not _installs_ros(block) or _upgrades_before_install(block):
            continue
        later = blocks[number + 1:]
        assert any("dist-upgrade" in other for other in later), (
            f"{dockerfile.relative_to(REPO)}: слой ставит пакеты ROS без dist-upgrade, и позже его нет — "
            f"ядро базового образа останется другой синхронизации:\n{block[:400]}"
        )


def test_version_check_of_ros_packages_is_not_an_install() -> None:
    """Слой сверяет версии пакетов ROS и ставит инструменты сборки — пакетов ROS он не ставит."""
    check_only = (
        'RUN version=$(dpkg-query -W ros-${ROS_DISTRO}-nav2-controller) \\\n'
        '    && apt-get update && apt-get install -y \\\n'
        '    build-essential \\\n'
        '    patch \\\n'
        '    && mkdir -p /tmp/src'
    )
    assert not _installs_ros(check_only)
    installs = 'RUN apt-get update && apt-get install -y \\\n    curl \\\n    ros-${ROS_DISTRO}-twist-mux \\\n    && rm -rf /x'
    assert _installs_ros(installs)
    after_other = 'RUN apt-get install -y curl && echo ros-lyrical-x && apt-get install -y ros-lyrical-nav2-msgs'
    assert _installs_ros(after_other)


def test_rule_sees_the_layers_it_guards() -> None:
    """Правило не пустое: образы робота и сима ставят пакеты ROS, комментарии внутри RUN не рвут слой."""
    checked = {
        path.relative_to(REPO).as_posix()
        for path in _dockerfiles()
        if any(_installs_ros(block) for block in _run_blocks(path.read_text(encoding="utf-8")))
    }
    assert {
        "docker/base/Dockerfile.ros2-zenoh",
        "docker/main/twist_mux/Dockerfile",
        "docker/sim/Dockerfile",
        "docker/vision/oak-d/Dockerfile",
    } <= checked
