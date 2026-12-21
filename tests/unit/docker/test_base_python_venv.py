"""Базы образов робота на Lyrical: пакеты pip — в окружении /opt/robbox-venv поверх системного Python (#6302).

На Ubuntu 26.04 (Resolute) модули Python ставит Debian без RECORD: pip их не заменяет («uninstall-no-record-file» —
так падали CI-образ, #6355, и `voice_base` на `pip install --upgrade pip`), а PEP 668 не даёт ставить в систему без
``--break-system-packages``. Поэтому базы, на которых стоят службы, держат одно окружение для всех образов:

- ``python3 -m venv --system-site-packages`` — ``rclpy``, пакеты ROS и модули Debian видны, pip в окружении системного
  не трогает и не ставит заново то, что уже есть;
- окружение первым в ``PATH``: ``python3``, ``pip`` и ``pip3`` в Dockerfile служб — из него;
- ``colcon`` в окружении — обёртка над ``colcon_core`` из apt. Иначе colcon работает интерпретатором ``/usr/bin/python3``,
  точки входа узлов Python получают шебанг системного Python и пакеты pip не видят. С обёрткой — шебанг окружения
  (проверено сборкой пакета ament_python в Lyrical: ``ros2 run`` видит пакет pip, а не модуль Debian);
- ``ros2`` в окружении — обёртка над ``ros2cli`` из apt тем же приёмом. ``ros2 launch`` исполняет launch-файл в своём
  процессе: с шебангом ``/usr/bin/python3`` файл, импортирующий пакет pip (ядро диалога у голоса), падает
  ``ModuleNotFoundError`` на старте контейнера при зелёной сборке (находка Зуба). ``/opt/ros/<дистрибутив>/bin`` стоит в
  ``PATH`` сразу за окружением: ``setup.bash`` и ``ros_entrypoint.sh`` уже стоящий в PATH каталог вперёд не переносят,
  поэтому обёртка остаётся первой.

Новая база робота с ``RMW_IMPLEMENTATION=rmw_zenoh_cpp`` — добавить в ``BASES``, когда в ней появится этот блок.
"""

import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
VENV = "/opt/robbox-venv"
BASES = (
    "docker/base/Dockerfile.ros2-zenoh",
    "docker/base/Dockerfile.rtabmap",
)


def _instructions(dockerfile: str) -> list[str]:
    """Инструкции Dockerfile одной строкой каждая, без комментариев и продолжений строк."""
    lines = [line for line in (ROOT / dockerfile).read_text(encoding="utf-8").splitlines()
             if not line.lstrip().startswith("#")]
    joined = re.sub(r"\\\n", " ", "\n".join(lines))
    return [line.strip() for line in joined.splitlines() if line.strip()]


def _index(instructions: list[str], pattern: str) -> int:
    for number, instruction in enumerate(instructions):
        if re.search(pattern, instruction):
            return number
    return -1


@pytest.mark.parametrize("dockerfile", BASES)
def test_base_installs_venv_support(dockerfile: str) -> None:
    apt = [line for line in _instructions(dockerfile) if "apt-get install" in line]
    assert any(re.search(r"\bpython3-venv\b", line) for line in apt), f"{dockerfile}: нет python3-venv (ensurepip)"


@pytest.mark.parametrize("dockerfile", BASES)
def test_base_creates_venv_over_system_site_packages(dockerfile: str) -> None:
    instructions = _instructions(dockerfile)
    assert f"ENV VIRTUAL_ENV={VENV}" in instructions, dockerfile
    create = _index(instructions, r'python3 -m venv --system-site-packages "\$VIRTUAL_ENV"')
    assert create >= 0, f"{dockerfile}: окружение без --system-site-packages — rclpy и пакеты apt не будут видны"
    assert "from colcon_core.command import main" in instructions[create], (
        f"{dockerfile}: нет обёртки colcon — узлы Python получат шебанг /usr/bin/python3 и не увидят пакеты pip"
    )


@pytest.mark.parametrize("dockerfile", BASES)
def test_base_wraps_ros2_cli_with_the_venv_interpreter(dockerfile: str) -> None:
    instructions = _instructions(dockerfile)
    create = _index(instructions, r"python3 -m venv --system-site-packages")
    assert create >= 0, dockerfile
    assert "from ros2cli.cli import main" in instructions[create] and '"$VIRTUAL_ENV/bin/ros2"' in instructions[create], (
        f"{dockerfile}: нет обёртки ros2 — ros2 launch пойдёт /usr/bin/python3, и launch-файл не увидит пакеты pip"
    )


@pytest.mark.parametrize("dockerfile", BASES)
def test_venv_is_first_on_path_and_ros_bin_right_behind_it(dockerfile: str) -> None:
    instructions = _instructions(dockerfile)
    create = _index(instructions, r"python3 -m venv --system-site-packages")
    path = _index(instructions, r"^ENV PATH=")
    assert path > create >= 0, f"{dockerfile}: PATH на окружение раньше, чем оно создано"
    entries = instructions[path].split("=", 1)[1].split(":")
    assert entries[0] == f"{VENV}/bin", f"{dockerfile}: окружение не первое в PATH: {entries}"
    assert re.fullmatch(r"/opt/ros/(lyrical|\$\{ROS_DISTRO\})/bin", entries[1]), (
        f"{dockerfile}: /opt/ros/<дистрибутив>/bin не стоит сразу за окружением — setup.bash поставит его вперёд "
        f"и ros2 снова пойдёт системным Python: {entries}"
    )
