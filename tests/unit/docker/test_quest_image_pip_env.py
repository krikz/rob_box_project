"""Образ консоли ``quest`` на Lyrical ставит пакеты pip в окружение и собирает узел его интерпретатором (#6302).

База образа на Lyrical — Ubuntu 26.04: системный Python там закрыт для pip (PEP 668), а модули Debian идут без RECORD,
и pip не может их ни обновить, ни заменить. Первая сборка образа на Lyrical (katana, 19.12.2026) упала на слое
``pip3 install --no-cache-dir --upgrade pip``: «externally-managed-environment». Лечение — как у CI-образа (#6355):
окружение ``/opt/robbox-venv`` с ``--system-site-packages``. У него есть вторая половина, которую легко потерять:
colcon из apt собирает узел системным Python, первая строка ``install/…/lib/rob_box_quest/quest_node`` получается
``#!/usr/bin/python3``, и ``ros2 run rob_box_quest quest_node`` стартует без aiohttp — образ собрался, консоль не
поднимается.

Сети нет: читается только Dockerfile.
"""

from __future__ import annotations

import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
QUEST_DOCKERFILE = REPO / "docker" / "sound" / "quest" / "Dockerfile"
VENV = "/opt/robbox-venv"


def _instructions() -> list[str]:
    """Инструкции Dockerfile без комментариев, с продолжением строки через ``\\`` одной строкой."""
    lines = [
        line
        for line in QUEST_DOCKERFILE.read_text(encoding="utf-8").splitlines()
        if not line.lstrip().startswith("#")
    ]
    joined = re.sub(r"\\\n", " ", "\n".join(lines))
    return [" ".join(line.split()) for line in joined.splitlines() if line.strip()]


def _index(instructions: list[str], pattern: str) -> int:
    for index, line in enumerate(instructions):
        if re.search(pattern, line):
            return index
    raise AssertionError(f"в {QUEST_DOCKERFILE.relative_to(REPO)} нет инструкции по шаблону {pattern!r}")


def test_pip_installs_into_the_shared_environment() -> None:
    instructions = _instructions()
    env_at = _index(instructions, rf"^ENV VIRTUAL_ENV={VENV}$")
    path_at = _index(instructions, rf"^ENV PATH={VENV}/bin:\$PATH$")
    create_at = _index(instructions, r"python3 -m venv --system-site-packages \"\$VIRTUAL_ENV\"")
    first_pip = _index(instructions, r"^RUN pip3? install ")
    assert env_at < create_at < path_at < first_pip, (
        "окружение создаётся и встаёт в PATH до первой установки pip: иначе pip идёт в системный Python"
    )
    pip_lines = [line for line in instructions if re.search(r"\bpip3? install\b", line)]
    assert pip_lines, "в образе консоли есть установки pip — тест читает не тот Dockerfile?"
    for line in pip_lines:
        assert "--break-system-packages" not in line, f"pip ставит в окружение, флаг не нужен: {line}"
        assert "--upgrade pip" not in line, f"pip окружения свежий, обновлять его незачем (#4940 — это Humble): {line}"
        for flag in ("--prefix", "--target", "--user"):
            assert flag not in line, f"{flag} уводит пакеты мимо окружения: {line}"


def test_numpy_stays_the_system_one() -> None:
    """Пакеты ROS собраны против numpy Debian; колесо opencv не должно привести своё в окружение."""
    instructions = _instructions()
    line = instructions[_index(instructions, r"opencv-python-headless")]
    assert f"sys.prefix == \'{VENV}\'" in line, line
    assert "numpy.__file__.startswith(\'/usr/lib/python3/dist-packages/\')" in line, line


def test_the_node_is_built_by_the_environment_interpreter() -> None:
    instructions = _instructions()
    build = instructions[_index(instructions, r"colcon build")]
    assert "python3 -m colcon build" in build, (
        f"colcon зовётся интерпретатором окружения, а не /usr/bin/colcon: {build}"
    )
    assert f"grep -q \'^#!{VENV}/bin/python\'" in build, (
        "слой сборки сверяет первую строку исполняемого файла узла — без этого образ с узлом на системном Python "
        f"соберётся и не стартует: {build}"
    )
    assert "/ws/install/rob_box_quest/lib/rob_box_quest/quest_node" in build, build
