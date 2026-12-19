"""Образ консоли ``quest`` на Lyrical ставит пакеты pip в окружение и собирает узел его интерпретатором (#6302).

База образа на Lyrical — Ubuntu 26.04: системный Python там закрыт для pip (PEP 668), а модули Debian идут без RECORD,
и pip не может их ни обновить, ни заменить. Первая сборка образа на Lyrical (katana, 19.12.2026) упала на слое
``pip3 install --no-cache-dir --upgrade pip``: «externally-managed-environment». Лечение — как у CI-образа (#6355):
окружение ``/opt/robbox-venv`` с ``--system-site-packages``; его несёт база ``ros2-zenoh`` (#6378), консоль своё не
создаёт. У окружения есть вторая половина, которую легко потерять:
colcon из apt собирает узел системным Python, первая строка ``install/…/lib/rob_box_quest/quest_node`` получается
``#!/usr/bin/python3``, и ``ros2 run rob_box_quest quest_node`` стартует без aiohttp — образ собрался, консоль не
поднимается.

Сети нет: читается только Dockerfile.
"""

from __future__ import annotations

import re
import shlex
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
QUEST_DOCKERFILE = REPO / "docker" / "sound" / "quest" / "Dockerfile"
BASE_FAMILY = "ros2-zenoh"
BASE_DOCKERFILE = REPO / "docker" / "base" / f"Dockerfile.{BASE_FAMILY}"
VENV = "/opt/robbox-venv"


def _instructions(dockerfile: Path = QUEST_DOCKERFILE) -> list[str]:
    """Инструкции Dockerfile без комментариев, с продолжением строки через ``\\`` одной строкой."""
    lines = [
        line
        for line in dockerfile.read_text(encoding="utf-8").splitlines()
        if not line.lstrip().startswith("#")
    ]
    joined = re.sub(r"\\\n", " ", "\n".join(lines))
    return [" ".join(line.split()) for line in joined.splitlines() if line.strip()]


def _base_env() -> dict[str, str]:
    """Переменные ``ENV`` базы после всех её инструкций; ``$ИМЯ`` в значении раскрыто прежним значением.

    Проверяется свойство, а не строка: соседний PR вправе дописать в ``PATH`` свой каталог (#6392 поставил
    ``/opt/ros/lyrical/bin`` сразу за окружением) или записать путь через ``$VIRTUAL_ENV``. Консоли важно одно —
    окружение в ``PATH`` первое. Как в Docker, подстановка внутри одной инструкции берёт значения до неё.
    """
    env: dict[str, str] = {}
    for line in _instructions(BASE_DOCKERFILE):
        if not line.startswith("ENV "):
            continue
        tokens = shlex.split(line[len("ENV "):])
        if tokens and "=" not in tokens[0]:
            tokens = [f"{tokens[0]}={' '.join(tokens[1:])}"]
        assigned: dict[str, str] = {}
        for token in tokens:
            name, _, value = token.partition("=")
            assigned[name] = re.sub(r"\$\{?(\w+)\}?", lambda found: env.get(found.group(1), found.group(0)), value)
        env.update(assigned)
    return env


def _index(instructions: list[str], pattern: str) -> int:
    for index, line in enumerate(instructions):
        if re.search(pattern, line):
            return index
    raise AssertionError(f"в {QUEST_DOCKERFILE.relative_to(REPO)} нет инструкции по шаблону {pattern!r}")


def test_pip_installs_into_the_environment_of_the_base() -> None:
    """Окружение несёт база ros2-zenoh (#6378); консоль своё не создаёт и PATH не переставляет."""
    base_env = _base_env()
    assert base_env.get("VIRTUAL_ENV") == VENV, (
        f"база ros2-zenoh больше не несёт окружение {VENV} — консоли ставить pip некуда"
    )
    assert base_env.get("PATH", "").split(":")[0] == f"{VENV}/bin", (
        f"в базе ros2-zenoh окружение не первое в PATH ({base_env.get('PATH')}): pip и python3 слоёв консоли "
        "возьмутся системные"
    )
    instructions = _instructions()
    assert f"ARG BASE_IMAGE=ghcr.io/krikz/rob_box_base:{BASE_FAMILY}-${{ROS_DISTRO:-lyrical}}" in instructions
    assert not any("python3 -m venv" in line for line in instructions), "второе окружение поверх окружения базы"
    assert not any(re.match(r"^ENV (VIRTUAL_ENV|PATH)=", line) for line in instructions), (
        "окружение и PATH задаёт база: своя строка здесь разойдётся с ней молча"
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
