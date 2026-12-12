"""Одна арена glibc у долгоживущих узлов Main Pi (#5242, ADR-0179 §4, опыт Э10).

Узел, который живёт долго рядом с появляющимися и исчезающими узлами (стенд HIL, перезапуски служб, команды CLI),
копит память в аренах потоков zenoh: glibc заводит арену на поток, а память арены сама возвращается ядру только
с верхнего края. Стенд ПК (rmw_zenoh 0.1.11), 12 залпов по 17 узлов рядом с долгоживущим узлом rclpy: без переменной
+106…+121 МиБ, с ``MALLOC_ARENA_MAX=1`` +32…+37 МиБ после первого залпа и дальше ровно. Main Pi, 12.12.2026: за сеанс
стенда ``perception`` 210 -> 414 МиБ, ``teleop`` 60 -> 93 МиБ; после сеанса у каждого узла 34–45 МиБ в 11–22 аренах.

Тесты держат три вещи: у измеренных служб переменная равна 1; других служб с переменной нет; переменная доходит
до процесса узла - обёртка, стартовый скрипт и launch-файл её не меняют.

Docker не нужен.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
DOCKER = REPO_ROOT / "docker"
SESSION_TEMPLATE = DOCKER / "common" / "config" / "zenoh_session_config.json5"
BOARDS = ("main", "vision", "sound")
VARIABLE = "MALLOC_ARENA_MAX"

# Плата и служба. Новая строка здесь - решение с замером, а не копия соседней службы: узлы C++, которые часто
# выделяют память из нескольких потоков (nav2, rtabmap), на одной арене не измерены.
SINGLE_ARENA = (("main", "perception"), ("main", "teleop"))

BASH = shutil.which("bash")
needs_bash = pytest.mark.skipif(BASH is None, reason="нет bash в PATH")


def _services(board: str) -> dict:
    with (DOCKER / board / "docker-compose.yaml").open(encoding="utf-8") as handle:
        return yaml.safe_load(handle)["services"]


def _values(service: dict, key: str) -> list[str]:
    """Все значения переменной в окружении службы: окружение бывает списком строк и словарём."""
    environment = service.get("environment") or []
    if isinstance(environment, dict):
        return [str(environment[key])] if key in environment else []
    return [str(item).partition("=")[2] for item in environment if str(item).partition("=")[0] == key]


def _host_path(board: str, service: dict, container_path: str) -> Path:
    """Файл репозитория за путём в контейнере - по томам службы."""
    for volume in service.get("volumes") or []:
        source, _, rest = str(volume).partition(":")
        target = rest.split(":")[0].rstrip("/")
        if source.startswith(".") and container_path.startswith(target + "/"):
            return (DOCKER / board / source / container_path[len(target) + 1 :]).resolve()
    raise AssertionError(f"{board}: том с {container_path} не найден")


@pytest.mark.parametrize("board, name", SINGLE_ARENA)
def test_long_lived_service_runs_with_one_arena(board: str, name: str) -> None:
    """Переменная стоит один раз и равна 1: при двух строках compose берёт последнюю."""
    assert _values(_services(board)[name], VARIABLE) == ["1"]


def test_variable_is_set_only_for_measured_services() -> None:
    found = sorted(
        (board, name) for board in BOARDS for name, service in _services(board).items() if _values(service, VARIABLE)
    )
    expected = sorted(SINGLE_ARENA)
    assert found == expected, f"{VARIABLE} стоит у {found}, в списке теста {expected}: службе нужен замер (#5242)"


@needs_bash
@pytest.mark.parametrize("board, name", SINGLE_ARENA)
def test_wrapper_passes_variable_to_command(board: str, name: str, tmp_path: Path) -> None:
    """Настоящая обёртка службы, вместо стартового скрипта - ``printenv``."""
    service = _services(board)[name]
    wrapper = _host_path(board, service, service["command"][0])
    environment = {
        "PATH": os.environ.get("PATH", ""),
        "ROBOT_ID": "RBXU100001",
        "ZENOH_LISTEN_IP": "10.1.1.10",
        "ZENOH_SESSION_TEMPLATE": SESSION_TEMPLATE.as_posix(),
        "ZENOH_SESSION_CONFIG_OUT": (tmp_path / "session.json5").as_posix(),
        VARIABLE: _values(service, VARIABLE)[-1],
    }
    result = subprocess.run(
        [BASH, wrapper.as_posix(), "printenv", VARIABLE],
        env=environment,
        capture_output=True,
        text=True,
        encoding="utf-8",
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert result.stdout.splitlines()[-1] == "1"


@pytest.mark.parametrize("board, name", SINGLE_ARENA)
def test_start_script_and_launch_keep_environment(board: str, name: str) -> None:
    """Стартовый скрипт переменную не трогает и окружение не чистит; launch-файл не задаёт узлам ``env=``."""
    service = _services(board)[name]
    script = _host_path(board, service, service["command"][1]).read_text(encoding="utf-8")
    assert VARIABLE not in script, "значение задаёт compose: второе место в скрипте его перекроет"
    assert not re.search(r"\benv\s+(-i|-u)\b", script)
    for package, launch_name in re.findall(r"ros2 launch (\S+) (\S+\.launch\.py)", script):
        launch_file = REPO_ROOT / "src" / package / "launch" / launch_name
        assert launch_file.is_file(), launch_file
        # ``env=`` у действия launch заменяет окружение процесса целиком; ``additional_env=`` дополняет.
        assert not re.search(r"(?<![a-z_])env\s*=", launch_file.read_text(encoding="utf-8")), launch_file
