"""Шаг «[Sound Pi] Start Containers» в L: Deploy and Verify поднимает мост платы датчиков (#5611).

Сервис ``sensor-bridge`` стоит под профилем ``sensors`` и сам не стартует. Деплой поднимает его, только когда
плата датчиков подключена к Sound Pi: тогда udev даёт ей имя ``/dev/sensor_hub``, которое монтирует сервис.
Без платы docker не смог бы создать контейнер, и деплой краснел бы на роботе, где платы нет.

Тест читает workflow как текст, а саму строку запускает через bash с подставным docker.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
WORKFLOW = REPO_ROOT / ".github" / "workflows" / "L-Deploy and Verify.yml"
START = "docker compose --profile sensors up -d sensor-bridge"
DEVICE = "/dev/sensor_hub"
needs_bash = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

FAKE_DOCKER = r"""#!/usr/bin/env bash
echo "docker $*" >> "$FAKE_LOG"
exit "${FAKE_DOCKER_RC:-0}"
"""


def _steps() -> dict[str, str]:
    parts = re.split(r"(?m)^      - name: ", WORKFLOW.read_text(encoding="utf-8"))[1:]
    return {part.splitlines()[0].strip().strip('"'): part for part in parts}


def _sound_start() -> str:
    return _steps()["[Sound Pi] Start Containers"]


def _sensor_line() -> str:
    """Строка шага с запуском моста, как она написана внутри команды для ssh (без переноса в конце)."""
    lines = [line.strip() for line in _sound_start().splitlines() if START in line]
    assert len(lines) == 1, f"строк с запуском sensor-bridge: {len(lines)}, ожидалась одна"
    return lines[0].rstrip("\\").strip()


def test_bridge_starts_only_when_the_board_is_plugged_in() -> None:
    line = _sensor_line()
    assert line.startswith(f"if [ -e {DEVICE} ]; then {START}"), line
    assert "else echo" in line and line.endswith("fi;"), "без платы шаг говорит об этом и идёт дальше"


def test_bridge_is_best_effort_and_keeps_the_exit_code_of_the_main_compose_up() -> None:
    """Сбой моста - предупреждение; код шага остаётся кодом основного `compose up`."""
    body = _sound_start()
    main_up = body.index("docker compose up -d --force-recreate --pull never --remove-orphans; rc=")
    bridge = body.index(START)
    exit_code = body.index("exit \\$rc")
    assert main_up < bridge < exit_code
    assert f"{START} || echo '::warning" in body


def test_only_sound_pi_starts_the_bridge() -> None:
    owners = [name for name, body in _steps().items() if START in body]
    assert owners == ["[Sound Pi] Start Containers"]


def _run(tmp_path: Path, plugged: bool, docker_rc: int = 0) -> tuple[subprocess.CompletedProcess, list[str]]:
    device = tmp_path / "sensor_hub"
    if plugged:
        device.write_text("", encoding="utf-8")
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    (fake_bin / "docker").write_text(FAKE_DOCKER, encoding="utf-8")
    (fake_bin / "docker").chmod(0o755)
    log = tmp_path / "docker.log"
    log.write_text("", encoding="utf-8")
    script = _sensor_line().replace(DEVICE, str(device))
    result = subprocess.run(
        ["bash", "-c", script],
        env={
            "PATH": f"{fake_bin}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
            "FAKE_LOG": str(log),
            "FAKE_DOCKER_RC": str(docker_rc),
        },
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=30,
    )
    return result, log.read_text(encoding="utf-8").splitlines()


@needs_bash
def test_plugged_board_gets_its_bridge(tmp_path):
    result, calls = _run(tmp_path, plugged=True)

    assert result.returncode == 0, result.stderr
    assert calls == ["docker compose --profile sensors up -d sensor-bridge"]


@needs_bash
def test_robot_without_the_board_starts_nothing_and_says_so(tmp_path):
    result, calls = _run(tmp_path, plugged=False)

    assert result.returncode == 0, result.stderr
    assert calls == []
    assert "платы датчиков нет" in result.stdout


@needs_bash
def test_failed_bridge_start_is_a_warning_not_a_failed_deploy(tmp_path):
    result, calls = _run(tmp_path, plugged=True, docker_rc=1)

    assert result.returncode == 0, "сбой моста не должен ронять деплой остального стека"
    assert calls == ["docker compose --profile sensors up -d sensor-bridge"]
    assert "::warning title=sensor-bridge (#5611)::" in result.stdout
