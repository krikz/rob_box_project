"""Шаг «[Sound Pi] Start Containers» в L: Deploy and Verify поднимает мост платы датчиков (#5611).

Сервис ``sensor-bridge`` стоит под профилем ``sensors``: основной ``compose up`` его не трогает, деплой
поднимает его отдельной командой. Плата датчиков при этом может быть не воткнута: контейнер видит живой
``/dev`` платы, а мост сам ждёт имя ``/dev/sensor_hub`` и начинает обмен, когда оно появилось. Поэтому
условия «плата подключена» в шаге нет: с ним мост после деплоя без платы не поднимался бы вовсе, и
воткнутая позже плата ждала бы следующего деплоя.

Команда идёт через ``deployed_env.sh exec`` — в окружении, которое записала выкатка: при
``restart_scope=changed`` там прежний PERCEPTION_TAG, если образ тот же, и мост не пересоздаётся зря
(выкатка №46, 17.12.2026).

Тест читает workflow как текст, а саму строку запускает через bash с подставными docker и deployed_env.sh.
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
ENV_EXEC = "bash ~/rob_box_project/scripts/deploy/deployed_env.sh exec "
needs_bash = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

FAKE_DOCKER = r"""#!/usr/bin/env bash
echo "docker $*" >> "$FAKE_LOG"
exit "${FAKE_DOCKER_RC:-0}"
"""
# Выбор окружения проверяют тесты deployed_env.sh; здесь — только что команда идёт через него.
FAKE_DEPLOYED_ENV = r"""#!/usr/bin/env bash
echo "deployed_env.sh $1" >> "$FAKE_LOG"
shift
exec "$@"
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


def test_bridge_starts_whether_or_not_the_board_is_plugged_in() -> None:
    line = _sensor_line()
    assert line.startswith(ENV_EXEC + START), line
    assert "/dev/sensor_hub" not in _sound_start(), "шаг не смотрит, воткнута ли плата: мост ждёт её сам"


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


def _run(tmp_path: Path, docker_rc: int = 0) -> tuple[subprocess.CompletedProcess, list[str]]:
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    (fake_bin / "docker").write_text(FAKE_DOCKER, encoding="utf-8")
    (fake_bin / "docker").chmod(0o755)
    scripts = tmp_path / "rob_box_project" / "scripts" / "deploy"
    scripts.mkdir(parents=True)
    (scripts / "deployed_env.sh").write_text(FAKE_DEPLOYED_ENV, encoding="utf-8")
    log = tmp_path / "docker.log"
    log.write_text("", encoding="utf-8")
    result = subprocess.run(
        ["bash", "-c", _sensor_line()],
        env={
            "PATH": f"{fake_bin}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
            "HOME": str(tmp_path),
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
def test_bridge_is_started_by_one_compose_call(tmp_path):
    result, calls = _run(tmp_path)

    assert result.returncode == 0, result.stderr
    assert calls == ["deployed_env.sh exec", "docker compose --profile sensors up -d sensor-bridge"]
    assert "::warning" not in result.stdout


@needs_bash
def test_failed_bridge_start_is_a_warning_not_a_failed_deploy(tmp_path):
    result, calls = _run(tmp_path, docker_rc=1)

    assert result.returncode == 0, "сбой моста не должен ронять деплой остального стека"
    assert calls == ["deployed_env.sh exec", "docker compose --profile sensors up -d sensor-bridge"]
    assert "::warning title=sensor-bridge (#5611)::" in result.stdout
