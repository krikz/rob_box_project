# -*- coding: utf-8 -*-
"""#5411: после переезда сетей голосовой e2e ходит на katana и на Sound Pi по адресам из окружения.

До 10.12.2026 katana стояла в сети робота (``10.1.1.249``), и workflow ``L: E2E Voice Test`` называл её и
Sound Pi (``10.1.1.22``) числами в 32 строках. Теперь katana стоит в сети площадки, а Sound Pi видна ей через
проброс порта на роутере робота (#4375). Адрес и порт Sound Pi раннер берёт из тех же переменных, что и деплой:
``ROBBOX_SOUND_HOST`` и ``ROBBOX_SOUND_SSH_PORT``.

Проверяется поведение шага «E2E hosts» и блока адреса в харнессе (они исполняются в bash), а также то, что
адрес-число в workflow не вернулся.

Run:
    python -m pytest tests/unit/e2e_scripts/test_issue_5411_e2e_hosts.py -v -o addopts=""
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
WORKFLOW = (REPO_ROOT / ".github" / "workflows" / "L-E2E Voice Test.yml").read_text(encoding="utf-8")
HARNESS = (REPO_ROOT / "scripts" / "ci" / "e2e" / "e2e_voice_test.sh").read_text(encoding="utf-8")
BASH = shutil.which("bash")

pytestmark = pytest.mark.skipif(BASH is None, reason="нужен bash")


def _hosts_step_script() -> str:
    """Тело ``run:`` шага «E2E hosts» — как его исполнит раннер."""
    start = WORKFLOW.index("      - name: E2E hosts (#5411)")
    end = WORKFLOW.index("      - name: Pre-flight check")
    block = WORKFLOW[start:end]
    run_at = block.index("        run: |\n") + len("        run: |\n")
    lines = block[run_at:].splitlines()
    return "\n".join(line[10:] if line.strip() else "" for line in lines) + "\n"


def _run_hosts_step(tmp_path: Path, **variables: str) -> tuple[int, dict[str, str], str]:
    github_env = tmp_path / "github_env"
    github_env.write_text("", encoding="utf-8")
    environment = {"PATH": os.environ["PATH"], "GITHUB_ENV": str(github_env), **variables}
    result = subprocess.run(
        [BASH, "-c", _hosts_step_script()], env=environment, capture_output=True, text=True, timeout=30
    )
    written = dict(
        line.split("=", 1) for line in github_env.read_text(encoding="utf-8").splitlines() if "=" in line
    )
    return result.returncode, written, result.stdout + result.stderr


def test_step_without_runner_variables_uses_the_new_network(tmp_path):
    code, written, output = _run_hosts_step(tmp_path)
    assert code == 0, output
    assert written == {
        "E2E_HOST": "192.168.2.122",
        "E2E_ROBOT_HOST": "192.168.2.121",
        "E2E_ROBOT_SSH_PORT": "2222",
    }


def test_step_takes_sound_pi_from_the_same_variables_as_deploy(tmp_path):
    code, written, output = _run_hosts_step(
        tmp_path, ROBBOX_SOUND_HOST="sound.example.lan", ROBBOX_SOUND_SSH_PORT="2022", E2E_HOST="katana.lan"
    )
    assert code == 0, output
    assert written == {
        "E2E_HOST": "katana.lan",
        "E2E_ROBOT_HOST": "sound.example.lan",
        "E2E_ROBOT_SSH_PORT": "2022",
    }


def test_step_host_without_port_means_port_22(tmp_path):
    """Раннер внутри сети робота задаёт только адрес платы — порт тогда обычный, не порт проброса."""
    code, written, output = _run_hosts_step(tmp_path, ROBBOX_SOUND_HOST="10.1.1.22")
    assert code == 0, output
    assert written["E2E_ROBOT_HOST"] == "10.1.1.22"
    assert written["E2E_ROBOT_SSH_PORT"] == "22"


@pytest.mark.parametrize(
    "variables",
    [
        {"ROBBOX_SOUND_HOST": "10.1.1.22; rm -rf /"},
        {"E2E_HOST": "192.168.2.122 -oProxyCommand=x"},
        {"ROBBOX_SOUND_HOST": "192.168.2.121", "ROBBOX_SOUND_SSH_PORT": "22a"},
    ],
)
def test_step_refuses_a_bad_address_or_port(tmp_path, variables):
    code, written, output = _run_hosts_step(tmp_path, **variables)
    assert code == 2, output
    assert "E2E_FATAL" in output
    assert written == {}, "в окружение следующих шагов ушло неверное значение"


def test_step_empty_port_variable_means_the_default(tmp_path):
    """Пустая переменная раннера равна отсутствующей: действует умолчание, а не пустой порт."""
    code, written, output = _run_hosts_step(tmp_path, ROBBOX_SOUND_SSH_PORT="")
    assert code == 0, output
    assert written["E2E_ROBOT_SSH_PORT"] == "2222"


def test_workflow_has_no_numeric_robot_network_address():
    numeric = [line.strip() for line in WORKFLOW.splitlines() if re.search(r"\b10\.1\.1\.\d+\b", line)]
    assert numeric == [], "адрес из сети робота вернулся в workflow числом"


def test_every_ssh_to_sound_pi_names_the_port():
    commands = [line for line in WORKFLOW.splitlines() if "ros2@${E2E_ROBOT_HOST}" in line]
    assert len(commands) == 5, "изменилось число обращений workflow к Sound Pi — проверь порт в каждом"
    for line in commands:
        assert '-p "${E2E_ROBOT_SSH_PORT}"' in line, f"обращение к Sound Pi без порта проброса: {line.strip()}"


def test_harness_gets_address_and_port_from_the_workflow():
    launch = next(line for line in WORKFLOW.splitlines() if "export ROBOT_HOST=" in line)
    assert "export ROBOT_HOST='${E2E_ROBOT_HOST}'" in launch
    assert "export ROBOT_SSH_PORT='${E2E_ROBOT_SSH_PORT}'" in launch


def _harness_address_block() -> str:
    start = HARNESS.index('if [ -n "${ROBOT_HOST:-}" ]; then')
    end = HARNESS.index("# Override для локального тестирования")
    return HARNESS[start:end]


@pytest.mark.parametrize(
    ("variables", "expected"),
    [
        ({}, "-p 2222 ros2@192.168.2.121"),
        ({"ROBOT_HOST": "10.1.1.22"}, "-p 22 ros2@10.1.1.22"),
        ({"ROBOT_HOST": "192.168.2.121", "ROBOT_SSH_PORT": "2222"}, "-p 2222 ros2@192.168.2.121"),
        ({"ROBOT_SSH_PORT": "2022"}, "-p 2022 ros2@192.168.2.121"),
    ],
)
def test_harness_ssh_command_carries_the_port(variables, expected):
    script = _harness_address_block() + '\nprintf "%s\\n" "$ROBOT_SSH"\n'
    environment = {"PATH": os.environ["PATH"], "SSHPASS": "x", **variables}
    result = subprocess.run([BASH, "-c", "set -u\n" + script], env=environment, capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip().endswith(expected), result.stdout
