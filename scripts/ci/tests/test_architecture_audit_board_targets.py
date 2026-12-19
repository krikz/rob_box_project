"""«L: Architecture Audit» ходит на платы туда же, куда деплой (#4375).

13.12.2026 запуск 49031580361 упал на первом шаге: «ssh: connect to host 10.1.1.20 port 22: Connection timed out».
Аудит звал платы по адресам сети робота, записанным в самом workflow. Сборочная машина с 10.12.2026 стоит вне этой
сети и видит платы через проброс портов на роутере робота: адрес у трёх плат один, порт ssh у каждой свой. Деплой
берёт адреса и порты из переменных раннера (ROBBOX_MAIN_HOST, ROBBOX_MAIN_SSH_PORT и остальные) и зовёт платы по именам
из файла настроек ssh, который пишет scripts/ci/board_ssh_targets.sh. Аудит теперь делает то же.

Шаг «Board ssh targets» идёт по-настоящему, через bash, из корня репозитория; файлы шага (GITHUB_ENV, RUNNER_TEMP) —
в каталоге теста. Остальные шаги проверяются по тексту: ssh по ним в тесте не ходит.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
WORKFLOW = ROOT / ".github" / "workflows" / "L-Architecture Audit.yml"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

FORWARDED = {
    "ROBBOX_MAIN_HOST": "192.168.2.121",
    "ROBBOX_VISION_HOST": "192.168.2.121",
    "ROBBOX_SOUND_HOST": "192.168.2.121",
    "ROBBOX_MAIN_SSH_PORT": "2220",
    "ROBBOX_VISION_SSH_PORT": "2221",
    "ROBBOX_SOUND_SSH_PORT": "2222",
}
ROBBOX_NAMES = (*FORWARDED, "MAIN_HOST_INPUT", "VISION_HOST_INPUT", "SOUND_HOST_INPUT")


def _workflow() -> dict:
    return yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))


def _steps() -> list[dict]:
    return _workflow()["jobs"]["runtime"]["steps"]


def _step(name: str) -> dict:
    found = [step for step in _steps() if step.get("name") == name]
    assert len(found) == 1, f"шаг «{name}» в workflow: {len(found)}"
    return found[0]


def _targets(tmp_path: Path, **env: str) -> dict[str, str]:
    """Прогон шага «Board ssh targets»; что он записал в GITHUB_ENV (побеждает последняя запись ключа)."""
    full_env = {name: value for name, value in os.environ.items() if name not in ROBBOX_NAMES}
    full_env.update(env)
    full_env["GITHUB_ENV"] = str(tmp_path / "gh_env")
    full_env["RUNNER_TEMP"] = str(tmp_path)
    done = subprocess.run(
        ["bash", "-c", _step("Board ssh targets")["run"]], cwd=ROOT, env=full_env, capture_output=True, timeout=30
    )
    assert done.returncode == 0, done.stderr.decode("utf-8", "replace")
    written = {}
    for line in (tmp_path / "gh_env").read_text(encoding="utf-8").splitlines():
        key, _, value = line.partition("=")
        written[key] = value
    return written


def test_boards_behind_port_forwards_are_called_by_name_through_the_ssh_config(tmp_path):
    """Переменные раннера сборочной машины после переезда: один адрес, три порта."""
    got = _targets(tmp_path, **FORWARDED)

    config = tmp_path / "robbox_audit_ssh_config"
    assert (got["main_pi_ip"], got["vision_pi_ip"], got["sound_pi_ip"]) == (
        "robbox-main",
        "robbox-vision",
        "robbox-sound",
    )
    assert got["ssh_target_opts"] == f"-F {config} "
    assert got["audit_ssh_config"] == str(config)
    assert (got["main_pi_addr"], got["main_pi_ssh_port"]) == ("192.168.2.121", "2220")
    text = config.read_text(encoding="utf-8")
    assert "Host robbox-main\n    HostName 192.168.2.121\n    Port 2220\n" in text
    assert "Host robbox-sound\n    HostName 192.168.2.121\n    Port 2222\n" in text


def test_runner_inside_the_robot_network_calls_boards_by_address(tmp_path):
    """Без переменных — адреса плат на проводе, как у деплоя; файла настроек ssh нет."""
    got = _targets(tmp_path)

    assert (got["main_pi_ip"], got["vision_pi_ip"], got["sound_pi_ip"]) == ("10.1.1.10", "10.1.1.11", "10.1.1.12")
    assert got["ssh_target_opts"] == ""
    assert got["audit_ssh_config"] == ""
    assert not (tmp_path / "robbox_audit_ssh_config").exists()


def test_host_typed_at_dispatch_wins_over_the_runner_variable(tmp_path):
    got = _targets(tmp_path, MAIN_HOST_INPUT="10.1.1.20", ROBBOX_MAIN_HOST="192.168.2.121")

    assert got["main_pi_ip"] == "10.1.1.20"
    assert got["vision_pi_ip"] == "10.1.1.11"


def test_dispatch_form_has_no_board_address_of_its_own():
    """Адрес в форме запуска пережил бы следующий переезд так же, как 10.1.1.20 пережил этот."""
    inputs = _workflow()[True]["workflow_dispatch"]["inputs"]  # yaml читает ключ `on` как True
    for name in ("main_host", "vision_host", "sound_host"):
        assert inputs[name]["default"] == "", name
    text = WORKFLOW.read_text(encoding="utf-8")
    code = "\n".join(line for line in text.splitlines() if not line.lstrip().startswith("#"))
    assert not re.search(r"10\.1\.1\.2[0-2]\b", code), "адрес платы по Wi-Fi сети робота записан в workflow"


def test_targets_step_runs_before_the_first_ssh():
    names = [step.get("name") for step in _steps()]
    assert (
        names.index("Board ssh targets")
        < names.index("Check Pi SSH access")
        < names.index("Capture Pi ROS2 runtime graphs")
    )


def test_ssh_check_uses_the_names_the_config_and_unmarked_packets():
    run = _step("Check Pi SSH access")["run"]
    assert 'targets=("$RUNTIME_USER@$main_pi_ip")' in run
    assert "$RUNTIME_USER@$vision_pi_ip" in run and "$RUNTIME_USER@$sound_pi_ip" in run
    ssh_lines = [line.strip() for line in run.splitlines() if line.strip().startswith("sshpass -e ssh")]
    assert len(ssh_lines) == 1
    assert ssh_lines[0].startswith("sshpass -e ssh $ssh_target_opts "), "файл настроек ssh идёт первым"
    assert "-o IPQoS=none" in ssh_lines[0], "ssh не метит пакеты классом обслуживания (#5535)"
    assert not re.search(r"\$(MAIN|VISION|SOUND)_HOST\b", run)


def test_capture_passes_the_names_and_the_ssh_config_to_the_tool():
    run = _step("Capture Pi ROS2 runtime graphs")["run"]
    assert 'capture "$main_pi_ip" "$MAIN_CONTAINER" architecture/runtime-main.json' in run
    assert 'capture "$vision_pi_ip" "$VISION_CONTAINER"' in run and 'capture "$sound_pi_ip" "$SOUND_CONTAINER"' in run
    assert 'if [ -n "$audit_ssh_config" ]; then' in run
    assert 'args+=(--ssh-config "$audit_ssh_config")' in run
    assert not re.search(r"\$(MAIN|VISION|SOUND)_HOST\b", run)


@pytest.mark.parametrize(
    "role, input_name",
    [("main", "main_container"), ("vision", "vision_container"), ("sound", "sound_container")],
)
def test_default_containers_mount_the_tool_script(role, input_name):
    """Команды в контейнере идут через /ros_scripts/ros_tool.sh: без тома аудит упал бы с «No such file»."""
    container = _workflow()[True]["workflow_dispatch"]["inputs"][input_name]["default"]
    compose = yaml.safe_load((ROOT / "docker" / role / "docker-compose.yaml").read_text(encoding="utf-8"))
    services = [
        service for name, service in compose["services"].items() if service.get("container_name", name) == container
    ]
    assert len(services) == 1, f"{role}: контейнер {container} в compose: {len(services)}"
    assert "../common/scripts:/ros_scripts:ro" in services[0]["volumes"]
