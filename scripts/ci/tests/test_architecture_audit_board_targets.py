"""«L: Architecture Audit» ходит на платы туда же, куда деплой (#4375).

13.12.2026 запуск 49031580361 упал на первом шаге: «ssh: connect to host 10.1.1.20 port 22: Connection timed out».
Аудит звал платы по адресам сети робота, записанным в самом workflow. Сборочная машина с 10.12.2026 стоит вне этой
сети и видит платы через проброс портов на роутере робота: адрес у трёх плат один, порт ssh у каждой свой. Деплой
берёт адреса и порты из переменных раннера (ROBBOX_MAIN_HOST, ROBBOX_MAIN_SSH_PORT и остальные) и зовёт платы по именам
из файла настроек ssh, который пишет scripts/ci/board_ssh_targets.sh. Аудит теперь делает то же.

Шаг «Board ssh targets» идёт по-настоящему, через bash, из корня репозитория; файлы шага (GITHUB_ENV, RUNNER_TEMP) —
в каталоге теста.

Входит аудит ключом выкатки, как она сама (#5400). Шаг «Check Pi SSH access» тоже идёт по-настоящему: ssh подменён
записью своих параметров, а список ключей — каталогом теста, закрытой части настоящего ключа здесь нет. Остальные
шаги проверяются по тексту.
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
SECRET = "ROBBOX_DEPLOY_SSH_KEY"
# В CI ssh-keygen обязан быть: пропуск там означал бы, что вход аудита никто не проверил.
needs_ssh_keygen = pytest.mark.skipif(
    shutil.which("ssh-keygen") is None and "GITHUB_ACTIONS" not in os.environ, reason="нужен ssh-keygen"
)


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


class _Runner:
    """Каталог раннера и чекаут, в списке ключей которого стоит ``listed``; ``ssh`` пишет свои параметры в файл."""

    def __init__(self, tmp_path: Path, listed: str):
        self.temp = tmp_path / "runner_temp"
        self.temp.mkdir()
        self.env_file = tmp_path / "github_env"
        self.calls_file = tmp_path / "ssh_calls"
        self.checkout = tmp_path / "checkout"
        keys = self.checkout / "host" / "common" / "ssh"
        keys.mkdir(parents=True)
        (keys / "authorized_keys").write_text(listed, encoding="utf-8")
        (self.checkout / "scripts").symlink_to(ROOT / "scripts")
        self.bin = tmp_path / "bin"
        self.bin.mkdir()
        fake = self.bin / "ssh"
        fake.write_text('#!/bin/sh\nprintf "%s\\t" "$@" >> "$SSH_CALLS"\necho >> "$SSH_CALLS"\n', encoding="utf-8")
        fake.chmod(0o755)

    def do(self, step: dict, private: str = "", **env: str) -> subprocess.CompletedProcess:
        boards = {"main_pi": "robbox-main", "vision_pi": "robbox-vision", "sound_pi": "robbox-sound"}
        full_env = {f"{board}_ip": name for board, name in boards.items()}
        full_env.update({f"{board}_addr": "192.168.2.121" for board in boards})
        full_env.update({f"{board}_ssh_port": "2220" for board in boards})
        full_env.update(
            PATH=f"{self.bin}{os.pathsep}{os.environ['PATH']}",
            HOME=str(self.checkout),
            RUNNER_TEMP=str(self.temp),
            GITHUB_ENV=str(self.env_file),
            SSH_CALLS=str(self.calls_file),
            RUNTIME_USER="ros2",
            ssh_target_opts="-F /tmp/config ",
            CAPTURE_VISION="false",
            CAPTURE_SOUND="false",
        )
        full_env[SECRET] = private
        full_env.update(env)
        return subprocess.run(
            ["bash", "-e", "-c", step["run"]],
            cwd=self.checkout,
            stdin=subprocess.DEVNULL,
            env=full_env,
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=60,
        )

    def ssh_calls(self) -> list[list[str]]:
        if not self.calls_file.exists():
            return []
        return [line.rstrip("\t").split("\t") for line in self.calls_file.read_text(encoding="utf-8").splitlines()]


def _new_key(directory: Path, name: str) -> tuple[str, str]:
    """Свежая пара: закрытая часть и строка открытой с подписью ``name``."""
    directory.mkdir(exist_ok=True)
    subprocess.run(
        ["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-C", name, "-f", str(directory / name)],
        stdin=subprocess.DEVNULL,
        timeout=30,
        check=True,
    )
    return (directory / name).read_text(encoding="utf-8"), (directory / f"{name}.pub").read_text(encoding="utf-8")


@needs_ssh_keygen
def test_audit_logs_in_by_the_deploy_key_and_removes_it_in_the_last_step(tmp_path):
    private, public = _new_key(tmp_path / "keys", "deploy-runner")
    runner = _Runner(tmp_path, public)

    result = runner.do(_step("Check Pi SSH access"), private, CAPTURE_SOUND="true")

    assert result.returncode == 0, result.stdout + result.stderr
    (key,) = runner.temp.iterdir()
    assert runner.env_file.read_text(encoding="utf-8").splitlines() == [f"audit_ssh_key={key}"]
    printed = result.stdout + result.stderr
    assert [line for line in private.splitlines() if line in printed] == [], "закрытая часть ключа в журнале"

    calls = runner.ssh_calls()
    assert [call[-2:] for call in calls] == [["ros2@robbox-main", "hostname"], ["ros2@robbox-sound", "hostname"]]
    for call in calls:
        assert call[:6] == ["-F", "/tmp/config", "-i", str(key), "-o", "IdentitiesOnly=yes"]
        assert "BatchMode=yes" in call, "плата не приняла ключ — отказ сразу, пароль ssh не спрашивает"
        assert "IPQoS=none" in call, "ssh не метит пакеты классом обслуживания (#5535)"

    last = _steps()[-1]
    assert last["if"] == "always()", "ключ стирается и после отказа"
    assert runner.do(last).returncode == 0
    assert list(runner.temp.iterdir()) == []


@needs_ssh_keygen
def test_audit_stops_before_the_first_login_when_boards_do_not_know_the_key(tmp_path):
    private, _ = _new_key(tmp_path / "keys", "deploy-runner")
    runner = _Runner(tmp_path, _new_key(tmp_path / "keys", "other")[1])

    result = runner.do(_step("Check Pi SSH access"), private)

    assert result.returncode != 0
    assert "::error title=Deploy key (#5400)::" in result.stdout
    assert runner.ssh_calls() == []
    assert list(runner.temp.iterdir()) == []


def test_audit_has_no_password_to_fall_back_to():
    assert not re.search(r"(?i)sshpass|ssh_pass", WORKFLOW.read_text(encoding="utf-8"))


def test_capture_passes_the_names_and_the_ssh_config_to_the_tool():
    run = _step("Capture Pi ROS2 runtime graphs")["run"]
    assert 'capture "$main_pi_ip" "$MAIN_CONTAINER" architecture/runtime-main.json' in run
    assert 'capture "$vision_pi_ip" "$VISION_CONTAINER"' in run and 'capture "$sound_pi_ip" "$SOUND_CONTAINER"' in run
    assert 'if [ -n "$audit_ssh_config" ]; then' in run
    assert 'args+=(--ssh-config "$audit_ssh_config")' in run
    assert '--ssh-key "$audit_ssh_key"' in run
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
