# -*- coding: utf-8 -*-
"""#5400: голосовой e2e входит на katana и на Sound Pi ключом выкатки, а не паролем.

Раннер входит на katana, а харнесс уже с неё — на Sound Pi: ключ нужен на обоих шагах. На диск katana он не ложится —
его держит ssh-агент, который живёт ровно до конца харнесса. Ключи TTS идут туда же через stdin: в командной строке их
видел бы любой процесс katana. Шаг ключа и запуск харнесса здесь исполняет bash, с настоящими ``ssh-keygen`` и
``ssh-agent``; вместо ``ssh`` — заглушка, которая выполняет удалённую команду на месте.

Run:
    python -m pytest tests/unit/e2e_scripts/test_issue_5400_e2e_ssh_key.py -v -o addopts=""
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import tempfile
import time
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
WORKFLOW = (REPO_ROOT / ".github" / "workflows" / "L-E2E Voice Test.yml").read_text(encoding="utf-8")
HARNESS = (REPO_ROOT / "scripts" / "ci" / "e2e" / "e2e_voice_test.sh").read_text(encoding="utf-8")

# В CI эти программы обязаны быть: пропуск там означал бы, что вход по ключу никто не проверяет.
MISSING = [name for name in ("bash", "ssh-keygen", "ssh-agent", "ssh-add") if shutil.which(name) is None]
needs_ssh = pytest.mark.skipif(
    os.name != "posix" or (bool(MISSING) and "GITHUB_ACTIONS" not in os.environ), reason="нужны POSIX и программы ssh"
)


def _step(name: str) -> str:
    """Тело ``run:`` шага workflow ``name`` — как его исполнит раннер."""
    start = WORKFLOW.index(f"      - name: {name}\n")
    run_at = WORKFLOW.index("        run: |\n", start) + len("        run: |\n")
    lines = []
    for line in WORKFLOW[run_at:].splitlines():
        if line.strip() and not line.startswith(" " * 10):
            break
        lines.append(line[10:])
    return "\n".join(lines) + "\n"


def _launch() -> str:
    """Команда, которой раннер запускает харнесс на katana."""
    step = _step("E2E voice test (atomic harness)")
    end = '| tee /tmp/e2e_atomic_out_${RID}.log"'
    return step[step.index("{ printf"): step.index(end) + len(end)]


def _new_key(file: Path) -> str:
    subprocess.run(["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-C", "deploy-runner", "-f", str(file)],
                   stdin=subprocess.DEVNULL, timeout=30, check=True)
    return file.with_name(file.name + ".pub").read_text(encoding="utf-8").strip()


@pytest.fixture
def agent_home():
    """Домашний каталог с коротким путём: сокет ssh-агента лежит в нём, а путь сокета - не длиннее 107 знаков."""
    with tempfile.TemporaryDirectory(prefix="e2e") as folder:
        yield folder


def test_no_password_is_left():
    for name, text in (("workflow", WORKFLOW), ("harness", HARNESS)):
        assert re.findall(r"(?i)sshpass|ssh_pass", text) == [], f"{name}: вход по паролю вернулся"


def test_every_command_to_the_machines_uses_the_key():
    """Команда без ``$E2E_SSH`` пошла бы без ключа и поверила бы любой машине за этим адресом."""
    commands = [line.strip() for line in WORKFLOW.splitlines()
                if re.match(r"\s*(if |\w+=\"\$\(|{ .* } \| )?(ssh|scp|rsync) ", line)]
    assert len(commands) > 20
    assert [line for line in commands if "$E2E_SSH" not in line] == []


def test_the_keys_are_removed_by_the_last_step():
    last = WORKFLOW[WORKFLOW.rindex("      - name: "):]
    assert "if: ${{ always() }}" in last
    for name in ("robbox_deploy_key", "robbox_known_hosts", "yandex_key.txt", "minimax_key.txt"):
        assert name in last


@needs_ssh
def test_key_step_checks_both_machines_against_the_checkout(tmp_path):
    """Ключ и known_hosts лежат в RUNNER_TEMP, опции ssh уходят следующим шагам."""
    checkout = tmp_path / "checkout"
    for name in ("scripts/deploy/deploy_key.sh", "scripts/ci/board_known_hosts.sh", "host/common/ssh/board_host_keys"):
        (checkout / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(REPO_ROOT / name, checkout / name)
    public = _new_key(tmp_path / "runner_key")
    (checkout / "host/common/ssh/authorized_keys").write_text(public + "\n", encoding="utf-8")
    runner_temp = tmp_path / "runner_temp"
    runner_temp.mkdir()
    github_env = tmp_path / "github_env"
    environment = {
        "PATH": os.environ["PATH"], "HOME": str(tmp_path), "RUNNER_TEMP": str(runner_temp),
        "GITHUB_ENV": str(github_env), "E2E_HOST": "katana.lan", "E2E_ROBOT_HOST": "192.168.2.121",
        "E2E_ROBOT_SSH_PORT": "2222", "ROBBOX_DEPLOY_SSH_KEY": (tmp_path / "runner_key").read_text(encoding="utf-8"),
    }

    result = subprocess.run(["bash", "-e", "-c", _step("SSH key (#5400)")], cwd=checkout, env=environment,
                            capture_output=True, text=True, timeout=60)

    assert result.returncode == 0, result.stdout + result.stderr
    assert "PRIVATE KEY" not in result.stdout + result.stderr
    key = runner_temp / "robbox_deploy_key"
    assert key.stat().st_mode & 0o077 == 0, "ключ открыт другим"
    known = (runner_temp / "robbox_known_hosts").read_text(encoding="utf-8").splitlines()
    assert [line.split()[0] for line in known] == ["[192.168.2.121]:2222", "katana.lan"]
    said = dict(line.split("=", 1) for line in github_env.read_text(encoding="utf-8").splitlines())
    assert said["E2E_SSH_KEY"] == str(key)
    for option in (f"-i {key}", "BatchMode=yes", "StrictHostKeyChecking=yes",
                   f"UserKnownHostsFile={runner_temp / 'robbox_known_hosts'}"):
        assert option in said["E2E_SSH"]


@needs_ssh
@pytest.mark.parametrize(("yandex", "minimax"), [("ya-secret", "mm-secret"), ("", "")], ids=["tts-keys", "no-tts-keys"])
@pytest.mark.parametrize("key_is_good", [True, False], ids=["key", "broken-key"])
def test_the_harness_gets_the_keys_by_stdin(tmp_path, agent_home, key_is_good, yandex, minimax):
    """Харнесс видит ключ ssh в агенте, и в уборке тоже; после прогона агента нет. Ключей TTS может не быть вовсе."""
    key = tmp_path / "robbox_deploy_key"
    public = _new_key(key)
    if not key_is_good:
        key.write_text("не ключ\n", encoding="utf-8")
    binaries = tmp_path / "bin"
    binaries.mkdir()
    # Удалённая машина: sshd отдаёт команду оболочке, а stdin — ей же. Командную строку видят все.
    (binaries / "ssh").write_text(f'#!/bin/bash\necho "$@" > {tmp_path}/argv\nexec bash -c "${{@: -1}}"\n', encoding="utf-8")
    harness = tmp_path / "harness.sh"
    harness.write_text(
        "#!/bin/bash\n"
        f"trap 'ssh-add -L > {tmp_path}/in_cleanup' EXIT\n"
        f"ssh-add -L > {tmp_path}/in_harness\n"
        f'echo "$SSH_AGENT_PID" > {tmp_path}/agent_pid\n'
        'echo "robot $ROBOT_HOST:$ROBOT_SSH_PORT run $GITHUB_RUN_ID args $*"\n'
        'echo "tts $YANDEX_API_KEY|$MINIMAX_API_KEY"\n', encoding="utf-8")
    for script in (binaries / "ssh", harness):
        script.chmod(0o755)
    environment = {
        "PATH": f"{binaries}:{os.environ['PATH']}", "HOME": agent_home, "TMPDIR": agent_home,
        "E2E_SSH": "-i key", "E2E_SSH_KEY": str(key), "E2E_HOST": "katana.lan", "E2E_ROBOT_HOST": "192.168.2.121",
        "E2E_ROBOT_SSH_PORT": "2222", "RID": "77", "YKEY": yandex, "MMKEY": minimax, "SERIES_CLEAN": "",
        "CMD": f"{harness} --text 'Робот, привет'",
    }
    launch = _launch().replace("/tmp/e2e_atomic_out_${RID}.log", str(tmp_path / "out.log"))

    result = subprocess.run(["bash", "-e", "-c", launch], env=environment, capture_output=True, text=True, timeout=60)

    assert "secret" not in (tmp_path / "argv").read_text(encoding="utf-8"), "ключ TTS виден в списке процессов"
    if not key_is_good:
        assert result.returncode != 0
        assert not (tmp_path / "in_harness").exists(), "без ключа харнесс робота не увидит — начинать нечего"
        return
    assert result.returncode == 0, result.stderr
    assert (tmp_path / "out.log").read_text(encoding="utf-8") == (
        f"robot 192.168.2.121:2222 run 77 args --text Робот, привет\ntts {yandex}|{minimax}\n")
    for moment in ("in_harness", "in_cleanup"):
        assert (tmp_path / moment).read_text(encoding="utf-8").strip() == public
    agent = Path("/proc") / (tmp_path / "agent_pid").read_text(encoding="utf-8").strip()
    # ``ssh-agent -k`` шлёт SIGTERM и конца не ждёт: на занятом раннере агент умирает чуть позже самой команды.
    deadline = time.monotonic() + 5.0
    while agent.exists() and time.monotonic() < deadline:
        time.sleep(0.02)
    assert not agent.exists(), "агент с ключом остался после прогона"
