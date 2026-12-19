"""Шаг выкатки «[Main Pi] Site gateway follows the checkout (#6207)».

Шлюз площадки (zenoh-site-gateway) — отдельный проект compose на Main Pi; выкатка его не поднимает. Шаг считает сеансы
консоли площадки на сборочной машине (раннер в сети хоста) и зовёт на Main Pi ``site_gateway_follow.sh follow``: тот
пересоздаёт шлюз, если его конфиг в чекауте другой и сеансов нет. Итог выкатки шаг не красит.

Шаг исполняется через bash как написан в workflow; ``sshpass`` и скрипты — подставные. Поведение самого скрипта —
``scripts/deploy/tests/test_site_gateway_follow.py``.
"""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
WORKFLOW = REPO_ROOT / ".github" / "workflows" / "L-Deploy and Verify.yml"
STEP = "[Main Pi] Site gateway follows the checkout (#6207)"
needs_bash = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

# sshpass -p open ssh <настройки> ros2@плата '<команда>': команда исполняется здесь же.
FAKE_SSHPASS = r"""#!/usr/bin/env bash
echo "ssh-target ${@: -2:1}" >> "$FAKE_LOG"
[ "${FAKE_SSH_RC:-0}" = 0 ] || exit "$FAKE_SSH_RC"
exec bash -c "${@: -1}"
"""
# Один и тот же подставной скрипт — в чекауте раннера и на «плате»: sessions печатает $FAKE_SESSIONS.
FAKE_FOLLOW = r"""#!/usr/bin/env bash
echo "site_gateway_follow.sh $*" >> "$FAKE_LOG"
if [ "$1" = sessions ]; then
    printf '%s\n' "${FAKE_SESSIONS-0}"
    exit "${FAKE_SESSIONS_RC:-0}"
fi
exit "${FAKE_FOLLOW_RC:-0}"
"""


def _steps() -> list[dict]:
    workflow = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    return workflow["jobs"]["deploy-and-verify"]["steps"]


def _step() -> dict:
    found = [step for step in _steps() if step.get("name") == STEP]
    assert len(found) == 1, f"шагов «{STEP}»: {len(found)}"
    return found[0]


def test_step_runs_right_after_the_main_start_and_not_in_dry_run() -> None:
    names = [step.get("name") for step in _steps()]
    index = names.index(STEP)
    assert names[index - 1] == "[Main Pi] Start Containers", "шлюз — после старта стека Main"
    assert _step()["if"] == "!inputs.dry_run"
    assert "continue-on-error" not in _step(), "сбой шаг гасит сам и пишет предупреждение"


def _run(tmp_path: Path, **extra: str) -> tuple[int, list[str], str]:
    for root in (tmp_path / "runner", tmp_path / "home" / "rob_box_project"):
        scripts = root / "scripts" / "deploy"
        scripts.mkdir(parents=True)
        (scripts / "site_gateway_follow.sh").write_text(FAKE_FOLLOW, encoding="utf-8")
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    (bin_dir / "sshpass").write_text(FAKE_SSHPASS, encoding="utf-8")
    (bin_dir / "sshpass").chmod(0o755)
    env = {
        "PATH": f"{bin_dir}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
        "HOME": str(tmp_path / "home"),
        "FAKE_LOG": str(tmp_path / "calls.log"),
        "SSH_OPTS": "-o BatchMode=yes",
        **extra,
    }
    body = _step()["run"].replace("${{ env.main_pi_ip }}", "main-pi")
    assert "${{" not in body, body
    done = subprocess.run(
        ["bash", "-e", "-o", "pipefail", "-c", body],
        env=env,
        cwd=tmp_path / "runner",
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60,
    )
    log = Path(env["FAKE_LOG"])
    calls = log.read_text(encoding="utf-8").splitlines() if log.exists() else []
    return done.returncode, calls, done.stdout + done.stderr


@needs_bash
def test_sessions_are_counted_on_the_runner_and_passed_to_main(tmp_path):
    rc, calls, output = _run(tmp_path, FAKE_SESSIONS="2")
    assert rc == 0, output
    assert calls == [
        "site_gateway_follow.sh sessions",
        "ssh-target ros2@main-pi",
        "site_gateway_follow.sh follow --headset-sessions 2",
    ]
    assert "сеансов в консоли площадки (порты 443 и 8443 сборочной машины): 2" in output


@needs_bash
@pytest.mark.parametrize(
    ("printed", "rc"),
    [("unknown", "0"), ("", "0"), ("1; reboot", "0"), ("3", "1")],
)
def test_odd_session_count_is_passed_as_unknown(tmp_path, printed, rc):
    status, calls, output = _run(tmp_path, FAKE_SESSIONS=printed, FAKE_SESSIONS_RC=rc)
    assert status == 0, output
    assert calls[-1] == "site_gateway_follow.sh follow --headset-sessions unknown"
    assert not [call for call in calls if "reboot" in call]


@needs_bash
@pytest.mark.parametrize("extra", [{"FAKE_SSH_RC": "255"}, {"FAKE_FOLLOW_RC": "1"}])
def test_failure_on_main_is_a_warning_not_a_red_deploy(tmp_path, extra):
    rc, _, output = _run(tmp_path, FAKE_SESSIONS="0", **extra)
    assert rc == 0, output
    assert "::warning title=Шлюз площадки (#6207)::шаг на Main Pi не выполнен" in output
