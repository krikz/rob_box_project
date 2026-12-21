"""Шаг выкатки «[katana] Site console follows the checkout (#6302)».

Консоль площадки (контейнер ``rob-box-quest-site`` на сборочной машине) выкатка не поднимает. Шаг считает сеансы консоли
(раннер в сети хоста) и зовёт ``site_console_follow.py follow`` с коммитом запуска: тот ставит консоль на образ этого
коммита, если это безопасно. Каталог площадки раннеру смонтирован тем же путём (#6689); не виден — предупреждение
«консоль — руками». Итог выкатки шаг не красит.

Шаг исполняется через bash как написан в workflow; счёт сеансов и скрипт консоли — подставные. Поведение самого
скрипта — ``scripts/deploy/tests/test_site_console_follow.py``.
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
STEP = "[katana] Site console follows the checkout (#6302)"
GATEWAY_STEP = "[Main Pi] Site gateway follows the checkout (#6207)"
COMMIT = "f08d282b4a0ff11af294b87920462ae25626af02"
needs_bash = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

FAKE_GATEWAY_FOLLOW = r"""#!/usr/bin/env bash
echo "site_gateway_follow.sh $*" >> "$FAKE_LOG"
printf '%s\n' "${FAKE_SESSIONS-0}"
exit "${FAKE_SESSIONS_RC:-0}"
"""
FAKE_CONSOLE_FOLLOW = r"""import os
import sys

with open(os.environ["FAKE_LOG"], "a", encoding="utf-8") as log:
    log.write("site_console_follow.py " + " ".join(sys.argv[1:]) + " SITE_HOME=" + os.environ.get("SITE_HOME", "") + "\n")
sys.exit(int(os.environ.get("FAKE_CONSOLE_RC", "0")))
"""


def _steps() -> list[dict]:
    workflow = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    return workflow["jobs"]["deploy-and-verify"]["steps"]


def _step() -> dict:
    found = [step for step in _steps() if step.get("name") == STEP]
    assert len(found) == 1, f"шагов «{STEP}»: {len(found)}"
    return found[0]


def test_step_runs_right_after_the_gateway_and_not_in_dry_run() -> None:
    names = [step.get("name") for step in _steps()]
    assert names[names.index(STEP) - 1] == GATEWAY_STEP, "консоль — сразу после шлюза площадки"
    assert _step()["if"] == "!inputs.dry_run"
    assert "continue-on-error" not in _step(), "сбой шаг гасит сам и пишет предупреждение"
    assert _step()["env"]["SITE_HOME"] == "/home/ros2/rob_box_site", "тот же путь, что на машине: тома compose"


def _run(tmp_path: Path, *, site: bool = True, **extra: str) -> tuple[int, list[str], str]:
    runner = tmp_path / "runner"
    scripts = runner / "scripts" / "deploy"
    scripts.mkdir(parents=True)
    (scripts / "site_gateway_follow.sh").write_text(FAKE_GATEWAY_FOLLOW, encoding="utf-8")
    (scripts / "site_console_follow.py").write_text(FAKE_CONSOLE_FOLLOW, encoding="utf-8")
    site_home = tmp_path / "rob_box_site"
    if site:
        (site_home / "repo" / ".git").mkdir(parents=True)
        (site_home / "site.env").write_text("QUEST_TAG=dev-1ccaffc-amd64\n", encoding="utf-8")
    env = {
        "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
        "HOME": str(tmp_path),
        "FAKE_LOG": str(tmp_path / "calls.log"),
        "GITHUB_SHA": COMMIT,
        **extra,
    }
    body = _step()["run"]
    assert "${{" not in body, "входы идут в шаг через окружение, а не подстановкой в текст оболочки"
    env["SITE_HOME"] = str(site_home)
    done = subprocess.run(
        ["bash", "-e", "-o", "pipefail", "-c", body],
        env=env,
        cwd=runner,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60,
    )
    log = Path(env["FAKE_LOG"])
    calls = log.read_text(encoding="utf-8").splitlines() if log.exists() else []
    return done.returncode, calls, done.stdout + done.stderr


@needs_bash
def test_sessions_are_counted_and_the_commit_of_the_run_is_passed(tmp_path):
    rc, calls, output = _run(tmp_path, FAKE_SESSIONS="0")
    assert rc == 0, output
    assert calls == [
        "site_gateway_follow.sh sessions",
        f"site_console_follow.py follow --commit {COMMIT} --headset-sessions 0 SITE_HOME={tmp_path / 'rob_box_site'}",
    ]
    assert "сеансов в консоли площадки (порты 443 и 8443 сборочной машины): 0" in output
    assert "::warning" not in output


@needs_bash
@pytest.mark.parametrize(
    ("printed", "rc"),
    [("2", "0"), ("unknown", "0"), ("", "0"), ("1; reboot", "0"), ("3", "1")],
)
def test_session_count_is_passed_as_is_or_as_unknown(tmp_path, printed, rc):
    status, calls, output = _run(tmp_path, FAKE_SESSIONS=printed, FAKE_SESSIONS_RC=rc)
    assert status == 0, output
    expected = printed if printed.isdigit() and rc == "0" else "unknown"
    assert f"--headset-sessions {expected} " in calls[-1]
    assert not [call for call in calls if "reboot" in call]


@needs_bash
def test_site_directory_not_visible_to_the_runner_is_a_warning_and_nothing_runs(tmp_path):
    """До монтирования каталога площадки в раннеры (#6689) шаг только напоминает поставить консоль руками."""
    rc, calls, output = _run(tmp_path, site=False, FAKE_SESSIONS="0")
    assert rc == 0, output
    assert calls == []
    assert "::warning title=Консоль площадки (#6302)::каталог площадки" in output
    assert f"--commit {COMMIT}" in output and "руками" in output


@needs_bash
def test_failed_script_is_a_warning_not_a_red_deploy(tmp_path):
    rc, calls, output = _run(tmp_path, FAKE_SESSIONS="0", FAKE_CONSOLE_RC="1")
    assert rc == 0, output
    assert calls[-1].startswith("site_console_follow.py follow")
    assert "::warning title=Консоль площадки (#6302)::шаг не выполнен" in output
