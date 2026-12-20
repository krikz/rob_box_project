"""Шаги L: Deploy and Verify для смены дистрибутива ROS (#6302).

Выкатка с ветки другого дистрибутива переводит платы. Два шага делают это одним действием для трёх плат:

* «Distro switch check» — до первого изменения на роботе: дистрибутив меняется, а ``restart_scope`` не ``all`` —
  выкатка останавливается;
* «Distro switch: stop all stacks before the first start» — после Pull на всех платах и до первого старта снимает
  три стека, Main первой.

Шаги исполняются через bash как написаны в workflow, со скриптом ``scripts/deploy/distro_switch.sh`` из репозитория.
``sshpass`` и ``docker`` на «плате» подставные. Дистрибутив чекаута берётся из ``docker/<плата>/.env`` этого же
репозитория, поэтому тест верен и в ветке другого дистрибутива.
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
WORKFLOW = REPO_ROOT / ".github" / "workflows" / "L-Deploy and Verify.yml"
CHECK = "[All Pi] Distro switch check (#6302)"
STOP = "[All Pi] Distro switch: stop all stacks before the first start (#6302)"
BOARDS = {"main": "10.1.1.10", "sound": "10.1.1.12", "vision": "10.1.1.11"}
needs_bash = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

# sshpass -p open ssh <настройки> ros2@<плата> '<команда>': команда исполняется здесь же, «плата» — каталог.
FAKE_SSHPASS = r"""#!/usr/bin/env bash
address="${@: -2:1}"
board="$FAKE_ROOT/${address#ros2@}"
echo "ssh $address" >> "$FAKE_LOG"
HOME="$board/home" FAKE_BOARD="$board" exec bash -c "${@: -1}"
"""
FAKE_DOCKER = r"""#!/usr/bin/env bash
echo "docker[${FAKE_BOARD##*/}] $*" >> "$FAKE_LOG"
case "$1 $2" in
    "ps -q" | "ps -aq") cat "$FAKE_BOARD/ids" 2>/dev/null ;;
    "inspect -f") cat "$FAKE_BOARD/env" 2>/dev/null ;;
    "compose down") : > "$FAKE_BOARD/ids" ;;
esac
exit 0
"""
FAKE_STOP_REPORT = r"""#!/usr/bin/env bash
echo "stop_report[${FAKE_BOARD##*/}] $*" >> "$FAKE_LOG"
while [ "$#" -gt 0 ] && [ "$1" != run ]; do shift; done
shift
"$@"
"""
FAKE_DATA_SNAPSHOT = r"""#!/usr/bin/env bash
case "$1" in
    dirs) echo data ;;
    take) echo "data_snapshot[${FAKE_BOARD##*/}] take $2 $3 sudo=$SUDO_PASSWORD" >> "$FAKE_LOG" ;;
esac
"""


def _steps() -> list[dict]:
    return yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))["jobs"]["deploy-and-verify"]["steps"]


def _index(name: str) -> int:
    found = [index for index, step in enumerate(_steps()) if step.get("name") == name]
    assert len(found) == 1, f"шагов «{name}»: {len(found)}"
    return found[0]


def _checkout_distro() -> str:
    text = (REPO_ROOT / "docker" / "main" / ".env").read_text(encoding="utf-8")
    found = re.findall(r"(?m)^ROS_DISTRO=(\S+)$", text)
    assert found, "в docker/main/.env нет ROS_DISTRO"
    return found[-1]


def _other_distro() -> str:
    return "humble" if _checkout_distro() != "humble" else "lyrical"


# --- место шагов в выкатке


def test_check_runs_before_the_robot_is_touched() -> None:
    """Отказ обязан прийти, пока чекаут плат прежний: после Update Code контейнеры работают поверх чужих файлов."""
    names = [step.get("name", "") for step in _steps()]
    first_change = min(
        index for index, name in enumerate(names) if "Fetch the run commit" in name or name.endswith("Update Code")
    )
    assert _index(CHECK) < first_change
    assert _index(CHECK) > _index("Setup SSH and Environment"), "шагу нужны SSH_OPTS и адреса плат"


def test_stop_runs_after_every_pull_and_before_the_first_start() -> None:
    names = [step.get("name", "") for step in _steps()]
    pulls = [index for index, name in enumerate(names) if name.endswith("Pull Docker Images")]
    starts = [index for index, name in enumerate(names) if name.endswith("Start Containers")]
    stops = [index for index, name in enumerate(names) if name.endswith("Stop Containers")]
    assert len(pulls) == 3 and len(starts) == 3 and len(stops) == 3
    assert max(pulls) < _index(STOP) < min(starts + stops)


def test_stop_runs_only_when_the_check_found_a_switch() -> None:
    condition = _steps()[_index(STOP)]["if"]
    assert "steps.distro_switch.outputs.switching == 'true'" in condition
    assert "!inputs.dry_run" in condition
    assert _steps()[_index(CHECK)]["id"] == "distro_switch"
    assert _steps()[_index(CHECK)]["if"] == "!inputs.dry_run"


def test_scope_reaches_the_check_through_the_environment() -> None:
    step = _steps()[_index(CHECK)]
    assert step["env"]["RESTART_SCOPE"] == "${{ inputs.restart_scope }}"
    assert "inputs.restart_scope" not in step["run"], "ключ — через окружение шага, не подстановкой в текст"


# --- исполнение шагов


def _robot(tmp_path: Path, running: str) -> dict[str, str]:
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    for name, body in (("sshpass", FAKE_SSHPASS), ("docker", FAKE_DOCKER)):
        (bin_dir / name).write_text(body, encoding="utf-8", newline="\n")
        (bin_dir / name).chmod(0o755)
    for role, address in BOARDS.items():
        board = tmp_path / "boards" / address
        deploy = board / "home" / "rob_box_project" / "scripts" / "deploy"
        deploy.mkdir(parents=True)
        (deploy / "stop_report.sh").write_text(FAKE_STOP_REPORT, encoding="utf-8", newline="\n")
        (deploy / "data_snapshot.sh").write_text(FAKE_DATA_SNAPSHOT, encoding="utf-8", newline="\n")
        (board / "home" / "rob_box_project" / "docker" / role).mkdir(parents=True)
        (board / "ids").write_text(f"{role}01\n{role}02\n", encoding="utf-8", newline="\n")
        (board / "env").write_text(f"ROS_DISTRO={running}\nPATH=/usr/bin\n\nPATH=/usr/bin\n", encoding="utf-8")
    return {
        **os.environ,
        "PATH": f"{bin_dir}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
        "SSH_OPTS": "-o StrictHostKeyChecking=no -o ConnectTimeout=10",
        "FAKE_ROOT": str(tmp_path / "boards"),
        "FAKE_LOG": str(tmp_path / "calls.log"),
        "GITHUB_OUTPUT": str(tmp_path / "github_output"),
    }


def _run(tmp_path: Path, step_name: str, env: dict[str, str], **extra: str) -> tuple[int, list[str], str]:
    body = _steps()[_index(step_name)]["run"]
    for role, address in BOARDS.items():
        body = body.replace("${{ env.%s_pi_ip }}" % role, address)
    assert "${{" not in body, body
    done = subprocess.run(
        ["bash", "-e", "-o", "pipefail", "-c", body],
        env={**env, **extra},
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=120,
    )
    log = Path(env["FAKE_LOG"])
    calls = log.read_text(encoding="utf-8").splitlines() if log.exists() else []
    return done.returncode, calls, done.stdout + done.stderr


def _outputs(env: dict[str, str]) -> dict[str, str]:
    path = Path(env["GITHUB_OUTPUT"])
    return dict(line.split("=", 1) for line in path.read_text(encoding="utf-8").splitlines()) if path.exists() else {}


@needs_bash
@pytest.mark.parametrize("scope", ["changed", "all"])
def test_ordinary_deploy_passes_the_check_and_reports_no_switch(tmp_path, scope):
    env = _robot(tmp_path, running=_checkout_distro())

    rc, calls, output = _run(tmp_path, CHECK, env, RESTART_SCOPE=scope)

    assert rc == 0, output
    assert _outputs(env)["switching"] == "false"
    assert [call for call in calls if call.startswith("ssh ")] == [
        f"ssh ros2@{BOARDS[role]}" for role in ("main", "sound", "vision")
    ]
    assert not [call for call in calls if "compose down" in call], "шаг проверки ничего не останавливает"


@needs_bash
def test_switch_with_the_default_scope_fails_the_check(tmp_path):
    env = _robot(tmp_path, running=_other_distro())

    rc, calls, output = _run(tmp_path, CHECK, env, RESTART_SCOPE="changed")

    assert rc == 1, output
    assert "::error title=Смена дистрибутива ROS (#6302)::" in output
    assert f"{_other_distro()} → {_checkout_distro()}" in output
    assert not [call for call in calls if "compose down" in call]


@needs_bash
def test_switch_with_all_scope_passes_and_tells_the_stop_step(tmp_path):
    env = _robot(tmp_path, running=_other_distro())

    rc, _calls, output = _run(tmp_path, CHECK, env, RESTART_SCOPE="all")

    assert rc == 0, output
    assert _outputs(env) == {"switching": "true", "from": _other_distro(), "to": _checkout_distro()}


@needs_bash
def test_stop_step_takes_three_stacks_down_main_first(tmp_path):
    env = _robot(tmp_path, running=_other_distro())

    rc, calls, output = _run(tmp_path, STOP, env, SWITCH_FROM="humble", SWITCH_TO="lyrical", GITHUB_RUN_ID="1")

    assert rc == 0, output
    downs = [call for call in calls if call.startswith("stop_report[")]
    assert downs == [
        f"stop_report[{BOARDS[role]}] --label {label} run docker compose down --remove-orphans --timeout 20"
        for role, label in (("main", "Main Pi"), ("sound", "Sound Pi"), ("vision", "Vision Pi"))
    ]
    for address in BOARDS.values():
        assert (tmp_path / "boards" / address / "ids").read_text(encoding="utf-8") == ""


def test_stop_step_names_the_snapshot_after_the_direction_and_the_run() -> None:
    step = _steps()[_index(STOP)]
    assert step["env"] == {
        "SWITCH_FROM": "${{ steps.distro_switch.outputs.from }}",
        "SWITCH_TO": "${{ steps.distro_switch.outputs.to }}",
    }
    assert '--snapshot "switch-${SWITCH_FROM}-to-${SWITCH_TO}-${GITHUB_RUN_ID}"' in step["run"]


@needs_bash
def test_stop_step_takes_a_data_snapshot_on_every_board(tmp_path):
    env = _robot(tmp_path, running=_other_distro())

    rc, calls, output = _run(
        tmp_path, STOP, env, SWITCH_FROM=_other_distro(), SWITCH_TO=_checkout_distro(), GITHUB_RUN_ID="50562635287"
    )

    assert rc == 0, output
    name = f"switch-{_other_distro()}-to-{_checkout_distro()}-50562635287"
    assert [call for call in calls if call.startswith("data_snapshot[")] == [
        f"data_snapshot[{BOARDS[role]}] take {name} {role} sudo=open" for role in ("main", "sound", "vision")
    ]
