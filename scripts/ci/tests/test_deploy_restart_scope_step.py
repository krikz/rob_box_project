"""Ключ ``restart_scope`` в L: Deploy and Verify: пересоздать только изменившиеся контейнеры или весь стек.

17.12.2026 выкатка снимала и поднимала все 36 контейнеров трёх плат, даже когда менялись 2 образа из 15. С ключом
``changed`` шаг остановки стек не снимает, а шаг старта зовёт на плате ``scripts/deploy/up_changed.sh``. Не прошёл
он — шаг снимает стек (с отчётом об остановке) и поднимает его целиком, как раньше. Ключ ``all`` — прежний порядок
без изменений. Умолчание — ``changed`` (с 17.12.2026, после выкаток №46–№50).

Шаги исполняются через bash как написаны в workflow; ``sshpass``, ``docker`` и скрипты платы — подставные.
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
BOARDS = {"Vision Pi": "vision", "Sound Pi": "sound", "Main Pi": "main"}
needs_bash = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

# sshpass -p open ssh <настройки> ros2@плата '<команда>': команда исполняется здесь же.
FAKE_SSHPASS = r"""#!/usr/bin/env bash
exec bash -c "${@: -1}"
"""
FAKE_DOCKER = r"""#!/usr/bin/env bash
echo "docker $*" >> "$FAKE_LOG"
exit 0
"""
FAKE_SCRIPT = r"""#!/usr/bin/env bash
echo "{name} $*" >> "$FAKE_LOG"
exit "${{{rc_var}:-0}}"
"""


def _workflow() -> dict:
    return yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))


def _step(name: str) -> dict:
    found = [step for step in _workflow()["jobs"]["deploy-and-verify"]["steps"] if step.get("name") == name]
    assert len(found) == 1, f"шагов «{name}»: {len(found)}"
    return found[0]


def test_key_defaults_to_changed_and_the_full_restart_stays_available() -> None:
    key = _workflow()[True]["workflow_dispatch"]["inputs"]["restart_scope"]
    assert key["type"] == "choice"
    assert key["options"] == ["all", "changed"], "полный перезапуск остаётся ключом all"
    assert key["default"] == "changed", "без ключа выкатка пересоздаёт только изменившиеся контейнеры"


@pytest.mark.parametrize("board", sorted(BOARDS))
def test_stop_and_start_read_the_key_from_the_environment(board: str) -> None:
    for step in ("Stop Containers", "Start Containers"):
        found = _step(f"[{board}] {step}")
        assert found["env"]["RESTART_SCOPE"] == "${{ inputs.restart_scope }}"
        assert "inputs.restart_scope" not in found["run"], "ключ — через окружение шага, не подстановкой в текст"


def _board(tmp_path: Path, role: str) -> dict[str, str]:
    home = tmp_path / "home"
    project = home / "rob_box_project"
    (project / "docker" / role).mkdir(parents=True)
    scripts = project / "scripts" / "deploy"
    scripts.mkdir(parents=True)
    for name, rc_var in (("up_changed.sh", "FAKE_UP_CHANGED_RC"), ("stop_report.sh", "FAKE_STOP_RC"), ("deployed_env.sh", "FAKE_RECORD_RC")):
        (scripts / name).write_text(FAKE_SCRIPT.format(name=name, rc_var=rc_var), encoding="utf-8")
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    for name, body in (("sshpass", FAKE_SSHPASS), ("docker", FAKE_DOCKER)):
        (bin_dir / name).write_text(body, encoding="utf-8")
        (bin_dir / name).chmod(0o755)
    return {
        "PATH": f"{bin_dir}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
        "HOME": str(home),
        "FAKE_LOG": str(tmp_path / "calls.log"),
    }


def _run(tmp_path: Path, board: str, step: str, scope: str, **extra: str) -> tuple[int, list[str], str]:
    env = _board(tmp_path, BOARDS[board])
    env.update(RESTART_SCOPE=scope, **extra)
    body = _step(f"[{board}] {step}")["run"]
    # Выражения GitHub в тексте шага: адреса плат и теги — подставные значения.
    body = re.sub(r"\$\{\{\s*env\.\w+_pi_ip\s*\}\}", "board", body)
    body = body.replace("${{ env.IMAGE_TAG }}", "dev").replace("${{ env.SERVICE_IMAGE_PREFIX }}", "registry/krikz/rob_box")
    assert "${{" not in body, body
    done = subprocess.run(
        ["bash", "-e", "-o", "pipefail", "-c", body],
        env=env,
        cwd=tmp_path,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=120,
    )
    log = Path(env["FAKE_LOG"])
    calls = log.read_text(encoding="utf-8").splitlines() if log.exists() else []
    return done.returncode, calls, done.stdout + done.stderr


@needs_bash
@pytest.mark.parametrize("board", sorted(BOARDS))
def test_changed_scope_does_not_take_the_stack_down(tmp_path, board):
    rc, calls, output = _run(tmp_path, board, "Stop Containers", "changed")
    assert rc == 0, output
    assert calls == []
    assert "restart_scope=changed" in output


@needs_bash
@pytest.mark.parametrize("board", sorted(BOARDS))
def test_all_scope_takes_the_stack_down_as_before(tmp_path, board):
    rc, calls, output = _run(tmp_path, board, "Stop Containers", "all")
    assert rc == 0, output
    assert calls == [f'stop_report.sh --label {board} run docker compose down --remove-orphans --timeout 20']


@needs_bash
@pytest.mark.parametrize("board", sorted(BOARDS))
def test_changed_scope_starts_through_up_changed_only(tmp_path, board):
    rc, calls, output = _run(tmp_path, board, "Start Containers", "changed")
    assert rc == 0, output
    assert calls[0] == f"up_changed.sh --label {board}"
    assert not [call for call in calls if "--force-recreate" in call or "rm -f" in call or "compose down" in call], calls
    assert not [call for call in calls if call.startswith("deployed_env.sh record")], "окружение записывает сам up_changed.sh"


@needs_bash
@pytest.mark.parametrize("board", sorted(BOARDS))
def test_failed_partial_start_falls_back_to_the_full_restart(tmp_path, board):
    rc, calls, output = _run(tmp_path, board, "Start Containers", "changed", FAKE_UP_CHANGED_RC="3")
    assert rc == 0, output
    assert calls[0] == f"up_changed.sh --label {board}"
    assert calls[1] == f"stop_report.sh --label {board} run docker compose down --remove-orphans --timeout 20"
    assert calls[2] == "deployed_env.sh record"
    assert any(call.startswith("docker compose up -d --force-recreate --pull never") for call in calls), calls
    assert "::warning title=restart_scope=changed::" in output


@needs_bash
@pytest.mark.parametrize("board", sorted(BOARDS))
def test_all_scope_starts_as_before_without_up_changed(tmp_path, board):
    rc, calls, output = _run(tmp_path, board, "Start Containers", "all")
    assert rc == 0, output
    assert not [call for call in calls if call.startswith("up_changed.sh")]
    assert calls[0] == "deployed_env.sh record"
    assert any(call.startswith("docker compose up -d --force-recreate --pull never") for call in calls), calls


@needs_bash
@pytest.mark.parametrize("scope", ["all", "changed"])
def test_sound_sensor_bridge_starts_in_the_recorded_environment(tmp_path, scope):
    """№46: мост поднимался голым `compose up` с новым тегом и пересоздавался, хотя up_changed.sh оставил прежний."""
    rc, calls, output = _run(tmp_path, "Sound Pi", "Start Containers", scope)
    assert rc == 0, output
    assert "deployed_env.sh exec docker compose --profile sensors up -d sensor-bridge" in calls
    assert not [call for call in calls if call.startswith("docker compose --profile sensors")], calls


def test_deploy_start_time_is_recorded_before_any_container_is_touched() -> None:
    """#6130: проверка журналов отличает не пересозданные контейнеры по метке начала выкатки."""
    steps = _workflow()["jobs"]["deploy-and-verify"]["steps"]
    names = [step.get("name") for step in steps]
    marker = names.index("Deploy start time (#6130)")
    first_touch = min(names.index(f"[{board}] {step}") for board in BOARDS for step in ("Stop Containers", "Start Containers"))
    assert marker < first_touch
    assert "if" not in steps[marker], "метка ставится и в сухом прогоне: шаг ничего не трогает"
    assert steps[marker]["run"].strip() == 'echo "DEPLOY_STARTED_AT=$(date -u +%Y-%m-%dT%H:%M:%SZ)" >> "$GITHUB_ENV"'
