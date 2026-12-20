"""Шаг «[Main Pi] Deploy freeze (#6302)» в L: Deploy and Verify и сводка выкатки при замке.

Замок выкаток — файл ``/etc/rob_box/deploy-freeze`` на Main Pi (``scripts/deploy/check_deploy_freeze.sh``). Шаг стоит
до «Distro switch check» и до первого изменения на платах. Код 1 — намеренный отказ: шаг пишет ``freeze_locked=true``,
«Deployment Summary» отдаёт ``deploy_status=freeze_locked``, и карточка деплоя не заводится (выкладки не было), как
при замке HIL. Код 2 — Main Pi молчит: настоящий сбой, замком не считается.

Шаги исполняются через bash как написаны в workflow; скрипт замка подставной.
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
FREEZE = "[Main Pi] Deploy freeze (#6302)"

needs_bash = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")


def _steps() -> list[dict]:
    return yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))["jobs"]["deploy-and-verify"]["steps"]


def _index(name: str) -> int:
    found = [index for index, step in enumerate(_steps()) if step.get("name") == name]
    assert len(found) == 1, f"шагов «{name}»: {len(found)}"
    return found[0]


def _step(**match: str) -> dict:
    found = [step for step in _steps() if all(step.get(key) == value for key, value in match.items())]
    assert len(found) == 1, match
    return found[0]


# --- место и вид шага


def test_freeze_runs_before_the_robot_is_touched() -> None:
    names = [step.get("name", "") for step in _steps()]
    first_change = min(
        index for index, name in enumerate(names) if "Fetch the run commit" in name or name.endswith("Update Code")
    )
    assert _index(FREEZE) < first_change
    assert _index(FREEZE) < _index("[All Pi] Distro switch check (#6302)"), "замок — раньше решения о смене дистрибутива"
    assert _index(FREEZE) > _index("[Main Pi] HIL lock (#4371)")
    assert _index(FREEZE) > _index("Setup SSH and Environment"), "шагу нужны SSH_OPTS и адрес Main Pi"


def test_freeze_is_not_masked_and_skips_only_dry_run() -> None:
    step = _steps()[_index(FREEZE)]
    assert step["id"] == "deploy_freeze"
    assert step["if"] == "!inputs.dry_run", "обхода через вход нет: замок снимают файлом на Main Pi"
    assert "continue-on-error" not in step
    assert not re.search(r"check_deploy_freeze\.sh[^\n]*\|\|\s*(true|echo|:)", step["run"])
    assert 'exit "$rc"' in step["run"]


def test_branch_reaches_the_script_through_the_environment() -> None:
    step = _steps()[_index(FREEZE)]
    assert step["env"]["DEPLOY_REF"] == "${{ github.ref_name }}"
    assert "github.ref_name" not in step["run"], "имя ветки — через окружение шага, не подстановкой в текст скрипта"
    assert 'check_deploy_freeze.sh "$DEPLOY_REF"' in step["run"]


def test_workflow_has_no_freeze_bypass_input() -> None:
    inputs = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))[True]["workflow_dispatch"]["inputs"]
    assert not [name for name in inputs if "freeze" in name]


# --- исполнение шага и сводки


def _run(script: str, cwd: Path, subst: dict[str, str]) -> tuple[int, str, str]:
    out = cwd / "gh_output"
    out.write_bytes(b"")
    text = re.sub(r"\$\{\{(.*?)\}\}", lambda m: subst.get(m.group(1).strip(), ""), script)
    text = text.replace("$GITHUB_OUTPUT", "gh_output")
    (cwd / "step.sh").write_text(text, encoding="utf-8", newline="\n")
    with open(cwd / "step.log", "wb") as log:
        done = subprocess.run(
            ["bash", "-e", "step.sh"],
            cwd=cwd,
            env={**os.environ, "DEPLOY_REF": "develop", "SSH_OPTS": "-o ConnectTimeout=10"},
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=log,
            timeout=60,
        )
    return done.returncode, out.read_text(encoding="utf-8"), (cwd / "step.log").read_text(encoding="utf-8")


@needs_bash
@pytest.mark.parametrize("check_rc,expect_output", [(0, ""), (1, "freeze_locked=true"), (2, "")])
def test_step_marks_only_a_real_freeze(tmp_path: Path, check_rc: int, expect_output: str) -> None:
    stub = tmp_path / "scripts" / "deploy" / "check_deploy_freeze.sh"
    stub.parent.mkdir(parents=True)
    stub.write_text(f'#!/usr/bin/env bash\necho "args: $*"\nexit {check_rc}\n', encoding="utf-8", newline="\n")
    rc, out, log = _run(_steps()[_index(FREEZE)]["run"], tmp_path, {"env.main_pi_ip": "10.1.1.10"})
    assert rc == check_rc, log  # шаг падает и при замке, и при молчании Main Pi
    assert out.strip() == expect_output
    assert "args: develop sshpass -p open ssh -o LogLevel=ERROR -o ConnectTimeout=10 ros2@10.1.1.10" in log


def _summary(tmp_path: Path, freeze_locked: str) -> tuple[int, str]:
    subst = {"steps.deploy_freeze.outputs.freeze_locked": freeze_locked, "job.status": "failure"}
    rc, out, _log = _run(_step(id="deploy_summary")["run"], tmp_path, subst)
    return rc, out


@needs_bash
def test_summary_marks_the_freeze_separately(tmp_path: Path) -> None:
    rc, out = _summary(tmp_path, "true")
    assert rc == 0, "замок — намеренный отказ, не сбой выкладки: сводка не красит шаг ещё раз"
    assert dict(line.split("=", 1) for line in out.split())["deploy_status"] == "freeze_locked"


@needs_bash
def test_summary_without_freeze_still_reports_issues(tmp_path: Path) -> None:
    rc, out = _summary(tmp_path, "")
    assert rc == 1
    assert dict(line.split("=", 1) for line in out.split())["deploy_status"] == "issues"


def test_issue_step_ignores_the_freeze() -> None:
    cond = _step(name="🚨 Create Deployment Issue (any issues)")["if"]
    assert "deploy_status == 'issues'" in cond
    assert "freeze" not in cond
