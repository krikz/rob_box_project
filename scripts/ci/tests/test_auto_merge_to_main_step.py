"""G: Auto-merge to Main: шаг «Create PR to main» не краснеет, когда выпускать нечего.

Шаг идёт на каждый push в develop и зовёт ``gh pr create``. Отказ gh бывает трёх видов:
PR уже открыт; между main и develop нет коммитов (PR develop→main влили, пока шёл запуск — так было
09.12.2026, run 48394402965); настоящая ошибка. Красным должен быть только третий.

Скрипт шага берётся из workflow как есть и исполняется bash с поддельным ``gh`` в PATH.
"""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
WORKFLOW = REPO_ROOT / ".github" / "workflows" / "G-Auto-merge to Main.yml"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

FAKE_GH = '#!/usr/bin/env bash\necho "gh $*" >> "$FAKE_LOG"\nprintf "%s\\n" "$FAKE_GH_OUT"\nexit "${FAKE_GH_RC:-0}"\n'


def _step_script() -> str:
    workflow = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    steps = workflow["jobs"]["create-pr-to-main"]["steps"]
    return next(step["run"] for step in steps if step.get("name") == "Create PR to main")


def _run_step(tmp_path: Path, gh_out: str, gh_rc: int) -> subprocess.CompletedProcess:
    fake = tmp_path / "bin"
    fake.mkdir()
    (fake / "gh").write_text(FAKE_GH, encoding="utf-8")
    (fake / "gh").chmod(0o755)
    env = {
        **os.environ,
        "PATH": f"{fake}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
        "FAKE_LOG": str(tmp_path / "gh.log"),
        "FAKE_GH_OUT": gh_out,
        "FAKE_GH_RC": str(gh_rc),
    }
    # Как на раннере GitHub: shell по умолчанию — `bash -e {0}`.
    return subprocess.run(
        ["bash", "-e", "-c", _step_script()], env=env, capture_output=True, text=True, encoding="utf-8", timeout=30
    )


def test_created_pr_is_a_success(tmp_path):
    result = _run_step(tmp_path, "https://github.com/krikz/rob_box_project/pull/1", 0)

    assert result.returncode == 0, result.stdout + result.stderr
    assert "--base main" in (tmp_path / "gh.log").read_text(encoding="utf-8")


def test_already_open_pr_is_not_an_error(tmp_path):
    out = 'a pull request for branch "develop" into branch "main" already exists'

    result = _run_step(tmp_path, out, 1)

    assert result.returncode == 0, result.stdout + result.stderr
    assert "::error::" not in result.stdout


def test_main_that_already_contains_develop_is_not_an_error(tmp_path):
    """PR develop→main влили за секунды до `gh pr create`: выпускать нечего, и это не красный запуск."""
    out = "pull request create failed: GraphQL: No commits between main and develop (createPullRequest)"

    result = _run_step(tmp_path, out, 1)

    assert result.returncode == 0, result.stdout + result.stderr
    assert "::error::" not in result.stdout
    assert "nothing to release" in result.stdout


def test_any_other_refusal_fails_the_step_with_the_gh_exit_code(tmp_path):
    result = _run_step(tmp_path, "HTTP 502: Bad Gateway (https://api.github.com/graphql)", 4)

    assert result.returncode == 4
    assert "::error::gh pr create failed" in result.stdout
