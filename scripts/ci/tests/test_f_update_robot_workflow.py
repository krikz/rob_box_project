"""Гард F: Update Robot — status wired; update/rollback/cancel → not_wired; без ssh."""

from __future__ import annotations

import os
import subprocess
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
WF = REPO_ROOT / ".github" / "workflows" / "F-Update-Robot.yml"


def _wf() -> dict:
    return yaml.safe_load(WF.read_text(encoding="utf-8"))


def _on(data: dict) -> dict:
    # PyYAML: ключ `on:` становится bool True.
    return data["on"] if "on" in data else data[True]


def test_dispatch_only_no_push_pr_schedule():
    on = _on(_wf())
    assert set(on) == {"workflow_dispatch"}
    assert "schedule" not in on and "push" not in on and "pull_request" not in on


def test_inputs_include_robot_release_update_rollback_cancel():
    inputs = _on(_wf())["workflow_dispatch"]["inputs"]
    assert "robot_id" in inputs and "release" in inputs and "action" in inputs
    actions = inputs["action"]["options"]
    assert actions == ["status", "update", "rollback", "cancel"]
    assert "RBXU100001" in inputs["robot_id"]["options"]
    # Меню хранит mutate-actions, но job не зелёный: not_wired в validate.
    desc = inputs["action"]["description"].lower()
    assert "not_wired" in desc or "not wired" in desc


def test_validate_job_calls_chuangong_validate_inputs_and_no_ssh():
    jobs = _wf()["jobs"]
    assert "validate" in jobs
    steps = jobs["validate"]["steps"]
    runs = "\n".join(str(s.get("run", "")) for s in steps)
    assert "python3 -m chuangong validate-inputs" in runs
    assert "--robot-id" in runs and "--release" in runs and "--action" in runs
    assert "--operation-id" in runs
    jobs_body = WF.read_text(encoding="utf-8").split("jobs:", 1)[1].lower()
    for forbidden in ("ssh ", "sshpass", "scp "):
        assert forbidden not in runs.lower(), forbidden
        assert forbidden not in jobs_body, forbidden
    assert "status" in jobs
    needs = jobs["status"].get("needs")
    assert needs == "validate" or "validate" in (needs or [])
    # status — единственный job к роботу; mutate-actions не имеют success-path job.
    assert list(jobs) == ["validate", "status"]
    assert jobs["status"].get("if") == "${{ inputs.action == 'status' }}"
    # Комментарий/описание: not_wired, не «успех validate = зелёный update».
    full = WF.read_text(encoding="utf-8").lower()
    assert "not_wired" in full
    assert "ssh" not in jobs_body or "no ssh" in full or "ни ssh" in full


# --- status сверяет реестр; адреса — из переменных раннера (#4375)

ADDRESS_VARS = ("ROBBOX_MAIN_HOST", "ROBBOX_REGISTRY_HOST")


def _status_run() -> str:
    return "\n".join(str(step.get("run", "")) for step in _wf()["jobs"]["status"]["steps"])


def _resolved(inputs: dict, runner_env: dict) -> dict:
    """Строки шага status, которые выбирают адреса, — исполнить настоящим bash и вернуть, что вышло."""
    lines = [
        line.strip() for line in _status_run().splitlines() if line.strip().startswith(("ZENOH_URL=", "REGISTRY_URL="))
    ]
    assert len(lines) == 2, lines
    env = {key: value for key, value in os.environ.items() if key not in ADDRESS_VARS}
    env.update({"ZENOH_URL": inputs.get("zenoh_url", ""), "REGISTRY_URL": inputs.get("registry_url", "")})
    env.update(runner_env)
    script = "set -eu\n" + "\n".join(lines) + '\nprintf "%s\\n%s\\n" "$ZENOH_URL" "$REGISTRY_URL"\n'
    done = subprocess.run(["bash", "-c", script], env=env, capture_output=True, text=True, timeout=30)
    assert done.returncode == 0, done.stderr
    zenoh, registry = done.stdout.splitlines()
    return {"zenoh": zenoh, "registry": registry}


def test_status_reads_the_registry_pointer():
    inputs = _on(_wf())["workflow_dispatch"]["inputs"]
    assert inputs["zenoh_url"]["default"] == "" and inputs["registry_url"]["default"] == ""
    assert inputs["channel"]["default"] == "dev"
    run = _status_run()
    assert '--registry "$REGISTRY_URL"' in run and '--channel "${CHANNEL:-dev}"' in run
    env = _wf()["jobs"]["status"]["steps"][-1]["env"]
    assert env["REGISTRY_URL"] == "${{ inputs.registry_url }}" and env["CHANNEL"] == "${{ inputs.channel }}"


def test_status_addresses_default_to_the_current_ones():
    """Без входов и без переменных раннера адреса прежние, байт в байт."""
    assert _resolved({}, {}) == {"zenoh": "http://10.1.1.10:8000", "registry": "http://10.1.1.249:5000"}


def test_runner_variables_move_status_without_editing_the_workflow():
    """Переезд katana или робота — переменные раннера, а не правка workflow."""
    got = _resolved(
        {},
        {"ROBBOX_MAIN_HOST": "main.rbxu100001.in.robbox.tech", "ROBBOX_REGISTRY_HOST": "registry.in.robbox.tech:5000"},
    )
    assert got == {
        "zenoh": "http://main.rbxu100001.in.robbox.tech:8000",
        "registry": "http://registry.in.robbox.tech:5000",
    }


@pytest.mark.parametrize(
    "runner_env", [{}, {"ROBBOX_MAIN_HOST": "10.9.1.10", "ROBBOX_REGISTRY_HOST": "10.9.1.249:5000"}]
)
def test_explicit_inputs_win_over_runner_variables(runner_env):
    inputs = {"zenoh_url": "http://127.0.0.1:18000", "registry_url": "https://registry.example"}
    assert _resolved(inputs, runner_env) == {"zenoh": "http://127.0.0.1:18000", "registry": "https://registry.example"}
