"""Тесты разбора в scripts/robot_dev/deploy_gate.py (без сети, ssh, gh и git)."""

from __future__ import annotations

import importlib.util
import subprocess
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "deploy_gate.py"
SPEC = importlib.util.spec_from_file_location("deploy_gate", SCRIPT)
gate = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(gate)


def test_classify_containers_sorts_statuses():
    rows = [
        ("voice-assistant", "Up 3 minutes (healthy)"),
        ("promtail", "Up 3 minutes"),
        ("nav2", "Up 10 seconds (health: starting)"),
        ("rtabmap", "Up 2 hours (unhealthy)"),
        ("old-job", "Exited (0) 2 hours ago"),
        ("loop", "Restarting (1) 5 seconds ago"),
    ]
    groups = gate.classify_containers(rows)
    assert groups["healthy"] == ["voice-assistant"]
    assert groups["plain"] == ["promtail"]
    assert groups["stopped"] == ["old-job: Exited (0) 2 hours ago"]
    assert [line.split(":")[0] for line in groups["bad"]] == ["nav2", "rtabmap", "loop"]


def test_pick_ci_commit_skips_image_tag_commits():
    commits = [
        {
            "sha": "f13f3d1320000",
            "message": "ci: sound SHA tags → dev-a4c80dd [skip ci]",
        },
        {
            "sha": "28b7f099e0000",
            "message": "ci: vision SHA tags → dev-a4c80dd [skip ci]",
        },
        {
            "sha": "a4c80dd340000",
            "message": "Merge pull request #5920 from krikz/vector4/mind",
        },
    ]
    checked, skipped = gate.pick_ci_commit(commits)
    assert checked["sha"].startswith("a4c80dd")
    assert skipped == ["f13f3d132", "28b7f099e"]


def test_pick_ci_commit_head_without_skip():
    commits = [{"sha": "7da0e3b750000", "message": "feat(nav): сторож локализации"}]
    checked, skipped = gate.pick_ci_commit(commits)
    assert checked is commits[0]
    assert skipped == []


def test_image_commits_from_subjects_takes_newest_per_board():
    subjects = [
        "ci: sound SHA tags → dev-a4c80dd [skip ci]",
        "ci: vision SHA tags → dev-a4c80dd [skip ci]",
        "ci: main SHA tags → dev-a4c80dd [skip ci]",
        "ci: sound SHA tags → dev-7da0e3b [skip ci]",
        "Merge pull request #5915 from krikz/vector3/tars-robot-tasks",
    ]
    assert gate.image_commits_from_subjects(subjects) == {
        "sound": "a4c80dd",
        "vision": "a4c80dd",
        "main": "a4c80dd",
    }


def test_ci_problems_unfinished_and_red():
    runs = [
        {"name": "G: Lint Code", "status": "completed", "conclusion": "success"},
        {"name": "G: Run Tests", "status": "in_progress", "conclusion": ""},
        {"name": "CodeQL Advanced", "status": "completed", "conclusion": "failure"},
        {"name": "Auto-merge", "status": "completed", "conclusion": "skipped"},
    ]
    unfinished, bad = gate.ci_problems(runs)
    assert unfinished == ["G: Run Tests"]
    assert bad == ["CodeQL Advanced -> failure"]


def test_ci_problems_pull_request_waiting_approval_is_not_red():
    """16.12: CodeQL и Defender релизного PR ждали одобрения — develop зелёный, гейт не должен отказывать."""
    runs = [
        {
            "name": "G: Lint Code",
            "status": "completed",
            "conclusion": "success",
            "event": "push",
        },
        {
            "name": "CodeQL Advanced",
            "status": "completed",
            "conclusion": "action_required",
            "event": "pull_request",
        },
        {
            "name": "Microsoft Defender For Devops",
            "status": "completed",
            "conclusion": "action_required",
            "event": "pull_request",
        },
    ]
    unfinished, bad = gate.ci_problems(runs)
    assert unfinished == []
    assert bad == []
    assert [run["name"] for run in runs if gate.waits_approval(run)] == [
        "CodeQL Advanced",
        "Microsoft Defender For Devops",
    ]


def test_ci_problems_waiting_approval_on_push_stays_red():
    runs = [
        {
            "name": "G: Run Tests",
            "status": "completed",
            "conclusion": "action_required",
            "event": "push",
        },
        {
            "name": "G: Lint Code",
            "status": "completed",
            "conclusion": "action_required",
        },
    ]
    unfinished, bad = gate.ci_problems(runs)
    assert unfinished == []
    assert bad == ["G: Run Tests -> action_required", "G: Lint Code -> action_required"]


@pytest.mark.parametrize(
    ("role", "output", "expected", "problems"),
    [
        ("sound", "@@ checkout f13f3d132 changed=0\n", "f13f3d132abc", []),
        (
            "vision",
            "@@ checkout 7427db033 changed=0\n",
            "f13f3d132",
            ["vision: чекаут не на f13f3d132"],
        ),
        (
            "sound",
            "@@ checkout f13f3d132 changed=0\n   not-healthy: x\tExited (1)\n",
            "f13f3d132",
            ["sound: есть контейнеры не в норме (см. выше)"],
        ),
        (
            "main",
            "@@ checkout f13f3d132 changed=0\n@@ hil lock: none\n",
            "f13f3d132",
            [],
        ),
        (
            "main",
            "@@ checkout f13f3d132 changed=0\n@@ hil lock: /tmp/hil.lock\n",
            "f13f3d132",
            ["main: есть /tmp/hil.lock"],
        ),
    ],
)
def test_post_problems(role, output, expected, problems):
    assert gate.post_problems(role, output, expected) == problems


def test_verdict():
    assert gate.verdict([], "МОЖНО", "НЕЛЬЗЯ") == ("ИТОГ: МОЖНО", 0)
    text, code = gate.verdict(["нет CI"], "МОЖНО", "НЕЛЬЗЯ")
    assert code == 1
    assert text.splitlines() == ["ИТОГ: НЕЛЬЗЯ", "  - нет CI"]


def test_main_requires_command():
    with pytest.raises(SystemExit):
        gate.main([])


def test_ssh_timeout_is_a_code_not_an_exception(monkeypatch):
    calls = []

    def hanging_tool(arguments, timeout=60, stdin_text=None):
        calls.append(arguments)
        raise subprocess.TimeoutExpired(arguments, timeout)

    monkeypatch.setattr(gate, "run_tool", hanging_tool)
    code, out, err = gate.ssh("main", "true", timeout=60)
    assert code == gate.SSH_TIMEOUT_CODE
    assert out == ""
    assert err == "ssh ros2@10.1.1.10: нет ответа за 60 с, попыток 2"
    assert len(calls) == gate.SSH_ATTEMPTS == 2


def test_ssh_repeats_once_after_a_hang(monkeypatch):
    """16.12: первый ssh через проброс на Wi-Fi висел 60 с, повтор ответил за секунду (#5952)."""
    calls = []

    def flaky_tool(arguments, timeout=60, stdin_text=None):
        calls.append(arguments)
        if len(calls) == 1:
            raise subprocess.TimeoutExpired(arguments, timeout)
        return 0, "ok\n", ""

    monkeypatch.setattr(gate, "run_tool", flaky_tool)
    assert gate.ssh("sound", "true", timeout=60) == (0, "ok\n", "")
    assert len(calls) == 2
    assert calls[0] == calls[1]


def test_check_boards_reports_every_board_when_one_hangs(monkeypatch, capsys):
    answer = (
        "@@ lock\n@@ ps\nvoice-assistant|Up 2 minutes (healthy)\n"
        "@@ df\n/dev/mmcblk0p2  114G   34G   76G  32% /\n"
    )

    def tool(arguments, timeout=60, stdin_text=None):
        if "ros2@10.1.1.12" in arguments:
            raise subprocess.TimeoutExpired(arguments, timeout)
        return 0, answer, ""

    monkeypatch.setattr(gate, "run_tool", tool)
    problems = []
    gate.check_boards(problems)
    printed = capsys.readouterr().out
    assert problems == ["sound: плата не ответила (код 124)"]
    assert "main: контейнеров 1, healthy 1" in printed
    assert "vision: контейнеров 1, healthy 1" in printed
    assert "sound: код 124: ssh ros2@10.1.1.12: нет ответа за 60 с" in printed
