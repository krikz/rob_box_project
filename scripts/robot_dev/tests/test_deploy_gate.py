"""Тесты разбора в scripts/robot_dev/deploy_gate.py (без сети, ssh, gh и git)."""

from __future__ import annotations

import importlib.util
import os
import subprocess
import sys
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


@pytest.mark.parametrize(
    ("path", "image", "checkout"),
    [
        ("src/rob_box_mcp_tools/rob_box_mcp_tools/tools/memory.py", True, False),
        ("docker/build-manifest.yaml", True, False),
        ("docker/sound/Dockerfile.voice", True, False),
        ("docker/vision/requirements-hailo.txt", True, False),
        ("docker/sound/config/tool_catalog.json", False, True),
        ("docker/main/docker-compose.yaml", False, True),
        ("docker/main/scripts/teleop/start_teleop.sh", False, True),
        ("docker/sound/.image-versions.dev", False, False),
        ("docker/build/scripts/cleanup_registry.sh", False, False),
        ("scripts/deploy/plan_recreate.py", False, False),
    ],
)
def test_image_and_checkout_paths(path, image, checkout):
    assert gate.is_image_path(path) is image
    assert gate.is_checkout_path(path) is checkout


def test_parse_name_only_log():
    raw = (
        "@@9b3f766 Merge pull request #6235 from krikz/vector3/face-deeds\n"
        "\n"
        "docker/sound/config/tool_catalog.json\n"
        "src/rob_box_mcp_tools/rob_box_mcp_tools/tools/memory.py\n"
        "@@5a93448 ci: sound SHA tags → dev-0d53398 [skip ci]\n"
        "\n"
        "docker/sound/.image-versions.dev\n"
    )
    assert gate.parse_name_only_log(raw) == [
        (
            "9b3f766 Merge pull request #6235 from krikz/vector3/face-deeds",
            [
                "docker/sound/config/tool_catalog.json",
                "src/rob_box_mcp_tools/rob_box_mcp_tools/tools/memory.py",
            ],
        ),
        (
            "5a93448 ci: sound SHA tags → dev-0d53398 [skip ci]",
            ["docker/sound/.image-versions.dev"],
        ),
    ]


def test_split_changes_flags_code_and_checkout_files_in_one_commit():
    """18.12.2026: после сборки №75 влит #6235 — код mcp и tool_catalog.json одним PR; №75 выкатывать было нельзя."""
    commits = [
        (
            "180afd8 Merge pull request #6237",
            [
                "scripts/deploy/plan_recreate.py",
                "docs/deployment/DEPLOYMENT_WORKFLOW.md",
            ],
        ),
        (
            "9b3f766 Merge pull request #6235",
            [
                "docker/sound/config/tool_catalog.json",
                "src/rob_box_mcp_tools/rob_box_mcp_tools/tools/memory.py",
            ],
        ),
        (
            "0d53398 Merge pull request #6236",
            ["src/rob_box_perception/rob_box_perception/face_deeds.py"],
        ),
        ("1111111 config only", ["docker/main/config/nav2/nav2_params.yaml"]),
        ("5a93448 ci: sound SHA tags", ["docker/sound/.image-versions.dev"]),
    ]
    found = gate.split_changes(commits)
    assert len(found) == 1, found
    assert found[0].startswith(
        "9b3f766 Merge pull request #6235 — код образа (1: src/rob_box_mcp_tools/"
    ), found
    assert "из чекаута (1: docker/sound/config/tool_catalog.json)" in found[0], found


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


GATE_TOOL_UNDER_OPEN_STDIN = """
import importlib.util, sys
spec = importlib.util.spec_from_file_location("deploy_gate", sys.argv[1])
gate = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gate)
reader = [sys.executable, "-c", "import sys; print(repr(sys.stdin.read()))"]
print(gate.run_tool(reader, timeout=20)[1], gate.run_tool(reader, timeout=20, stdin_text="a\\r\\nb")[1])
"""


def test_tool_does_not_wait_for_the_stdin_of_the_gate():
    """Гейт из сеанса агента: его stdin — открытый канал, в который никто не пишет. ssh на нём вис (#5952)."""
    silent, writer = os.pipe()
    try:
        done = subprocess.run(
            [sys.executable, "-c", GATE_TOOL_UNDER_OPEN_STDIN, str(SCRIPT)],
            stdin=silent,
            capture_output=True,
            text=True,
            timeout=60,
        )
    finally:
        os.close(silent)
        os.close(writer)
    assert done.stdout.split() == ["''", "'a\\nb'"], done.stderr[-500:]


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


TRIAL_SHA = "0f996a7dc724fec52d220c06ee849b50a66143a5"
PIN_SHA = "a3ef5f65535f3a27aa274133f7d42fa199262789"


def build_record(**overrides):
    return {
        "name": "L: Build All Services",
        "headBranch": "feature/lyrical",
        "headSha": TRIAL_SHA,
        "status": "completed",
        "conclusion": "success",
        **overrides,
    }


@pytest.mark.parametrize(
    "wrong",
    [
        {"name": "L: Build Single Service"},
        {"headBranch": "main"},
        {"headBranch": "trial/lyrical-0f996a7"},
        {"headSha": "0f996a7"},
        {"conclusion": "failure"},
        {"status": "in_progress"},
    ],
)
def test_trial_rejects_non_release_builds(wrong):
    with pytest.raises(ValueError):
        gate.trial_build_sha(123, build_record(**wrong))


@pytest.mark.parametrize("branch", ["feature/lyrical", "develop"])
def test_trial_accepts_full_builds_of_both_sources(branch):
    """После перевода Lyrical в develop (шаг 3 плана) набор собирается с develop."""
    assert gate.trial_build_sha(123, build_record(headBranch=branch)) == TRIAL_SHA


def push_ci(name, **overrides):
    return {
        "name": name,
        "status": "completed",
        "conclusion": "success",
        "event": "push",
        **overrides,
    }


@pytest.mark.parametrize(
    "wrong",
    [
        [],
        [push_ci("L: Build All Services", event="workflow_dispatch")],
        [push_ci("G: Run Tests", event="pull_request")],
        [push_ci("G: Run Tests", conclusion="skipped")],
        [push_ci("G: Run Tests", status="in_progress")],
        [push_ci("G: Run Tests"), push_ci("another test", conclusion="failure")],
    ],
)
def test_trial_needs_actual_push_checks(wrong):
    assert gate.trial_ci_problems([push_ci("G: Lint Code"), *wrong])


@pytest.mark.parametrize(
    "bad", ["", "# no pins", "A_TAG=", "A_TAG=x\nA_TAG=y", "A_TAG", "A=x"]
)
def test_trial_rejects_empty_duplicate_or_malformed_pins(bad):
    with pytest.raises(ValueError):
        gate.trial_pins(bad)


def fake_trial_git(
    monkeypatch, *, extra_path="", sound=None, branch="feature/lyrical", channel="test", diff=""
):
    paths = [f"docker/{role}/.image-versions.{channel}" for role in gate.ROLES]
    if sound is None:
        sound = f"B_TAG={channel}-0f996a7"

    def fake_git(op, *args):
        if op == "fetch":
            assert args[-1] == branch
            return ""
        if op == "rev-parse":
            assert args == (f"origin/{branch}",)
            return PIN_SHA + "\n"
        if op == "merge-base":
            assert args == ("--is-ancestor", TRIAL_SHA, PIN_SHA)
            return ""
        if op == "diff" and "--unified=0" in args:
            assert args[-4:] == (TRIAL_SHA, PIN_SHA, "--", extra_path)
            return diff
        if op == "diff":
            assert args[-2:] == (TRIAL_SHA, PIN_SHA)
            return "\n".join(paths) + "\n" + extra_path
        assert op == "show"
        sha, path = args[0].split(":")
        assert path in paths
        if sha == TRIAL_SHA:
            return f"A_TAG={channel}-9802613\nB_TAG={channel}-9802613"
        assert sha == PIN_SHA
        final = sound if path.startswith("docker/sound/") else f"B_TAG={channel}-0f996a7"
        return f"# pins\nA_TAG={channel}-0f996a7\n{final}"

    monkeypatch.setattr(gate, "git", fake_git)


@pytest.mark.parametrize(
    "change",
    [
        {"extra_path": "docker/main/nav2/Dockerfile"},
        {"extra_path": "docker/main/.image-versions.dev"},
        {"sound": "B_TAG=test-9802613"},
        {"sound": "B_TAG=dev-0f996a7"},
        {"sound": ""},
        {"sound": "C_TAG=test-0f996a7"},
    ],
)
def test_trial_rejects_drift_even_if_other_boards_match(monkeypatch, change):
    fake_trial_git(monkeypatch, **change)
    problems = []
    gate.check_trial_checkout(TRIAL_SHA, problems)
    assert problems


EAR_DIFF = """diff --git a/docker/sound/.env b/docker/sound/.env
--- a/docker/sound/.env
+++ b/docker/sound/.env
@@ -22 +22 @@ AEC_MODE=hardware
-EAR_ENABLED=false
+EAR_ENABLED=true
"""


@pytest.mark.parametrize(
    "diff, turned, foreign",
    [
        (EAR_DIFF, ["EAR_ENABLED: false → true"], []),
        ("@@ -9 +9 @@\n-  pose_enabled: false\n+  pose_enabled: true", ["pose_enabled: false → true"], []),
        (
            "@@ -3,2 +3,2 @@\n-A=1\n-B=2\n+A=3\n+B=4\n@@ -9 +9 @@\n-C=5\n+C=6",
            ["A: 1 → 3", "B: 2 → 4", "C: 5 → 6"],
            [],
        ),
        ("@@ -22,0 +23 @@\n+NEW_KEY=true", [], ["NEW_KEY=true"]),
        ("@@ -22 +21,0 @@\n-EAR_ENABLED=false", [], ["EAR_ENABLED=false"]),
        ("@@ -22 +22 @@\n-EAR_ENABLED=false\n+EARS_ENABLED=true", [], ["EAR_ENABLED=false", "EARS_ENABLED=true"]),
        ("@@ -9 +9 @@\n-  depth: 1\n+    depth: 2", [], ["  depth: 1", "    depth: 2"]),
        ("@@ -1 +1 @@\n-# было\n+# стало", [], ["# было", "# стало"]),
        ("", [], []),
    ],
    ids=["env", "yaml", "several", "new-key", "lost-key", "renamed", "moved-in-yaml", "comment", "empty"],
)
def test_switched_keys(diff, turned, foreign):
    assert gate.switched_keys(diff) == (turned, foreign)


def test_trial_lets_a_named_key_through_and_says_which(monkeypatch, capsys):
    """Ухо на пробу в готовом наборе №58 (01.01.2027): допуск отказывал на любую правку, кроме пинов."""
    fake_trial_git(
        monkeypatch, extra_path="docker/sound/.env", diff=EAR_DIFF, branch="trial/lyrical-0f996a7", channel="dev"
    )
    problems = []
    gate.check_trial_checkout(TRIAL_SHA, problems, PIN_SHA, "develop")
    assert problems == ["после сборки менялись не только пины: ['docker/sound/.env']"]
    problems.clear()
    gate.check_trial_checkout(TRIAL_SHA, problems, PIN_SHA, "develop", ("docker/sound/.env",))
    assert problems == []
    assert "повёрнуто - EAR_ENABLED: false → true" in capsys.readouterr().out


@pytest.mark.parametrize(
    "extra_path, diff, named, why",
    [
        ("docker/sound/.env", "@@ -22,0 +23 @@\n+NEW_KEY=true", "docker/sound/.env", "не только в значении ключа"),
        ("docker/sound/.env", "", "docker/sound/.env", "не только в значении ключа"),
        ("docker/sound/.env", EAR_DIFF, "docker/vision/.env", "после сборки не менялся"),
        ("src/rob_box_voice/setup.py", EAR_DIFF, "src/rob_box_voice/setup.py", "не файл платы из чекаута"),
        ("docker/main/nav2/Dockerfile", EAR_DIFF, "docker/main/nav2/Dockerfile", "не файл платы из чекаута"),
    ],
    ids=["new-key", "no-lines", "not-changed", "code", "dockerfile"],
)
def test_trial_refuses_more_than_a_turned_key(monkeypatch, extra_path, diff, named, why):
    fake_trial_git(monkeypatch, extra_path=extra_path, diff=diff, branch="trial/lyrical-0f996a7", channel="dev")
    problems = []
    gate.check_trial_checkout(TRIAL_SHA, problems, PIN_SHA, "develop", (named,))
    assert any(why in problem for problem in problems)


def test_switched_needs_a_frozen_trial():
    with pytest.raises(SystemExit):
        gate.main(["pre", "--lyrical-build", "123", "--switched", "docker/sound/.env"])


def test_lyrical_pre_uses_trial_run_and_keeps_robot_checks(monkeypatch, capsys):
    calls = []

    def gh_json(args):
        if args[:2] == ["run", "view"]:
            assert args[2] == "123"
            return build_record()
        assert args[:2] == ["run", "list"]
        assert args[args.index("--commit") + 1] == TRIAL_SHA
        assert args[args.index("--branch") + 1] == "feature/lyrical"
        return [push_ci("G: Lint Code"), push_ci("G: Run Tests")]

    monkeypatch.setattr(gate, "gh_json", gh_json)
    fake_trial_git(monkeypatch)
    monkeypatch.setattr(gate, "check_boards", lambda problems: calls.append("boards"))
    monkeypatch.setattr(gate, "check_dialog", lambda problems: calls.append("dialog"))
    monkeypatch.setattr(
        gate, "check_develop_runs", lambda problems: calls.append("develop")
    )
    monkeypatch.setattr(
        gate, "check_images_vs_checkout", lambda problems: calls.append("dev tags")
    )
    assert gate.main(["pre", "--lyrical-build", "123"]) == 0
    assert calls == ["boards", "dialog"]
    assert "test-0f996a7" in capsys.readouterr().out
    calls.clear()
    assert gate.main(["pre"]) == 0
    assert calls == ["develop", "boards", "dialog", "dev tags"]


def test_trial_gate_does_not_ignore_a_board_failure(monkeypatch, capsys):
    monkeypatch.setattr(gate, "check_trial", lambda run_id, problems, frozen, switched: None)
    monkeypatch.setattr(
        gate, "check_boards", lambda problems: problems.append("есть hil.lock")
    )
    monkeypatch.setattr(gate, "check_dialog", lambda problems: None)
    assert gate.main(["pre", "--lyrical-build", "123"]) == 1
    assert "есть hil.lock" in capsys.readouterr().out


def test_frozen_branch_matches_checked_commit(monkeypatch):
    fake_trial_git(monkeypatch, branch="trial/lyrical-0f996a7")
    problems = []
    gate.check_trial_checkout(TRIAL_SHA, problems, PIN_SHA)
    assert problems == []


@pytest.mark.parametrize("wrong_sha", [PIN_SHA[:9], TRIAL_SHA, "", "0" * 40])
def test_frozen_branch_rejects_moved_ref_and_abbreviations(monkeypatch, wrong_sha):
    fake_trial_git(monkeypatch, branch="trial/lyrical-0f996a7")
    with pytest.raises(ValueError, match="нужна вершина"):
        gate.check_trial_checkout(TRIAL_SHA, [], wrong_sha)


def test_develop_build_checks_dev_pins_on_its_frozen_trial_branch(monkeypatch, capsys):
    fake_trial_git(monkeypatch, branch="trial/lyrical-0f996a7", channel="dev")
    problems = []
    gate.check_trial_checkout(TRIAL_SHA, problems, PIN_SHA, "develop")
    assert problems == []
    assert "ждём dev-0f996a7" in capsys.readouterr().out


@pytest.mark.parametrize(
    "change",
    [
        {"sound": "B_TAG=test-0f996a7"},
        {"extra_path": "docker/main/.image-versions.test"},
    ],
    ids=["test-tag-in-dev-pins", "test-pins-file-touched"],
)
def test_develop_build_rejects_test_channel_pins(monkeypatch, change):
    fake_trial_git(monkeypatch, branch="develop", channel="dev", **change)
    problems = []
    gate.check_trial_checkout(TRIAL_SHA, problems, None, "develop")
    assert problems


def test_develop_pre_queries_ci_of_develop(monkeypatch, capsys):
    seen = {}

    def gh_json(args):
        if args[:2] == ["run", "view"]:
            return build_record(headBranch="develop")
        seen["branch"] = args[args.index("--branch") + 1]
        return [push_ci("G: Lint Code")]

    def inherited(built, branch):
        seen["inherit"] = branch
        return DONOR_SHA

    def checkout(built, problems, frozen, source, switched):
        seen["checkout"] = (frozen, source)

    monkeypatch.setattr(gate, "gh_json", gh_json)
    monkeypatch.setattr(gate, "inherited_run_tests", inherited)
    monkeypatch.setattr(gate, "check_trial_checkout", checkout)
    problems = []
    gate.check_trial(123, problems, PIN_SHA)
    assert problems == []
    assert seen == {"branch": "develop", "inherit": "develop", "checkout": (PIN_SHA, "develop")}
    assert "с develop" in capsys.readouterr().out


def test_cannot_freeze_develop_by_accident():
    with pytest.raises(SystemExit) as failure:
        gate.main(["pre", "--frozen", PIN_SHA])
    assert failure.value.code == 2



# --- «G: Run Tests» не запускался на коммите сборки: фильтр путей (#6697) ---------------------------------------

REPO_ROOT = Path(__file__).resolve().parents[3]
DONOR_SHA = "6f56633d3c610b8c6d023ca268bdaa695859fe8c"
BETWEEN_SHA = "1111111111111111111111111111111111111111"


def test_push_paths_reads_the_real_run_tests_filter():
    workflow = (REPO_ROOT / ".github" / "workflows" / "G-Run Tests.yml").read_text(encoding="utf-8")
    paths = gate.push_paths(workflow)
    assert "src/*/**.py" in paths and "scripts/ci/**" in paths and "src/vesc_nexus" in paths
    assert ".github/workflows/G-Run Tests.yml" in paths  # пробел в имени — часть пути
    assert not any(path.startswith(("#", "'", '"')) or path.endswith(("'", '"')) for path in paths)


@pytest.mark.parametrize(
    "workflow",
    [
        "on:\n  push:\n    branches: [develop]\n",
        "on:\n  push:\n    paths-ignore:\n      - 'docs/**'\n",
        "on:\n  workflow_dispatch:\n",
    ],
)
def test_push_paths_none_without_a_paths_filter(workflow):
    assert gate.push_paths(workflow) is None


@pytest.mark.parametrize(
    ("path", "pattern", "expected"),
    [
        ("src/rob_box_voice/rob_box_voice/stt_node.py", "src/*/**.py", True),
        ("src/rob_box_voice/setup.py", "src/*/**.py", True),
        ("scripts/telegram/studio_text.py", "src/*/**.py", False),
        ("scripts/ci/tests/test_x.py", "scripts/ci/**", True),
        ("scripts/cix/a.py", "scripts/ci/**", False),
        ("src/vesc_nexus", "src/vesc_nexus", True),
        ("src/vesc_nexus_extra", "src/vesc_nexus", False),
        ("docker/build-manifest.yaml", "docker/build-manifest.yaml", True),
        ("docker/main/config/controllers/x.yaml", "docker/main/config/controllers/**", True),
    ],
)
def test_path_matches_github_globs(path, pattern, expected):
    assert gate.path_matches(path, pattern) is expected


def fake_inherit(monkeypatch, *, changed, donor_runs, workflow=None, depth_runs=None):
    workflow = workflow or (REPO_ROOT / ".github" / "workflows" / "G-Run Tests.yml").read_text(encoding="utf-8")

    def fake_git(op, *args):
        if op == "show":
            assert args == (f"{TRIAL_SHA}:{gate.RUN_TESTS_WORKFLOW}",)
            return workflow
        if op == "rev-list":
            assert args[0] == "--first-parent" and args[-1] == TRIAL_SHA
            return "\n".join([TRIAL_SHA, BETWEEN_SHA, DONOR_SHA]) + "\n"
        assert op == "diff" and args[-2:] == (DONOR_SHA, TRIAL_SHA), (op, args)
        return "\n".join(changed) + "\n"

    def fake_gh(args):
        sha = args[args.index("--commit") + 1]
        assert args[args.index("--workflow") + 1] == gate.RUN_TESTS
        assert args[args.index("--branch") + 1] == "feature/lyrical"
        if sha == BETWEEN_SHA:
            return depth_runs or []
        assert sha == DONOR_SHA
        return donor_runs

    monkeypatch.setattr(gate, "git", fake_git)
    monkeypatch.setattr(gate, "gh_json", fake_gh)


def test_inherits_from_the_nearest_green_run_when_nothing_under_the_filter_changed(monkeypatch):
    fake_inherit(
        monkeypatch,
        changed=["scripts/telegram/studio_text.py", "docker/build/docker-compose.yaml", "tests/unit/scripts/x.py"],
        donor_runs=[push_ci(gate.RUN_TESTS)],
    )
    assert gate.inherited_run_tests(TRIAL_SHA) == DONOR_SHA


@pytest.mark.parametrize(
    ("changed", "donor_runs", "depth_runs"),
    [
        (["src/rob_box_voice/rob_box_voice/stt_node.py"], [push_ci("G: Run Tests")], None),
        (["scripts/ci/gen_build_matrix.py"], [push_ci("G: Run Tests")], None),
        (["docs/a.md"], [push_ci("G: Run Tests", conclusion="failure")], None),
        (["docs/a.md"], [push_ci("G: Run Tests", status="in_progress", conclusion="")], None),
        (["docs/a.md"], [push_ci("G: Run Tests")], [push_ci("G: Run Tests", conclusion="failure")]),
    ],
    ids=["src-changed", "ci-script-changed", "donor-red", "donor-running", "nearer-run-red"],
)
def test_no_inheritance_over_relevant_changes_or_a_red_run(monkeypatch, changed, donor_runs, depth_runs):
    fake_inherit(monkeypatch, changed=changed, donor_runs=donor_runs, depth_runs=depth_runs)
    assert gate.inherited_run_tests(TRIAL_SHA) is None


def test_no_inheritance_for_a_filter_this_parser_does_not_trust(monkeypatch):
    fake_inherit(
        monkeypatch,
        changed=["docs/a.md"],
        donor_runs=[push_ci("G: Run Tests")],
        workflow="on:\n  push:\n    paths:\n      - 'src/**'\n      - '!src/skip/**'\n",
    )
    assert gate.inherited_run_tests(TRIAL_SHA) is None


def test_push_paths_reads_the_real_lint_filter():
    workflow = (REPO_ROOT / ".github" / "workflows" / "G-Lint Code.yml").read_text(encoding="utf-8")
    paths = gate.push_paths(workflow)
    assert "**.py" in paths and "**/Dockerfile" in paths
    assert not any(gate.path_matches("docs/runbooks/lyrical-first-trial.md", pattern) for pattern in paths)
    assert any(gate.path_matches("scripts/robot_dev/deploy_gate.py", pattern) for pattern in paths)


def fake_lint_inherit(monkeypatch, changed):
    workflow = (REPO_ROOT / ".github" / "workflows" / "G-Lint Code.yml").read_text(encoding="utf-8")

    def fake_git(op, *args):
        if op == "show":
            assert args == (f"{TRIAL_SHA}:.github/workflows/G-Lint Code.yml",)
            return workflow
        if op == "rev-list":
            assert args[0] == "--first-parent" and args[-1] == TRIAL_SHA
            return "\n".join([TRIAL_SHA, DONOR_SHA]) + "\n"
        assert op == "diff" and args[-2:] == (DONOR_SHA, TRIAL_SHA), (op, args)
        return "\n".join(changed) + "\n"

    def fake_gh(args):
        assert args[args.index("--workflow") + 1] == gate.LINT
        assert args[args.index("--branch") + 1] == "develop"
        assert args[args.index("--commit") + 1] == DONOR_SHA
        return [push_ci(gate.LINT)]

    monkeypatch.setattr(gate, "git", fake_git)
    monkeypatch.setattr(gate, "gh_json", fake_gh)


def test_lint_inherits_when_only_a_document_changed(monkeypatch):
    """Набор №8 (22.12.2026): коммит сборки правил один runbook — «G: Lint Code» по фильтру путей не шёл."""
    fake_lint_inherit(monkeypatch, ["docs/runbooks/lyrical-first-trial.md"])
    assert gate.inherited_check(gate.LINT, TRIAL_SHA, "develop") == DONOR_SHA


def test_lint_does_not_inherit_over_a_python_change(monkeypatch):
    fake_lint_inherit(monkeypatch, ["docs/a.md", "scripts/robot_dev/deploy_gate.py"])
    assert gate.inherited_check(gate.LINT, TRIAL_SHA, "develop") is None


def test_no_inheritance_for_a_check_without_a_known_workflow():
    assert gate.inherited_check("G: Something Else", TRIAL_SHA, "develop") is None


def test_trial_gate_takes_the_inherited_lint_verdict_when_lint_never_ran(monkeypatch, capsys):
    monkeypatch.setattr(gate, "inherited_check", lambda name, built, branch: DONOR_SHA if name == gate.LINT else None)
    monkeypatch.setattr(gate, "check_trial_checkout", lambda built, problems, frozen, source, switched: None)

    def gh_json(args):
        if args[:2] == ["run", "view"]:
            return build_record()
        return runs

    monkeypatch.setattr(gate, "gh_json", gh_json)
    runs = [push_ci("G: Run Tests")]
    problems = []
    gate.check_trial(123, problems, None)
    assert problems == []
    assert f"G: Lint Code: на {TRIAL_SHA[:9]} не запускался" in capsys.readouterr().out

    runs = [push_ci("G: Run Tests"), push_ci("G: Lint Code", conclusion="failure")]
    problems = []
    gate.check_trial(123, problems, None)
    assert problems, "красный «G: Lint Code» на самом коммите сборки наследованием не закрывается"


def test_trial_gate_takes_the_inherited_verdict_only_when_tests_never_ran(monkeypatch, capsys):
    monkeypatch.setattr(gate, "inherited_run_tests", lambda built, branch: DONOR_SHA)
    monkeypatch.setattr(gate, "check_trial_checkout", lambda built, problems, frozen, source, switched: None)

    def gh_json(args):
        if args[:2] == ["run", "view"]:
            return build_record()
        return runs

    monkeypatch.setattr(gate, "gh_json", gh_json)
    runs = [push_ci("G: Lint Code")]
    problems = []
    gate.check_trial(123, problems, None)
    assert problems == []
    assert f"вердикт {DONOR_SHA[:9]}" in capsys.readouterr().out

    runs = [push_ci("G: Lint Code"), push_ci("G: Run Tests", conclusion="failure")]
    problems = []
    gate.check_trial(123, problems, None)
    assert problems, "красный прогон на самом коммите сборки наследованием не закрывается"
