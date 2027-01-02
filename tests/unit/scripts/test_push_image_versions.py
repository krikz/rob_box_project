"""Regression tests for ``scripts/ci/push-image-versions.sh``.

The script is the race-safety guard for ``L: Build Main/Vision Pi Services``
(issue #1388).  Two build jobs run in parallel and each finishes with
``git commit`` + ``git push origin HEAD:<branch>`` on the same branch.  The
previous shell-snippet only printed a warning when the push lost the race,
which produced the symptom documented in #1388:  the local commit is created
but the remote ``develop`` keeps the old ``.image-versions``.

The new helper wraps the push in a ``pull --rebase`` + retry loop and
**fails the job** on a non-recoverable push failure.  These tests pin the
contract:

* a successful first push exits 0 and prints the success line;
* a non-fast-forward race (one remote commit ahead, unrelated) is recovered
  via rebase and the push succeeds without losing the local commit;
* a non-fast-forward race with conflicting content (the real-world symptom)
  is also recovered because the build commits edit different sed lines of
  the versions file — the rebase produces a clean merge;
* a push that keeps failing after every attempt exits non-zero so the job
  can fail loudly (the acceptance criterion: «Если push fail — job должен
  fail с явной ошибкой»);
* a fatal rebase (true content conflict that is NOT auto-resolvable) is
  reported and the helper aborts instead of leaving a half-rebased state.

Implementation uses real ``git`` invocations in a throwaway working tree,
so the tests cover the actual shell + git interaction rather than a mock.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import textwrap
import time
import uuid
from pathlib import Path

import pytest


REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT = REPO_ROOT / "scripts" / "ci" / "push-image-versions.sh"


def _git(cwd: Path, *args: str, check: bool = True) -> str:
    """Run a git command, returning combined output.  Default: check=True."""
    proc = subprocess.run(
        ("git", *args),
        cwd=cwd,
        capture_output=True,
        text=True,
        env={**os.environ, "GIT_TERMINAL_PROMPT": "0"},
    )
    if check and proc.returncode != 0:
        raise AssertionError(
            f"git {' '.join(args)} failed (rc={proc.returncode})\n"
            f"stdout:\n{proc.stdout}\nstderr:\n{proc.stderr}"
        )
    return (proc.stdout + proc.stderr).strip()


def _run(cwd: Path, *args: str, check: bool = True) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        args,
        cwd=cwd,
        capture_output=True,
        text=True,
        env={**os.environ, "PATH": os.environ["PATH"]},
    )


# --------------------------------------------------------------------------- #
# Fixtures
# --------------------------------------------------------------------------- #


@pytest.fixture()
def dual_clone(tmp_path: Path) -> tuple[Path, Path]:
    """Spin up two clones of a tiny repo and wire them up as origin/local.

    Returns ``(work, origin)`` — ``work`` is the build-runner checkout (where
    the push script runs) and ``origin`` is a bare remote the script will
    push into.  Both branches (``develop`` and ``feature``) point at the
    same initial commit, mirroring a clean build run.
    """
    work = tmp_path / "work"
    origin = tmp_path / "origin.git"
    origin.mkdir()
    _git(origin, "init", "--bare", "--initial-branch=develop")

    seed = tmp_path / "seed"
    seed.mkdir()
    _git(seed, "init", "--initial-branch=develop")
    _git(seed, "config", "user.email", "ci@rob-box.local")
    _git(seed, "config", "user.name", "Rob Box CI")
    (seed / "README.md").write_text("# seed\n")
    _git(seed, "add", "README.md")
    _git(seed, "commit", "--message=init")
    _git(seed, "remote", "add", "origin", str(origin))
    _git(seed, "push", "-u", "origin", "develop")

    work_parent = work.parent
    work_parent.mkdir(parents=True, exist_ok=True)
    _git(work_parent, "clone", str(origin), str(work), "--branch=develop")
    _git(work, "config", "user.email", "ci@rob-box.local")
    _git(work, "config", "user.name", "Rob Box CI")
    # Caller decides which branch to operate on — the most common case in
    # the failing job is a one-off feature branch (e.g. ``develop`` itself
    # or a per-service helper branch).
    return work, origin


def _commit_and_stage(work: Path, file: Path, contents: str) -> None:
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_text(contents)
    _git(work, "add", str(file.relative_to(work)))


def _spawn_rival(tmp_path: Path, origin: Path) -> Path:
    """Create a second clone that tracks ``origin`` but is *not* on
    ``feature/race`` yet.  Callers push the rival commit from this clone.
    """
    other = tmp_path / "other"
    _git(tmp_path, "clone", str(origin), str(other), "--branch=develop")
    _git(other, "config", "user.email", "ci@rob-box.local")
    _git(other, "config", "user.name", "Rob Box CI")
    return other


# --------------------------------------------------------------------------- #
# 1. Happy path: clean rebase, first push succeeds.
# --------------------------------------------------------------------------- #


def test_successful_first_push_exits_zero(dual_clone: tuple[Path, Path]) -> None:
    work, _origin = dual_clone
    _git(work, "checkout", "-b", "feature/race")
    versions = work / "docker" / "vision" / ".image-versions.dev"
    _commit_and_stage(
        work,
        versions,
        textwrap.dedent(
            """\
            OAK_D_TAG=dev-c7232b32
            VOICE_ASSISTANT_TAG=dev-c7232b32
            """
        ),
    )
    _git(work, "commit", "--message=ci: vision SHA tags → dev-c7232b32 [skip ci]")

    result = _run(work, "bash", str(SCRIPT), "feature/race", "vision")

    assert result.returncode == 0, result.stdout + result.stderr
    assert "pushed" in result.stdout
    assert "to origin/feature/race" in result.stdout


# --------------------------------------------------------------------------- #
# 2. Race recovery: the other build job has pushed a sibling commit first.
#    The pull --rebase must replay our commit on top and the next push must
#    succeed.  We assert that BOTH commits survive on the remote.
# --------------------------------------------------------------------------- #


def test_recovers_from_non_fast_forward_via_rebase(
    dual_clone: tuple[Path, Path], tmp_path: Path
) -> None:
    work, origin = dual_clone
    versions = work / "docker" / "vision" / ".image-versions.dev"
    _commit_and_stage(work, versions, "OAK_D_TAG=dev-c7232b32\n")
    _git(work, "commit", "--message=ci: vision SHA tags → dev-c7232b32 [skip ci]")

    # Simulate a parallel build: push an unrelated, non-conflicting commit
    # straight onto the remote feature branch from outside ``work``.
    other = _spawn_rival(tmp_path, origin)
    _git(other, "checkout", "-b", "feature/race")
    (other / "README.md").write_text("# seed\n\nmore notes from main job\n")
    _git(other, "add", "README.md")
    _git(other, "commit", "--message=ci: main SHA tags → dev-c7232b32 [skip ci]")
    _git(other, "push", "origin", "HEAD:feature/race", check=False)

    # Now run the script from the still-out-of-date checkout.
    result = _run(work, "bash", str(SCRIPT), "feature/race", "vision")

    assert result.returncode == 0, result.stdout + result.stderr
    assert "pushed" in result.stdout

    # Both commits live on the remote branch — neither was lost.
    log = _git(origin, "log", "feature/race", "--pretty=%s")
    assert "main SHA tags" in log
    assert "vision SHA tags" in log


# --------------------------------------------------------------------------- #
# 3. Realistic race: the two builds edit different sed keys in the same
#    versions file, so a simple rebase produces a clean merge.  This is the
#    failure mode observed in run #32148650895 (issue #1388).
# --------------------------------------------------------------------------- #


def test_recovers_from_overlapping_race_in_same_branch(
    dual_clone: tuple[Path, Path], tmp_path: Path
) -> None:
    """The real CI race: vision and main edit DIFFERENT files on the SAME branch.

    ``L: Build Vision Pi Services`` writes
    ``docker/vision/.image-versions.dev`` and ``L: Build Main Pi Services``
    writes ``docker/main/.image-versions.dev``; both jobs then push the
    same branch (``develop``).  When the worker falls behind, the rebase
    must replay its commit without touching the sibling file.
    """
    work, origin = dual_clone

    # Both clones start from a shared ``develop`` that already has both
    # versions files in their previous-round state.
    (work / "docker" / "vision").mkdir(parents=True, exist_ok=True)
    (work / "docker" / "vision" / ".image-versions.dev").write_text(
        "VOICE_ASSISTANT_TAG=dev-old\n"
    )
    (work / "docker" / "main").mkdir(parents=True, exist_ok=True)
    (work / "docker" / "main" / ".image-versions.dev").write_text(
        "TWIST_MUX_TAG=dev-old\n"
    )
    _git(work, "add", "docker/vision/.image-versions.dev")
    _git(work, "add", "docker/main/.image-versions.dev")
    _git(work, "commit", "--message=ci(seed): baseline image-versions")
    _git(work, "push", "origin", "develop")

    # Vision job rewrites its file and commits on the branch.
    _git(work, "checkout", "develop")
    _git(work, "checkout", "-b", "feature/race")
    (work / "docker" / "vision" / ".image-versions.dev").write_text(
        "VOICE_ASSISTANT_TAG=dev-c7232b32\n"
    )
    _git(work, "add", "docker/vision/.image-versions.dev")
    _git(work, "commit", "--message=ci: vision SHA tags → dev-c7232b32 [skip ci]")

    # Main job (rival clone) rewrites its OWN file and pushes first.
    other = _spawn_rival(tmp_path, origin)
    _git(other, "checkout", "-b", "feature/race")
    (other / "docker" / "main" / ".image-versions.dev").write_text(
        "TWIST_MUX_TAG=dev-c7232b32\n"
    )
    _git(other, "add", "docker/main/.image-versions.dev")
    _git(other, "commit", "--message=ci: main SHA tags → dev-c7232b32 [skip ci]")
    _git(other, "push", "origin", "HEAD:feature/race", check=False)

    # Vision job retries via the new helper.
    result = _run(work, "bash", str(SCRIPT), "feature/race", "vision")

    assert result.returncode == 0, result.stdout + result.stderr
    # BOTH files landed on the remote — neither build lost its commit.
    vision_final = _git(origin, "show", "feature/race:docker/vision/.image-versions.dev")
    main_final = _git(origin, "show", "feature/race:docker/main/.image-versions.dev")
    assert "VOICE_ASSISTANT_TAG=dev-c7232b32" in vision_final
    assert "TWIST_MUX_TAG=dev-c7232b32" in main_final


# --------------------------------------------------------------------------- #
# 4. Persistent push failure: the helper must exit non-zero and emit a
#    visible error so the workflow surfaces it instead of silently
#    swallowing the lost image-versions commit.
# --------------------------------------------------------------------------- #


def test_persistent_push_failure_exits_nonzero(
    dual_clone: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    work, _origin = dual_clone
    _git(work, "checkout", "-b", "feature/race")
    versions = work / "docker" / "vision" / ".image-versions.dev"
    _commit_and_stage(work, versions, "OAK_D_TAG=dev-c7232b32\n")
    _git(work, "commit", "--message=ci: vision SHA tags → dev-c7232b32 [skip ci]")

    # Sabotage: replace ``git`` in PATH with a wrapper that simulates a
    # non-recoverable push failure (push exits non-zero, everything else
    # delegates to the real git).  We also speed up the retry delay so the
    # test stays fast.
    real_git = shutil.which("git")
    assert real_git is not None
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    wrapper = bin_dir / "git"
    wrapper.write_text(
        textwrap.dedent(
            f"""\
            #!/usr/bin/env bash
            # Wrapper that breaks ``git push`` only.
            if [ "${{1:-}}" = "push" ]; then
              echo 'remote: permission denied' >&2
              exit 1
            fi
            exec {real_git} "$@"
            """
        )
    )
    wrapper.chmod(0o755)
    new_path = str(bin_dir) + os.pathsep + os.environ["PATH"]
    monkeypatch.setenv("PATH", new_path)
    monkeypatch.setenv("IMAGE_VERSIONS_PUSH_ATTEMPTS", "2")
    monkeypatch.setenv("IMAGE_VERSIONS_PUSH_RETRY_DELAY", "0")

    result = _run(work, "bash", str(SCRIPT), "feature/race", "vision")

    assert result.returncode != 0
    assert "failed" in (result.stdout + result.stderr).lower()
    # Local commit must still exist (the runner's view is correct) — the
    # contract is to fail loudly, not to undo the work.
    assert "dev-c7232b32" in _git(work, "log", "-1", "--pretty=%B")


# --------------------------------------------------------------------------- #
# 5. Fatal rebase: an actual text conflict (NOT a same-line edit) cannot
#    be auto-resolved by ``git pull --rebase`` and must surface.  This pins
#    the abort path so we never silently drop a build's commit on the floor
#    when a real conflict lands.
# --------------------------------------------------------------------------- #


def test_unresolvable_rebase_fails_loudly(
    dual_clone: tuple[Path, Path], tmp_path: Path
) -> None:
    work, origin = dual_clone
    versions = work / "docker" / "vision" / ".image-versions.dev"
    _commit_and_stage(work, versions, "OAK_D_TAG=dev-c7232b32\n")
    _git(work, "commit", "--message=ci: vision SHA tags → dev-c7232b32 [skip ci]")

    # Force a conflict on the same line: remote changes the line to a
    # different SHA, so rebase will halt with a conflict.
    other = _spawn_rival(tmp_path, origin)
    _git(other, "checkout", "-b", "feature/race")
    _commit_and_stage(other, other / "README.md", "# seed\n\n# main-build override\n")
    _git(other, "commit", "--message=ci: main override [skip ci]", "--", "README.md")
    _git(other, "push", "origin", "HEAD:feature/race", check=False)

    # Tweak the worker's local commit so it CONFLICTS with the same line
    # in README.md.
    (work / "README.md").write_text("# seed\n\n# vision-build override\n")
    _git(work, "add", "README.md")
    # Amend the previous commit to make the line conflict.
    _git(work, "commit", "--amend", "--no-edit", "--", "README.md")

    result = _run(work, "bash", str(SCRIPT), "feature/race", "vision")

    # Acceptance: the helper must fail loudly and must NOT leave the
    # runner in a half-rebased state.
    assert result.returncode != 0
    assert "rebase" in (result.stdout + result.stderr).lower()

    # ``git status`` should not show a rebase-in-progress (we abort it).
    status = _git(work, "status", "--porcelain")
    assert "REBASE" not in _run(
        work.parent, "bash", "-c", f"cd {work} && git status"
    ).stdout


# --------------------------------------------------------------------------- #
# 5б. Сеть пропала посреди rebase (прогон 53097542395, 01.01.2027). Чекаут раннера неполный, недостающие файлы rebase
#     докачивает сам и умирает - бывает, что уже на чужом коммите. Это не конфликт: попытку повторяют, свой коммит цел.
# --------------------------------------------------------------------------- #


def _git_dying_in_rebase(tmp_path: Path, times: int) -> Path:
    """Обёртка ``git``: первые ``times`` rebase переходят на чужой коммит и умирают, как без сети."""
    real_git = shutil.which("git")
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    wrapper = bin_dir / "git"
    wrapper.write_text(
        textwrap.dedent(
            f"""\
            #!/usr/bin/env bash
            if [ "${{1:-}}" = "rebase" ] && [ "${{2#origin/}}" != "${{2:-}}" ]; then
              echo x >> "{tmp_path}/died"
              if [ "$(wc -l < "{tmp_path}/died")" -le {times} ]; then
                {real_git} checkout --quiet --detach "$2"
                echo 'fatal: could not fetch ca01502fc20f from promisor remote' >&2
                exit 128
              fi
            fi
            exec {real_git} "$@"
            """
        )
    )
    wrapper.chmod(0o755)
    return bin_dir


@pytest.mark.parametrize("times, code", [(1, 0), (9, 1)])
def test_network_lost_inside_the_rebase_is_tried_again(
    dual_clone: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch, times: int, code: int
) -> None:
    work, origin = dual_clone
    versions = work / "docker" / "sound" / ".image-versions.dev"
    _commit_and_stage(work, versions, "VOICE_ASSISTANT_TAG=dev-330daa4\n")
    _git(work, "commit", "--message=ci: sound SHA tags → dev-330daa4 [skip ci]")
    other = _spawn_rival(tmp_path, origin)
    _commit_and_stage(other, other / "docker" / "main" / ".image-versions.dev", "NAV2_TAG=dev-330daa4\n")
    _git(other, "commit", "--message=ci: main SHA tags → dev-330daa4 [skip ci]")
    _git(other, "push", "origin", "HEAD:develop")

    monkeypatch.setenv("PATH", str(_git_dying_in_rebase(tmp_path, times)) + os.pathsep + os.environ["PATH"])
    monkeypatch.setenv("IMAGE_VERSIONS_PUSH_ATTEMPTS", "3")
    monkeypatch.setenv("IMAGE_VERSIONS_PUSH_RETRY_DELAY", "0")
    result = _run(work, "bash", str(SCRIPT), "develop", "sound", "VOICE_ASSISTANT_TAG")

    assert result.returncode == code, result.stdout + result.stderr
    log = _git(origin, "log", "develop", "--pretty=%s")
    assert "main SHA tags" in log and ("sound SHA tags" in log) == (code == 0), "или записано, или честный отказ"
    assert "sound SHA tags" in _git(work, "log", "-1", "--pretty=%s"), "свой коммит не потерян"


# --------------------------------------------------------------------------- #
# 6. Argument validation: bad inputs must fail fast, before touching git.
# --------------------------------------------------------------------------- #


def test_rejects_missing_branch(dual_clone: tuple[Path, Path]) -> None:
    work, _origin = dual_clone
    result = _run(work, "bash", str(SCRIPT))
    assert result.returncode != 0
    assert "usage" in (result.stderr + result.stdout).lower()


def test_rejects_non_integer_attempts(
    dual_clone: tuple[Path, Path], monkeypatch: pytest.MonkeyPatch
) -> None:
    work, _origin = dual_clone
    monkeypatch.setenv("IMAGE_VERSIONS_PUSH_ATTEMPTS", "lots")
    result = _run(work, "bash", str(SCRIPT), "feature/race")
    assert result.returncode != 0
    assert "IMAGE_VERSIONS_PUSH_ATTEMPTS" in (result.stderr + result.stdout)


# --------------------------------------------------------------------------- #
# 7. The script is executable and uses bash, not sh — required by callers
#    that rely on ``set -euo pipefail`` semantics and arrays.
# --------------------------------------------------------------------------- #


def test_script_is_executable_and_targets_bash() -> None:
    import stat

    mode = SCRIPT.stat().st_mode
    assert mode & stat.S_IXUSR, "push-image-versions.sh must be executable for the runner"

    first_line = SCRIPT.read_text().splitlines()[0]
    assert first_line.startswith("#!/usr/bin/env bash"), first_line


# --------------------------------------------------------------------------- #
# 8. Any branch name works as the target: the script does not assume
#    ``develop`` (a per-service branch name is used below as the example).
# --------------------------------------------------------------------------- #


def test_same_file_tag_race_keeps_both_sides(
    dual_clone: tuple[Path, Path], tmp_path: Path
) -> None:
    """Гонка run 44404978409: main и sound правят один файл, разделитель двигается.

    Rebase без помощи конфликтует. Скрипт берёт свежую ветку и переписывает
    только свои *_TAG; чужой тег и строка-разделитель остаются.
    """
    work, origin = dual_clone
    versions = work / "docker" / "sound" / ".image-versions.dev"
    versions.parent.mkdir(parents=True, exist_ok=True)
    versions.write_text(
        "VOICE_ASSISTANT_TAG=dev-old\n"
        "QUEST_TAG=dev-old\n"
        "# separator: main below, sound above\n"
        "PERCEPTION_TAG=dev-old\n"
    )
    _git(work, "add", "docker/sound/.image-versions.dev")
    _git(work, "commit", "--message=ci(seed): baseline sound pins")
    _git(work, "push", "origin", "develop")

    versions.write_text(
        "VOICE_ASSISTANT_TAG=dev-sound\n"
        "QUEST_TAG=dev-sound\n"
        "# separator: main below, sound above\n"
        "PERCEPTION_TAG=dev-old\n"
    )
    _git(work, "add", "docker/sound/.image-versions.dev")
    _git(work, "commit", "--message=ci: sound SHA tags → dev-sound [skip ci]")

    other = _spawn_rival(tmp_path, origin)
    (other / "docker" / "sound" / ".image-versions.dev").write_text(
        "VOICE_ASSISTANT_TAG=dev-old\n"
        "QUEST_TAG=dev-old\n"
        "# separator moved by the main build\n"
        "PERCEPTION_TAG=dev-main\n"
    )
    _git(other, "add", "docker/sound/.image-versions.dev")
    _git(other, "commit", "--message=ci: main SHA tags → dev-main [skip ci]")
    _git(other, "push", "origin", "HEAD:develop")

    result = _run(
        work,
        "bash",
        str(SCRIPT),
        "develop",
        "sound",
        "VOICE_ASSISTANT_TAG",
        "QUEST_TAG",
    )

    assert result.returncode == 0, result.stdout + result.stderr
    final = _git(origin, "show", "develop:docker/sound/.image-versions.dev")
    assert "VOICE_ASSISTANT_TAG=dev-sound" in final
    assert "QUEST_TAG=dev-sound" in final
    assert "PERCEPTION_TAG=dev-main" in final
    assert "# separator moved by the main build" in final
    assert "<<<<<<<" not in final
    status = _run(work, "git", "status")
    assert "rebase" not in status.stdout.lower()


def test_conflict_outside_versions_file_fails_closed(
    dual_clone: tuple[Path, Path], tmp_path: Path
) -> None:
    """Конфликт не в .image-versions.* не затираем: abort и ненулевой код."""
    work, origin = dual_clone
    versions = work / "docker" / "sound" / ".image-versions.dev"
    versions.parent.mkdir(parents=True, exist_ok=True)
    versions.write_text("VOICE_ASSISTANT_TAG=dev-old\n")
    (work / "README.md").write_text("# seed\nshared line\n")
    _git(work, "add", "docker/sound/.image-versions.dev", "README.md")
    _git(work, "commit", "--message=ci(seed): baseline")
    _git(work, "push", "origin", "develop")

    (work / "README.md").write_text("# seed\nsound line\n")
    _git(work, "add", "README.md")
    _git(work, "commit", "--message=ci: sound touches readme [skip ci]")

    other = _spawn_rival(tmp_path, origin)
    (other / "README.md").write_text("# seed\nmain line\n")
    _git(other, "add", "README.md")
    _git(other, "commit", "--message=ci: main touches readme [skip ci]")
    _git(other, "push", "origin", "HEAD:develop")

    result = _run(
        work, "bash", str(SCRIPT), "develop", "sound", "VOICE_ASSISTANT_TAG"
    )

    assert result.returncode != 0
    assert "rebase" in (result.stdout + result.stderr).lower()
    status = _run(work, "git", "status")
    assert "rebase" not in status.stdout.lower()
    remote = _git(origin, "show", "develop:README.md")
    assert "main line" in remote
    assert "sound line" not in remote


def test_supports_per_service_branch_names(dual_clone: tuple[Path, Path]) -> None:
    work, _origin = dual_clone
    _git(work, "checkout", "-b", "ci/image-versions-vision")
    versions = work / "docker" / "vision" / ".image-versions.dev"
    _commit_and_stage(work, versions, "OAK_D_TAG=dev-c7232b32\n")
    _git(work, "commit", "--message=ci: vision SHA tags → dev-c7232b32 [skip ci]")

    result = _run(work, "bash", str(SCRIPT), "ci/image-versions-vision", "vision")

    assert result.returncode == 0, result.stdout + result.stderr
    assert _git(_origin, "rev-parse", "--verify", "ci/image-versions-vision")


# --------------------------------------------------------------------------- #
# 9. Run 49479951454 (15.12.2026, attempt 1): the network cap killed
#    ``git pull --rebase`` in the middle of the rebase.  ``rebase-merge`` was
#    left without REBASE_HEAD, and the script took it for a line conflict.
#    Now the cap covers only ``fetch``; a timed-out fetch is a network failure
#    (retry, then fail), never a conflict, and leaves no rebase behind.
# --------------------------------------------------------------------------- #


def _slow_fetch_git(tmp_path: Path) -> Path:
    """A ``git`` on PATH whose ``fetch`` hangs; every other command is real git."""
    real_git = shutil.which("git")
    assert real_git is not None
    bin_dir = tmp_path / "slow-bin"
    bin_dir.mkdir()
    wrapper = bin_dir / "git"
    wrapper.write_text(
        textwrap.dedent(
            f"""\
            #!/usr/bin/env bash
            # exec: timeout's SIGTERM must reach the sleeping process itself.
            if [ "${{1:-}}" = "fetch" ]; then
              exec sleep 30
            fi
            exec {real_git} "$@"
            """
        )
    )
    wrapper.chmod(0o755)
    return bin_dir


def test_fetch_timeout_is_a_network_failure_not_a_conflict(
    dual_clone: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    work, origin = dual_clone
    versions = work / "docker" / "sound" / ".image-versions.dev"
    _commit_and_stage(work, versions, "VOICE_ASSISTANT_TAG=dev-sound\n")
    _git(work, "commit", "--message=ci: sound SHA tags → dev-sound [skip ci]")
    local_head = _git(work, "rev-parse", "HEAD")

    bin_dir = _slow_fetch_git(tmp_path)
    monkeypatch.setenv("PATH", str(bin_dir) + os.pathsep + os.environ["PATH"])
    monkeypatch.setenv("IMAGE_VERSIONS_GIT_TERMINAL_TIMEOUT", "1")
    monkeypatch.setenv("IMAGE_VERSIONS_PUSH_ATTEMPTS", "2")
    monkeypatch.setenv("IMAGE_VERSIONS_PUSH_RETRY_DELAY", "0")

    started = time.monotonic()
    result = _run(work, "bash", str(SCRIPT), "develop", "sound", "VOICE_ASSISTANT_TAG")
    elapsed = time.monotonic() - started

    output = result.stdout + result.stderr
    assert result.returncode != 0, output
    assert "git fetch origin develop failed (rc=124" in output
    assert "конфликт" not in output
    assert elapsed < 25, f"fetch must be cut by the 1 s cap, took {elapsed:.1f} s"
    # Nothing half-done is left behind, and the local tags commit survives.
    assert not (work / ".git" / "rebase-merge").exists()
    assert not (work / ".git" / "rebase-apply").exists()
    assert _git(work, "rev-parse", "HEAD") == local_head
    assert "dev-sound" not in _git(origin, "log", "develop", "--pretty=%s")


def test_stale_rebase_in_checkout_is_quit_without_losing_our_commit(
    dual_clone: tuple[Path, Path], tmp_path: Path
) -> None:
    """A runner checkout can keep ``rebase-merge`` from a job killed mid-rebase.

    The script must drop that state with ``git rebase --quit`` (not ``--abort``,
    which would move HEAD to the dead job's branch) and push our commit.
    """
    work, origin = dual_clone
    versions = work / "docker" / "sound" / ".image-versions.dev"
    _commit_and_stage(work, versions, "VOICE_ASSISTANT_TAG=dev-sound\n")
    _git(work, "commit", "--message=ci: sound SHA tags → dev-sound [skip ci]")

    other = _spawn_rival(tmp_path, origin)
    (other / "README.md").write_text("# seed\n\nmain build was here\n")
    _git(other, "add", "README.md")
    _git(other, "commit", "--message=ci: main SHA tags → dev-main [skip ci]")
    _git(other, "push", "origin", "HEAD:develop")

    # The leftover of a killed rebase: the state directory, no REBASE_HEAD.
    stale = work / ".git" / "rebase-merge"
    stale.mkdir()
    (stale / "head-name").write_text("refs/heads/some-dead-job\n")
    (stale / "onto").write_text(_git(work, "rev-parse", "HEAD~1") + "\n")
    (stale / "orig-head").write_text(_git(work, "rev-parse", "HEAD~1") + "\n")

    result = _run(work, "bash", str(SCRIPT), "develop", "sound", "VOICE_ASSISTANT_TAG")

    output = result.stdout + result.stderr
    assert result.returncode == 0, output
    assert "незаконченный rebase (rebase-merge)" in output
    assert not stale.exists()
    log = _git(origin, "log", "develop", "--pretty=%s")
    assert "sound SHA tags → dev-sound" in log
    assert "main SHA tags → dev-main" in log
    final = _git(origin, "show", "develop:docker/sound/.image-versions.dev")
    assert "VOICE_ASSISTANT_TAG=dev-sound" in final
