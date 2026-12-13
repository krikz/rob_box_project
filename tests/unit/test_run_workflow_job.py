"""scripts/ci/run_workflow_job.py — локальный прогон `run:`-шагов workflow.

Главное свойство: раннер НЕ выдаёт пропущенное за пройденное (AGENTS.md —
«честный FAIL лучше красивого PASS»): `uses:`, `${{ }}`, Install-шаги
печатаются как SKIP, упавший шаг без continue-on-error — FAIL и exit 1.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
RUNNER = REPO_ROOT / "scripts" / "ci" / "run_workflow_job.py"

WORKFLOW = """
name: demo
env:
  WF_VAR: from-workflow
jobs:
  hosted:
    runs-on: ubuntu-latest
    env:
      JOB_VAR: from-job
    steps:
      - uses: actions/checkout@v7
      - name: Install tools
        run: echo SHOULD-NOT-RUN > "$MARK_DIR/install"
      - name: Env layering
        env:
          STEP_VAR: from-step
        run: echo "$WF_VAR $JOB_VAR $STEP_VAR" > "$MARK_DIR/env"
      - name: Working directory
        working-directory: scripts
        run: basename "$PWD" > "$MARK_DIR/cwd"
      - name: Github expression
        run: echo "${{ github.sha }}" > "$MARK_DIR/expr"
      - name: Soft failure
        run: exit 3
        continue-on-error: true
      - name: Pipefail like GitHub
        run: false | true
  robot:
    runs-on: [self-hosted, rob-box]
    steps:
      - run: echo SHOULD-NOT-RUN > "$MARK_DIR/robot"
"""


def _runner():
    spec = importlib.util.spec_from_file_location("run_workflow_job", RUNNER)
    mod = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(mod)
    return mod


def _run(tmp_path, monkeypatch, capsys, *extra):
    wf = tmp_path / "demo.yml"
    wf.write_text(WORKFLOW, encoding="utf-8")
    marks = tmp_path / "marks"
    marks.mkdir()
    monkeypatch.setenv("MARK_DIR", str(marks))
    rc = _runner().main([str(wf), *extra])
    return rc, marks, capsys.readouterr().out


def test_runs_run_steps_with_github_semantics(tmp_path, monkeypatch, capsys):
    rc, marks, out = _run(tmp_path, monkeypatch, capsys)
    # pipefail: `false | true` обязан упасть, как у GitHub (bash -eo pipefail).
    assert rc == 1, out
    assert "FAIL hosted › Pipefail like GitHub" in out
    assert (marks / "env").read_text().split() == [
        "from-workflow",
        "from-job",
        "from-step",
    ]
    assert (marks / "cwd").read_text().strip() == "scripts"
    assert "WARN hosted › Soft failure" in out


def test_never_reports_skipped_steps_as_passed(tmp_path, monkeypatch, capsys):
    rc, marks, out = _run(tmp_path, monkeypatch, capsys, "--skip", "Pipefail")
    assert rc == 0, out
    assert not (marks / "install").exists()
    assert not (marks / "expr").exists()
    assert "SKIP hosted › actions/checkout@v7" in out
    assert "SKIP hosted › Install tools" in out
    assert "SKIP hosted › Github expression" in out


def test_self_hosted_jobs_are_not_run_by_default(tmp_path, monkeypatch, capsys):
    _rc, marks, out = _run(tmp_path, monkeypatch, capsys)
    assert not (marks / "robot").exists()
    assert "robot" not in out.split("job'ы:")[1].splitlines()[0]


def test_with_install_runs_install_steps(tmp_path, monkeypatch, capsys):
    _run(tmp_path, monkeypatch, capsys, "--with-install", "--step", "Install")
    assert (tmp_path / "marks" / "install").exists()


def test_real_lint_workflow_resolves_and_plans(capsys):
    """Смоук на настоящем G-Lint Code: находится по имени, dry-run не падает."""
    assert _runner().main(["G-Lint Code", "--dry-run"]) == 0
    out = capsys.readouterr().out
    assert "python-lint" in out and "PLAN" in out


# ── strategy.matrix: job идёт по разу на каждое сочетание ─────────────────────────────────────

MATRIX_WORKFLOW = """
name: matrix-demo
jobs:
  shards:
    runs-on: ubuntu-latest
    strategy:
      fail-fast: false
      matrix:
        shard: [1, 2, 3]
        mode: [a, b]
    steps:
      - uses: actions/checkout@v7
      - name: part ${{ matrix.shard }} of 3
        env:
          SHARD: ${{ matrix.shard }}
          MODE: ${{ matrix.mode }}
        run: |
          echo "$SHARD-$MODE body=${{ matrix.shard }}" >> "$MARK_DIR/shards"
          [ "$SHARD-$MODE" != "$FAIL_ON" ]
      - name: other context
        env:
          SHA: ${{ github.sha }}
        run: echo SHOULD-NOT-RUN > "$MARK_DIR/github"
  included:
    runs-on: ubuntu-latest
    strategy:
      matrix:
        os: [x]
        include:
          - os: x
            extra: y
    steps:
      - name: with include
        env:
          OS: ${{ matrix.os }}
        run: echo SHOULD-NOT-RUN > "$MARK_DIR/include"
  expression:
    runs-on: ubuntu-latest
    strategy:
      matrix: ${{ fromJson(needs.plan.outputs.matrix) }}
    steps:
      - name: from expression
        env:
          X: ${{ matrix.x }}
        run: echo SHOULD-NOT-RUN > "$MARK_DIR/expression"
"""


def _run_matrix(tmp_path, monkeypatch, capsys, *extra, fail_on=""):
    wf = tmp_path / "matrix.yml"
    wf.write_text(MATRIX_WORKFLOW, encoding="utf-8")
    marks = tmp_path / "marks"
    marks.mkdir()
    monkeypatch.setenv("MARK_DIR", str(marks))
    monkeypatch.setenv("FAIL_ON", fail_on)
    rc = _runner().main([str(wf), *extra])
    return rc, marks, capsys.readouterr().out


def test_matrix_job_runs_once_per_combination_with_values_substituted(
    tmp_path, monkeypatch, capsys
):
    """До этой правки шаг с `env: SHARD: ${{ matrix.shard }}` шёл в SKIP: каталог tests/unit локально не запускался."""
    rc, marks, out = _run_matrix(tmp_path, monkeypatch, capsys, "-j", "shards")
    assert rc == 0, out
    assert (marks / "shards").read_text().split("\n")[:-1] == [
        "1-a body=1",
        "1-b body=1",
        "2-a body=2",
        "2-b body=2",
        "3-a body=3",
        "3-b body=3",
    ]
    assert "matrix: 6 сочетаний" in out
    assert "PASS shards[shard=2,mode=b] › part 2 of 3" in out
    # Чужой контекст в том же job по-прежнему SKIP, на каждом сочетании, и не выдаётся за пройденное.
    assert not (marks / "github").exists()
    assert (
        out.count("SKIP shards[shard=") == 12
    )  # checkout и шаг с github.sha, по шесть раз


def test_matrix_failure_names_the_combination_and_does_not_hide_the_rest(
    tmp_path, monkeypatch, capsys
):
    rc, marks, out = _run_matrix(
        tmp_path, monkeypatch, capsys, "-j", "shards", fail_on="2-a"
    )
    assert rc == 1, out
    assert "FAIL shards[shard=2,mode=a] › part 2 of 3" in out
    assert (
        len((marks / "shards").read_text().splitlines()) == 6
    ), "остальные сочетания идут, как при fail-fast: false"
    assert out.count("PASS shards[") == 5


def test_matrix_fail_fast_stops_at_the_first_failed_combination(
    tmp_path, monkeypatch, capsys
):
    rc, marks, out = _run_matrix(
        tmp_path, monkeypatch, capsys, "-j", "shards", "--fail-fast", fail_on="2-a"
    )
    assert rc == 1, out
    assert (marks / "shards").read_text().splitlines() == [
        "1-a body=1",
        "1-b body=1",
        "2-a body=2",
    ]


def test_matrix_with_include_or_from_expression_is_not_expanded(
    tmp_path, monkeypatch, capsys
):
    """Набор сочетаний там считает GitHub по своим правилам: раннер их не угадывает, шаги остаются SKIP."""
    rc, marks, out = _run_matrix(
        tmp_path, monkeypatch, capsys, "-j", "included", "-j", "expression"
    )
    assert rc == 0, out
    assert not (marks / "include").exists() and not (marks / "expression").exists()
    assert "SKIP included › with include" in out
    assert "SKIP expression › from expression" in out


def test_real_lint_workflow_plans_every_shard_of_the_unit_tree(capsys):
    """Каталог tests/unit в G-Lint Code идёт долями по matrix: локальный прогон обязан запускать каждую долю."""
    assert (
        _runner().main(
            [
                "G-Lint Code",
                "-j",
                "unit-tree-tests",
                "--dry-run",
                "--step",
                "tests/unit offline tests",
            ]
        )
        == 0
    )
    out = capsys.readouterr().out
    planned = [
        line
        for line in out.splitlines()
        if line.strip().startswith("PLAN unit-tree-tests[shard=")
    ]
    assert len(planned) == 4, out
    for number in (1, 2, 3, 4):
        assert (
            f"PLAN unit-tree-tests[shard={number}] › tests/unit offline tests (ADR-0057 class), доля {number} из 4"
            in out
        )
    assert "SKIP" not in out, out
