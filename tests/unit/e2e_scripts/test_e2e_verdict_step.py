# -*- coding: utf-8 -*-
"""ADR-0015: вердикт голосового прогона считает харнесс, workflow его только читает и называет причину словами.

Шаг «Verdict (ADR-0015)» исполняет bash; вместо ``ssh`` - заглушка, которая читает каталог прогона на месте.

Run:
    python -m pytest tests/unit/e2e_scripts/test_e2e_verdict_step.py -v -o addopts=""
"""

from __future__ import annotations

import json
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
WORKFLOW = (REPO_ROOT / ".github" / "workflows" / "L-E2E Voice Test.yml").read_text(encoding="utf-8")
HARNESS = (REPO_ROOT / "scripts" / "ci" / "e2e" / "e2e_voice_test.sh").read_text(encoding="utf-8")

# В CI эти программы обязаны быть: пропуск там означал бы, что шаг никто не проверяет.
MISSING = [name for name in ("bash", "jq") if shutil.which(name) is None]
needs_bash = pytest.mark.skipif(
    os.name != "posix" or (bool(MISSING) and "GITHUB_ACTIONS" not in os.environ), reason="нужны POSIX, bash и jq"
)


def _step() -> str:
    """Тело ``run:`` шага вердикта - как его исполнит раннер."""
    start = WORKFLOW.index("      - name: Verdict (ADR-0015)\n")
    run_at = WORKFLOW.index("        run: |\n", start) + len("        run: |\n")
    lines = []
    for line in WORKFLOW[run_at:].splitlines():
        if line.strip() and not line.startswith(" " * 10):
            break
        lines.append(line[10:])
    return "\n".join(lines) + "\n"


def _run(tmp_path: Path, verdict: str | None, summary: dict | None) -> subprocess.CompletedProcess:
    out_dir = tmp_path / "e2e_v2_77"
    out_dir.mkdir()
    if verdict is not None:
        (out_dir / "verdict.txt").write_text(verdict + "\n", encoding="utf-8")
    if summary is not None:
        (out_dir / "summary.json").write_text(json.dumps(summary), encoding="utf-8")
    binaries = tmp_path / "bin"
    binaries.mkdir()
    ssh = binaries / "ssh"
    ssh.write_text('#!/bin/bash\nexec bash -c "${@: -1}"\n', encoding="utf-8")
    ssh.chmod(0o755)
    step = _step().replace("/tmp/e2e_v2_${{ github.run_id }}", str(out_dir))
    return subprocess.run(
        ["bash", "-e", "-c", step],
        env={"PATH": f"{binaries}:{os.environ['PATH']}", "E2E_SSH": "-i key", "E2E_HOST": "katana.lan"},
        capture_output=True, text=True, timeout=60,
    )


@needs_bash
@pytest.mark.parametrize(
    ("verdict", "kind", "code", "words"),
    [
        ("PASS", None, 0, "ПРОШЁЛ"),
        ("FAIL", "feature", 1, "проверка сценария не прошла"),
        ("FAIL", "llm_error", 1, "вернули ошибку"),
        ("FAIL", "infra", 1, "Инфра"),
        ("FAIL", "synth", 1, "Инфра"),
        ("FAIL", "stand", 1, "Стенд"),
        ("FAIL", "no_reaction", 1, "не ответил"),
        ("FAIL", None, 1, "не ответил"),
    ],
)
def test_the_verdict_of_the_harness_is_said_in_words(tmp_path, verdict, kind, code, words):
    result = _run(tmp_path, verdict, {"verdict": verdict, "fail_kind": kind})
    assert result.returncode == code, result.stdout + result.stderr
    assert words in result.stdout


@needs_bash
def test_no_verdict_is_infra_not_the_robot(tmp_path):
    """Харнесс упал раньше вердикта: красный, но на робота не показываем."""
    result = _run(tmp_path, None, None)
    assert result.returncode == 1
    assert "Вердикта нет" in result.stdout and "а не робот" in result.stdout


@needs_bash
def test_a_failed_run_without_summary_is_still_red(tmp_path):
    assert _run(tmp_path, "FAIL", None).returncode == 1


def test_every_reason_of_the_harness_has_its_words():
    """Новая причина в ``mark_fail_kind`` без слов в шаге читалась бы «робот не ответил»."""
    body = HARNESS[HARNESS.index("\nmark_fail_kind() {"):]
    body = body[: body.index("\n}\n")]
    kinds = set(re.findall(r"^\s+([a-z_]+)\)", body, flags=re.MULTILINE))
    assert kinds >= {"feature", "infra", "llm_error", "synth", "stand", "no_reaction"}
    named = set(re.findall(r"[a-z_]+", " ".join(re.findall(r"^\s*([a-z_|]+)\)\s+echo", _step(), flags=re.MULTILINE))))
    assert named == kinds - {"no_reaction"}  # «робот не ответил» - ветка по умолчанию


def test_the_workflow_does_not_judge_the_robot_log():
    """Второй судья по журналу спорил с первым: харнесс говорил PASS, workflow - «только приветствие»."""
    for marker in ("TTS finished", "Получена фраза", "E2E_VERDICT PASS", "E2E_REACTION_OK"):
        assert marker not in WORKFLOW, f"workflow снова ищет «{marker}» сам"
