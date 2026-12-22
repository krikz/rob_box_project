"""Шаг «[katana] Site console checks (§4.4)» в L: Deploy and Verify (#6302).

После каждой выкатки строки 1–6 раздела 4.4 docs/runbooks/lyrical-first-trial.md (консоль площадки и шлюз) гонял один
человек руками. Шаг гоняет scripts/quest/site_trial_checks.py сам. Консоль — сервис площадки, а не робота: шаг только
предупреждает и выкатку не красит, а сверку таблиц роутеров (строка 7) не трогает — сразу после выкатки идут
объявления, и под запросом таблиц zenohd встаёт (zenoh#2581).
"""

from __future__ import annotations

import os
import re
import shutil
import stat
import subprocess
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
WORKFLOW = REPO_ROOT / ".github" / "workflows" / "L-Deploy and Verify.yml"
STEP_NAME = "[katana] Site console checks"
SCRIPT = "scripts/quest/site_trial_checks.py"

needs_bash = pytest.mark.skipif(shutil.which("bash") is None or os.name == "nt", reason="нужен bash Linux")


def _names() -> list[str]:
    return [
        line.split("- name: ", 1)[1].strip().strip('"')
        for line in WORKFLOW.read_text(encoding="utf-8").splitlines()
        if line.startswith("      - name: ")
    ]


def _index(part: str) -> int:
    found = [index for index, name in enumerate(_names()) if part in name]
    assert len(found) == 1, f"шагов с «{part}» в имени: {len(found)}, ожидался один"
    return found[0]


def _step() -> dict:
    workflow = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    steps = [step for job in workflow["jobs"].values() for step in job.get("steps", [])]
    found = [step for step in steps if STEP_NAME in str(step.get("name", ""))]
    assert len(found) == 1, f"шагов «{STEP_NAME}»: {len(found)}, ожидался один"
    return found[0]


def test_the_step_runs_the_checks_on_the_site_machine_and_never_the_tables() -> None:
    step = _step()
    assert step["if"] == "!inputs.dry_run"
    assert step["timeout-minutes"] == 3
    run = step["run"]
    assert f"python3 {SCRIPT} --site-local" in run
    limit = re.search(rf"timeout (\d+) python3 {re.escape(SCRIPT)}", run)
    assert (
        limit and int(limit.group(1)) < step["timeout-minutes"] * 60
    ), "свой срок скрипта короче срока шага: иначе зависший ssh оборвёт шаг красным, а не предупреждением"
    assert '--gateway-ssh "ros2@${{ env.main_pi_ip }}"' in run and '--ssh-options "$SSH_OPTS"' in run
    assert "--tables" not in run, "сверка таблиц сразу после выкатки вешает zenohd (zenoh#2581)"
    # У раннера ключа на платах нет (набор №9, 22.12: «Permission denied»): пароль — переменной шага, не строкой команды.
    assert "--ssh-password-env SITE_CHECKS_SSH_PASSWORD" in run and "sshpass" not in run
    assert step["env"]["SITE_CHECKS_SSH_PASSWORD"] == "open"


def test_the_step_stands_after_the_console_step_and_the_wait_and_before_the_cleanup() -> None:
    index = _index(STEP_NAME)
    assert _index("Site console follows the checkout") < index
    assert _index("Wait for Container Initialization") < index
    assert index < _index("Cleanup Docker Artifacts")


def test_the_step_cannot_fail_the_deploy() -> None:
    run = _step()["run"]
    assert "exit 1" not in run and "exit $" not in run
    assert re.search(r'report="\$\(timeout \d+ python3 .*\)" \|\| true', run, re.S), "код скрипта не роняет шаг"
    for line in run.splitlines():
        if "grep" in line and "|" in line and not line.strip().startswith("if "):
            assert "|| true" in line, f"grep без совпадений вернёт 1: {line.strip()}"


@needs_bash
@pytest.mark.parametrize("shell_flags", [["-e"], ["-e", "-o", "pipefail"]])
def test_a_failing_report_becomes_warnings_and_a_summary_but_exit_zero(tmp_path: Path, shell_flags: list[str]) -> None:
    """Под тем же bash, что у GitHub (с pipefail и без), FAIL-строки — предупреждения, WARN — заметки, код 0."""
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    python3 = fake_bin / "python3"
    python3.write_text(
        "#!/bin/bash\n"
        "echo '[1] консоль: PASS — ок'\n"
        "echo '[4] /healthz: FAIL — робот не слышен (age_ms -1)'\n"
        "echo '[6] данные через шлюз: WARN — потолочная 15 Гц'\n"
        "echo 'ИТОГ: FAIL 1 (строки 4), WARN 1 (строки 6)'\n"
        "exit 1\n",
        encoding="utf-8",
    )
    python3.chmod(python3.stat().st_mode | stat.S_IEXEC)
    summary = tmp_path / "summary.md"
    script = _step()["run"].replace("${{ env.main_pi_ip }}", "robbox-main")
    environment = dict(
        os.environ, PATH=f"{fake_bin}:{os.environ['PATH']}", GITHUB_STEP_SUMMARY=str(summary), SSH_OPTS="-F x"
    )
    completed = subprocess.run(["bash", *shell_flags, "-c", script], env=environment, capture_output=True, text=True)
    assert completed.returncode == 0, completed.stderr
    assert "::warning title=Site console §4.4::[4] /healthz: FAIL — робот не слышен (age_ms -1)" in completed.stdout
    assert "::notice title=Site console §4.4::[6] данные через шлюз: WARN — потолочная 15 Гц" in completed.stdout
    assert "[1] консоль: PASS" in summary.read_text(encoding="utf-8")


@needs_bash
def test_a_clean_report_gives_no_warnings_and_a_silent_script_gives_one(tmp_path: Path) -> None:
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    python3 = fake_bin / "python3"
    summary = tmp_path / "summary.md"
    script = _step()["run"].replace("${{ env.main_pi_ip }}", "robbox-main")
    environment = dict(
        os.environ, PATH=f"{fake_bin}:{os.environ['PATH']}", GITHUB_STEP_SUMMARY=str(summary), SSH_OPTS=""
    )
    for body, warnings in (
        ("echo '[1] консоль: PASS — ок'; echo 'ИТОГ: FAIL 0'", 0),
        ("echo 'Traceback …' >&2; exit 2", 1),
    ):
        python3.write_text(f"#!/bin/bash\n{body}\n", encoding="utf-8")
        python3.chmod(python3.stat().st_mode | stat.S_IEXEC)
        completed = subprocess.run(
            ["bash", "-e", "-o", "pipefail", "-c", script], env=environment, capture_output=True, text=True
        )
        assert completed.returncode == 0, completed.stderr
        assert completed.stdout.count("::warning") == warnings, completed.stdout
