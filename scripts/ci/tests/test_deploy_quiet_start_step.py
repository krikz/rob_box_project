"""Ключ ``quiet_start_minutes`` в L: Deploy and Verify и шаги, которые ставят отметку тихого старта (#5725).

Что защищает.

* Неверное значение ключа останавливает деплой до первого шага на роботе.
* Тихий деплой идёт только по слову владельца о тишине: приветствие при старте - его требование (14.12.2026).
  Шаг проверки получает причину запуска и останавливает деплой, если она владельца не называет.
* Отметка пишется на Sound Pi после обновления чекаута (скрипт уже на плате) и до остановки контейнеров
  (каталог данных голоса принадлежит root, запись идёт через работающий контейнер).
* Причина запуска - свободный текст из формы. В текст шага и в строку команды ssh он не попадает: значения
  идут через окружение шага и stdin скрипта. Проверяется исполнением шага с подставным ``sshpass``.
* Отказ записи и молчание платы деплой не останавливают, но видны предупреждением и строкой сводки.

Шаги исполняются через bash как написаны в workflow; ``sshpass`` и ``docker`` - подставные.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
WORKFLOW = REPO_ROOT / ".github" / "workflows" / "L-Deploy and Verify.yml"

CHECK = "Quiet start: check the key (#5725)"
MARKER_STEP = "[Sound Pi] Quiet start marker (#5725)"
REPORT_STEP = "[Sound Pi] Quiet start report (#5725)"
SUMMARY = "Deployment Summary"

NOW = 1_797_250_200  # 2026-12-14T12:10:00Z
BOOT = "b2cecf69-0000-4000-8000-000000000001"
needs_bash = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

# sshpass -p open ssh <настройки> ros2@плата '<команда>': команда исполняется здесь же, stdin проходит насквозь.
FAKE_SSHPASS = r"""#!/usr/bin/env bash
if [ "${FAKE_SSH_RC:-0}" != "0" ]; then
    echo "ssh: connect to host board port 22: Connection timed out" >&2
    exit "$FAKE_SSH_RC"
fi
exec bash -c "${@: -1}"
"""

FAKE_DOCKER = r"""#!/usr/bin/env bash
case "$1" in
    inspect)
        echo true
        ;;
    exec)
        command="${@: -1}"
        sh -c "${command//\/data\//$FAKE_DATA_DIR/}"
        ;;
    logs)
        printf '%s\n' "[INFO] dialog_node: старт"
        i=0
        while [ "$i" -lt "${FAKE_NODE_ON_LINES:-0}" ]; do
            echo "[INFO] dialog_node: quiet_start=on до 2026-12-14T12:30:00Z, поставил: vector2, причина: созвон"
            i=$((i + 1))
        done
        if [ -n "${FAKE_NODE_OFF_LINE:-}" ]; then
            echo "[INFO] dialog_node: quiet_start=off (другая загрузка платы)"
        fi
        ;;
    *)
        exit 64
        ;;
esac
"""


def _workflow() -> dict:
    return yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))


def _steps() -> list[dict]:
    return _workflow()["jobs"]["deploy-and-verify"]["steps"]


def _step(name: str) -> dict:
    found = [step for step in _steps() if step.get("name") == name]
    assert len(found) == 1, f"шагов «{name}»: {len(found)}"
    return found[0]


def _index(name: str) -> int:
    return [step.get("name") for step in _steps()].index(name)


def test_key_is_off_by_default() -> None:
    inputs = _workflow()[True]["workflow_dispatch"]["inputs"]  # ключ «on» YAML читает как True
    key = inputs["quiet_start_minutes"]
    assert key["default"] == "0", "без ключа деплой отметку не ставит и робот здоровается, как раньше (#1003)"
    assert key["required"] is False
    assert "по слову владельца" in key["description"], "форма запуска говорит, когда ключ ставить можно"


def test_bad_key_stops_the_deploy_before_the_robot_is_touched() -> None:
    steps = _steps()
    first_contact = min(index for index, step in enumerate(steps) if "sshpass" in str(step.get("run", "")))
    assert _index(CHECK) < first_contact
    check = _step(CHECK)
    assert "if" not in check, "ключ проверяется и в сухом прогоне"
    assert check["run"].strip() == "bash scripts/deploy/quiet_start_marker.sh check"
    assert check["env"] == {
        "QUIET_START_MINUTES": "${{ inputs.quiet_start_minutes }}",
        "QUIET_START_REASON": "${{ inputs.triggered_by_reason }}",
    }
    assert "${{" not in check["run"], "причина - свободный текст: в шаг идёт только через окружение"


CHECK_CASES = {
    "quiet-without-reason": ("30", "", False),
    "quiet-to-try-the-key": ("30", "живая проверка #5725", False),
    "quiet-on-the-owner-word": ("30", "владелец 14.12 10:50 МСК: с 12:00 до моего слова робот молчит", True),
    "ordinary-without-reason": ("0", "", True),
    "ordinary-with-any-reason": ("0", "плановая выкатка develop", True),
    "bad-key": ("сорок", "владелец просил тишины", False),
}


@needs_bash
@pytest.mark.parametrize("name", sorted(CHECK_CASES))
def test_check_step_lets_a_quiet_deploy_through_only_on_the_owner_word(name: str) -> None:
    """Шаг исполняется как написан в workflow, из корня чекаута раннера."""
    minutes, reason, passes = CHECK_CASES[name]

    done = subprocess.run(
        ["bash", "-e", "-o", "pipefail", "-c", _step(CHECK)["run"]],
        env={
            "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
            "QUIET_START_MINUTES": minutes,
            "QUIET_START_REASON": reason,
        },
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60,
    )

    assert (done.returncode == 0) is passes, done.stdout + done.stderr
    assert ("QUIET_START_CHECK=ok" in done.stdout) is passes


def test_marker_is_written_after_code_update_and_before_containers_stop() -> None:
    assert _index("[Sound Pi] Update Code") < _index(MARKER_STEP) < _index("[Sound Pi] Stop Containers")
    assert _index(MARKER_STEP) < _index("[Main Pi] Stop Containers"), "объявление джойстика звучит при старте Main Pi"
    condition = _step(MARKER_STEP)["if"]
    assert "!inputs.dry_run" in condition
    assert "inputs.quiet_start_minutes != '0'" in condition


def test_free_text_reaches_the_steps_only_through_environment() -> None:
    marker = _step(MARKER_STEP)
    assert marker["env"] == {
        "QUIET_MINUTES": "${{ inputs.quiet_start_minutes }}",
        "QUIET_SET_BY": "${{ inputs.triggered_by_agent }}",
        "QUIET_REASON": "${{ inputs.triggered_by_reason }}",
        "QUIET_RUN_ID": "${{ github.run_id }}",
    }
    for name in (MARKER_STEP, REPORT_STEP):
        body = _step(name)["run"]
        assert "${{ inputs." not in body and "${{ steps." not in body, f"«{name}»: подстановка текста в шаг"
    summary = _step(SUMMARY)
    assert summary["env"] == {
        "QUIET_START_TEXT": "${{ steps.quiet_start.outputs.text }}",
        "QUIET_REPORT_TEXT": "${{ steps.quiet_report.outputs.text }}",
    }
    assert "steps.quiet_" not in summary["run"]
    assert 'echo "Quiet start: ${QUIET_START_TEXT:-не запрошен}"' in summary["run"]


def test_report_runs_only_after_a_marker_attempt() -> None:
    assert _index("Wait for Container Initialization") < _index(REPORT_STEP)
    assert "steps.quiet_start.outcome == 'success'" in _step(REPORT_STEP)["if"]


class Runner:
    """Раннер деплоя и «плата» в одном каталоге: подставные sshpass и docker, домашний каталог платы."""

    def __init__(self, root: Path) -> None:
        self.root = root
        self.bin = root / "bin"
        self.bin.mkdir()
        for name, body in (("sshpass", FAKE_SSHPASS), ("docker", FAKE_DOCKER)):
            (self.bin / name).write_bytes(body.encode("utf-8"))
            (self.bin / name).chmod(0o755)
        self.home = root / "board_home"
        self.home.mkdir()
        (self.home / "rob_box_project").symlink_to(REPO_ROOT, target_is_directory=True)
        self.data = root / "voice"
        self.data.mkdir()
        self.boot_file = root / "boot_id"
        self.boot_file.write_text(BOOT + "\n", encoding="utf-8")
        self.output = root / "github_output"
        self.output.write_text("", encoding="utf-8")

    def run_step(self, name: str, **env: str) -> subprocess.CompletedProcess:
        body = _step(name)["run"].replace("${{ env.sound_pi_ip }}", "board")
        assert "${{" not in body, f"в шаге осталась подстановка: {body}"
        full_env = {
            "PATH": f"{self.bin}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
            "HOME": str(self.home),
            "SSH_OPTS": "-o StrictHostKeyChecking=no",
            "GITHUB_OUTPUT": str(self.output),
            "QUIET_START_DIR": str(self.data),
            "QUIET_START_NOW": str(NOW),
            "QUIET_START_BOOT_ID_FILE": str(self.boot_file),
            "FAKE_DATA_DIR": str(self.data),
            **env,
        }
        return subprocess.run(
            ["bash", "-e", "-o", "pipefail", "-c", body],
            env=full_env,
            cwd=self.root,
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=60,
        )

    def outputs(self) -> dict[str, str]:
        pairs = [line.split("=", 1) for line in self.output.read_text(encoding="utf-8").splitlines()]
        return {key: value for key, value in pairs}


@pytest.fixture
def runner(tmp_path: Path) -> Runner:
    return Runner(tmp_path)


@needs_bash
def test_marker_step_delivers_the_form_values_to_the_board(runner: Runner) -> None:
    reason = "созвон'; touch pwned; echo \"$(touch pwned2)\" `touch pwned3`"

    done = runner.run_step(
        MARKER_STEP, QUIET_MINUTES="20", QUIET_SET_BY="vector2", QUIET_REASON=reason, QUIET_RUN_ID="49168745207"
    )

    assert done.returncode == 0, done.stdout + done.stderr
    stored = json.loads((runner.data / "quiet_start.json").read_text(encoding="utf-8"))
    assert stored["reason"] == reason
    assert (stored["minutes"], stored["set_by"], stored["run_id"]) == (20, "vector2", "49168745207")
    assert (stored["until_epoch"], stored["boot_id"]) == (NOW + 1200, BOOT)
    assert sorted(path.name for path in runner.root.iterdir() if path.name.startswith("pwned")) == []
    assert runner.outputs()["text"].startswith("Тихий старт: до 2026-12-14T12:30:00Z (20 мин), поставил vector2")
    assert runner.outputs()["until_epoch"] == str(NOW + 1200), "срок отдан шагам, которые поднимают другие платы"
    assert "::warning" not in done.stdout


@needs_bash
def test_silent_board_is_a_warning_not_a_failed_deploy(runner: Runner) -> None:
    done = runner.run_step(
        MARKER_STEP, QUIET_MINUTES="20", QUIET_SET_BY="vector2", QUIET_REASON="", QUIET_RUN_ID="1", FAKE_SSH_RC="255"
    )

    assert done.returncode == 0, "отказ отметки не останавливает деплой"
    assert not (runner.data / "quiet_start.json").exists()
    assert runner.outputs()["text"] == "Тихий старт НЕ поставлен: плата не ответила или скрипта отметки на ней нет"
    assert runner.outputs()["until_epoch"] == "0"
    assert "::warning title=Quiet start (#5725)::Тихий старт НЕ поставлен" in done.stdout


REPORT_CASES = {
    "image-without-reader": ({}, 0, True),
    "node-confirmed": ({"FAKE_NODE_ON_LINES": "2"}, 2, False),
    "node-refused-the-marker": ({"FAKE_NODE_OFF_LINE": "1"}, 0, True),
}


@needs_bash
@pytest.mark.parametrize("name", sorted(REPORT_CASES))
def test_report_warns_unless_a_voice_node_confirmed_the_quiet_start(runner: Runner, name: str) -> None:
    """Подтверждение - строка узла «quiet_start=on»; «quiet_start=off (…)» и тишина в журнале им не считаются."""
    node_log, confirmed, warned = REPORT_CASES[name]
    runner.run_step(MARKER_STEP, QUIET_MINUTES="20", QUIET_SET_BY="vector2", QUIET_REASON="созвон", QUIET_RUN_ID="1")

    done = runner.run_step(REPORT_STEP, QUIET_START_NOW=str(NOW + 300), **node_log)

    assert done.returncode == 0, done.stdout + done.stderr
    assert ("::warning title=Quiet start (#5725)::отметка на плате действует" in done.stdout) is warned
    assert runner.outputs()["text"] == (
        "Тихий старт действует до 2026-12-14T12:30:00Z, ещё 15 мин (поставил vector2); "
        f"строк quiet_start=on в журнале voice-assistant: {confirmed}"
    )


@needs_bash
def test_report_survives_a_silent_board(runner: Runner) -> None:
    done = runner.run_step(REPORT_STEP, FAKE_SSH_RC="255")

    assert done.returncode == 0
    assert runner.outputs()["text"] == "плата не ответила; строк quiet_start=on в журнале voice-assistant: 0"
