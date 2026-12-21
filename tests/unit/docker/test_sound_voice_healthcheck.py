"""Проверка здоровья голоса на Sound Pi (#2701) и её окно на старте.

21.12.2026, включение питания: ``voice-assistant`` был ``unhealthy`` со строкой «heartbeat старше 2157s — захват
завис». Зависания не было. Файл heartbeat остался от прошлого сеанса (``/tmp`` контейнера переживает перезапуск), а
захват в тот момент ещё не поднялся: контейнер ждал роутер и грузил палитру sclang — 93 с от старта при окне
проверки 65 с. Здесь: окно не короче замера, старый файл на старте убирается, а сама проверка различает «захвата ещё
нет», «захват завис» и «процесса нет».
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import time
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
COMPOSE = REPO_ROOT / "docker" / "sound" / "docker-compose.yaml"
SCRIPTS = REPO_ROOT / "docker" / "sound" / "scripts" / "voice_assistant"
HEALTHCHECK = SCRIPTS / "healthcheck_audio.sh"
START = SCRIPTS / "start_voice_assistant.sh"
AUDIO_NODE_YAML = REPO_ROOT / "docker" / "sound" / "config" / "voice_assistant" / "audio_node.yaml"

BASH = shutil.which("bash")
needs_bash = pytest.mark.skipif(BASH is None, reason="нет bash")

# Замер 21.12.2026, «Захват аудио запущен» от старта контейнера: выкатка 38,9 с; холодные включения 58,1 с и 93,4 с.
SLOWEST_CAPTURE_START_SECONDS = 94


def _seconds(value: str) -> int:
    match = re.fullmatch(r"(\d+)(s|m)?", str(value).strip())
    assert match, f"не умею разобрать длительность {value!r}"
    return int(match.group(1)) * (60 if match.group(2) == "m" else 1)


def _voice_healthcheck() -> dict:
    return yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))["services"]["voice-assistant"]["healthcheck"]


def test_voice_is_not_called_unhealthy_while_it_is_still_starting() -> None:
    """Отказы проверки до конца start_period в счёт не идут; первый успех делает контейнер healthy сразу."""
    healthcheck = _voice_healthcheck()
    assert healthcheck["test"] == ["CMD-SHELL", "/scripts/healthcheck_audio.sh"]
    start_period = _seconds(healthcheck["start_period"])
    assert start_period >= SLOWEST_CAPTURE_START_SECONDS, (
        f"start_period {start_period} с короче самого долгого замера старта захвата {SLOWEST_CAPTURE_START_SECONDS} с"
    )


def test_heartbeat_file_has_one_path_for_the_node_the_check_and_the_start_script() -> None:
    node_path = yaml.safe_load(AUDIO_NODE_YAML.read_text(encoding="utf-8"))["audio_node"]["ros__parameters"][
        "audio_heartbeat_file"
    ]
    default = re.compile(r'"\$\{AUDIO_HEARTBEAT_FILE:-([^}]+)\}"')
    check_paths = default.findall(HEALTHCHECK.read_text(encoding="utf-8"))
    start_paths = default.findall(START.read_text(encoding="utf-8"))
    assert check_paths == [node_path], check_paths
    assert start_paths == [node_path], start_paths


def test_start_script_drops_the_heartbeat_of_the_previous_run_before_anything_slow() -> None:
    lines = [line.strip() for line in START.read_text(encoding="utf-8").splitlines()]
    drop = lines.index('rm -f "${AUDIO_HEARTBEAT_FILE:-/tmp/rob_box_audio_heartbeat}"')
    assert drop < lines.index('echo "Ожидание Zenoh router..."'), "файл убирают до ожидания роутера"
    assert drop < next(i for i, line in enumerate(lines) if line.startswith("sclang ") or " sclang -i " in line)


@pytest.fixture()
def check(tmp_path: Path):
    """Настоящий healthcheck_audio.sh; ``pgrep`` подменён: процесс голоса «есть» или «нет»."""
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    heartbeat = tmp_path / "heartbeat"

    def run(*, process: bool = True, max_age: str | None = None) -> subprocess.CompletedProcess:
        (fake_bin / "pgrep").write_text(f"#!/bin/bash\nexit {0 if process else 1}\n", encoding="utf-8", newline="\n")
        (fake_bin / "pgrep").chmod(0o755)
        env = dict(os.environ, PATH=f"{fake_bin}:{os.environ['PATH']}", AUDIO_HEARTBEAT_FILE=str(heartbeat))
        if max_age is not None:
            env["AUDIO_HEARTBEAT_MAX_AGE_S"] = max_age
        return subprocess.run(
            [BASH, str(HEALTHCHECK)], capture_output=True, text=True, encoding="utf-8", env=env, timeout=30
        )

    run.heartbeat = heartbeat
    return run


@needs_bash
def test_fresh_heartbeat_is_healthy(check) -> None:
    check.heartbeat.write_text("1\n", encoding="utf-8")
    result = check()
    assert result.returncode == 0, result.stderr


@needs_bash
def test_capture_that_has_not_started_yet_is_named_as_such(check) -> None:
    """Так отвечает проверка на старте, когда файл прошлого сеанса убран: не «завис», а «ещё не поднялся»."""
    result = check()
    assert result.returncode == 1
    assert "не найден — захват ещё не поднялся" in result.stderr
    assert "завис" not in result.stderr


@needs_bash
def test_stale_heartbeat_means_a_stalled_capture(check) -> None:
    check.heartbeat.write_text("1\n", encoding="utf-8")
    old = time.time() - 31
    os.utime(check.heartbeat, (old, old))
    result = check()
    assert result.returncode == 1
    assert re.search(r"heartbeat старше 3[1-3]s \(порог 15s\) — захват завис", result.stderr), result.stderr


@needs_bash
def test_age_limit_can_be_set(check) -> None:
    check.heartbeat.write_text("1\n", encoding="utf-8")
    old = time.time() - 31
    os.utime(check.heartbeat, (old, old))
    assert check(max_age="60").returncode == 0


@needs_bash
def test_missing_voice_process_fails_first(check) -> None:
    check.heartbeat.write_text("1\n", encoding="utf-8")
    result = check(process=False)
    assert result.returncode == 1
    assert "процесс voice-нод не найден" in result.stderr
