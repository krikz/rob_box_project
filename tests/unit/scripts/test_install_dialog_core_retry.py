"""Ядро диалога в CI ставится с повтором: зависший клон не съедает таймаут задания (scripts/testing/install_dialog_core.sh).

19.12.2026 01:40Z шаг «Dialog core from the Dockerfile pin» в G-Run Tests простоял 14 мин до таймаута задания (15 мин):
``pip install git+https://github.com/krikz/rob_box_dialog_core@vX`` завис на клоне, вершина develop покраснела и задержала
выкатку (прогон 50426636442; после перезапуска шаг занял 5 с). Теперь у попытки свой срок, git обрывает клон без данных,
попытка повторяется.

Вместо ``python3`` скрипту подставлен шим: ``-m pip install`` ведёт себя по плану (ok / fail / hang) и пишет номер попытки,
``python3 -`` (проверка, что ядро из пакета пина) читает stdin и выходит с 0, ``python3 -c`` (какое ядро стоит) отвечает
версией из ``FAKE_CORE``.
"""

from __future__ import annotations

import os
import re
import shutil
import stat
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "scripts" / "testing" / "install_dialog_core.sh"
DOCKERFILE = REPO / "docker" / "sound" / "voice_assistant" / "Dockerfile"
BASH = shutil.which("bash")

pytestmark = pytest.mark.skipif(
    os.name == "nt" or BASH is None or shutil.which("timeout") is None,
    reason="нужны bash и coreutils timeout (POSIX)",
)

PYTHON_SHIM = """#!/usr/bin/env bash
# шим python3 для install_dialog_core.sh
if [ "$1" = "-m" ] && [ "$2" = "pip" ]; then
  attempt=$(( $(cat "$FAKE_PIP_COUNTER" 2>/dev/null || echo 0) + 1 ))
  echo "$attempt" > "$FAKE_PIP_COUNTER"
  echo "$GIT_HTTP_LOW_SPEED_LIMIT $GIT_HTTP_LOW_SPEED_TIME" > "$FAKE_PIP_ENV"
  action=$(echo "$FAKE_PIP_PLAN" | cut -d, -f"$attempt")
  case "$action" in
    ok) exit 0 ;;
    hang) exec sleep 30 ;;
    *) exit 1 ;;
  esac
fi
if [ "$1" = "-" ]; then
  cat > /dev/null
  exit 0
fi
if [ "$1" = "-c" ]; then
  [ -n "$FAKE_CORE" ] && echo "$FAKE_CORE" && exit 0
  exit 1
fi
echo "unexpected python3 call: $*" >&2
exit 2
"""


def _run(
    tmp_path: Path, plan: str, attempts: int = 3, core: str = ""
) -> tuple[subprocess.CompletedProcess, int, str]:
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    shim = bin_dir / "python3"
    shim.write_text(PYTHON_SHIM)
    shim.chmod(shim.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
    counter = tmp_path / "attempts"
    env_dump = tmp_path / "env"
    env = {
        **os.environ,
        "PATH": f"{bin_dir}{os.pathsep}{os.environ.get('PATH', '')}",
        "FAKE_PIP_PLAN": plan,
        "FAKE_CORE": core,
        "FAKE_PIP_COUNTER": str(counter),
        "FAKE_PIP_ENV": str(env_dump),
        "DIALOG_CORE_PIP_ATTEMPTS": str(attempts),
        "DIALOG_CORE_PIP_TIMEOUT": "1",
        "DIALOG_CORE_PIP_BACKOFF": "0",
    }
    env.pop("GIT_HTTP_LOW_SPEED_LIMIT", None)
    env.pop("GIT_HTTP_LOW_SPEED_TIME", None)
    result = subprocess.run([BASH, str(SCRIPT)], env=env, capture_output=True, text=True, timeout=60)
    made = int(counter.read_text().strip()) if counter.exists() else 0
    git_env = env_dump.read_text().strip() if env_dump.exists() else ""
    return result, made, git_env


def test_first_attempt_ok_installs_once_without_warnings(tmp_path):
    result, made, git_env = _run(tmp_path, "ok")
    assert result.returncode == 0, result.stderr
    assert made == 1
    assert "попытка" not in result.stderr
    assert git_env == "1000 30", "git обрывает клон, если меньше 1000 Б/с дольше 30 с"


def test_hung_clone_is_cut_by_the_attempt_deadline_and_retried(tmp_path):
    result, made, _ = _run(tmp_path, "hang,ok")
    assert result.returncode == 0, result.stderr
    assert made == 2
    assert "попытка 1 из 3: pip install вернул 124" in result.stderr


def test_all_attempts_failed_exits_with_the_last_code(tmp_path):
    result, made, _ = _run(tmp_path, "fail,fail,fail")
    assert result.returncode == 1
    assert made == 3
    assert "не встало за 3 попыток (код 1" in result.stderr


def test_the_core_of_the_pin_is_not_installed_twice(tmp_path):
    """Окружение живёт между прогонами (смотритель логов, раннер e2e): клон нужен, только когда сменился пин."""
    pin = re.search(r"rob_box_dialog_core@v([\w.-]+)", DOCKERFILE.read_text(encoding="utf-8"))[1]
    result, made, _ = _run(tmp_path, "fail", core=pin)
    assert result.returncode == 0, result.stderr
    assert made == 0


def test_an_older_core_is_replaced(tmp_path):
    result, made, _ = _run(tmp_path, "ok", core="0.0.1")
    assert result.returncode == 0, result.stderr
    assert made == 1


def test_attempts_are_configurable(tmp_path):
    result, made, _ = _run(tmp_path, "fail,ok", attempts=1)
    assert result.returncode == 1
    assert made == 1
