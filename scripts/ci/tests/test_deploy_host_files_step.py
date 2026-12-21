"""Шаги «Host files follow the checkout» в L: Deploy and Verify (#4375).

Юнит автозапуска и агент chuangong лежат на плате вне чекаута. Деплой приводит их к чекауту скриптом
``scripts/deploy/sync_host_files.sh`` — на каждой из трёх плат, после обновления чекаута и до остановки
контейнеров. Тест читает workflow как текст: порядок шагов и условия здесь важнее, чем разбор YAML.
"""

from __future__ import annotations

import re
import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
WORKFLOW = REPO_ROOT / ".github" / "workflows" / "L-Deploy and Verify.yml"
SCRIPT = "scripts/deploy/sync_host_files.sh"
ROLES = {"vision": "Vision Pi", "sound": "Sound Pi", "main": "Main Pi"}


def _steps() -> list[tuple[str, str]]:
    """Шаги job'а по порядку: (имя, текст шага)."""
    parts = re.split(r"(?m)^      - name: ", WORKFLOW.read_text(encoding="utf-8"))[1:]
    return [(part.splitlines()[0].strip().strip('"'), part) for part in parts]


def _index(name_part: str) -> int:
    found = [index for index, (name, _) in enumerate(_steps()) if name_part in name]
    assert len(found) == 1, f"шагов с «{name_part}» в имени: {len(found)}, ожидался один"
    return found[0]


def _sync_step(role: str) -> tuple[int, str]:
    found = [(index, body) for index, (_, body) in enumerate(_steps()) if f"{SCRIPT} --role {role} " in body]
    assert len(found) == 1, f"шагов, зовущих {SCRIPT} для {role}: {len(found)}, ожидался один"
    return found[0]


@pytest.mark.parametrize("role", sorted(ROLES))
def test_every_board_gets_its_host_files_synced_with_apply(role: str) -> None:
    _, body = _sync_step(role)
    assert f"{SCRIPT} --role {role} --apply" in body, "без --apply скрипт только показывает расхождения"
    assert "SUDO_PASSWORD=" in body, "ssh без TTY: пароль sudo скрипт берёт из переменной"


@pytest.mark.parametrize("role", sorted(ROLES))
def test_sync_runs_after_the_checkout_update_and_before_containers_stop(role: str) -> None:
    """Скрипт берёт файлы из чекаута — значит после его обновления; до остановки — чтобы сбой был виден раньше."""
    index, _ = _sync_step(role)
    assert _index(f"[{ROLES[role]}] Update Code") < index < _index(f"[{ROLES[role]}] Stop Containers")


def test_vision_sync_runs_after_its_unit_reinstall() -> None:
    """Юнит Vision Pi ставит отдельный шаг; агент приводится после него, чтобы шаги не спорили за daemon-reload."""
    index, _ = _sync_step("vision")
    assert _index("[Vision Pi] Reinstall Systemd Units") < index


@pytest.mark.parametrize("role", sorted(ROLES))
def test_only_mainline_and_lyrical_trial_branches_change_host_files(role: str) -> None:
    """Ветка e2e-раунда не откатывает агента и юнит на свой код: хостовые файлы следуют develop, main и
    веткам испытаний Lyrical ``trial/lyrical-*`` (исходник develop + только пины; на робота выкатывают их, #6302).
    """
    _, body = _sync_step(role)
    condition = next(line for line in body.splitlines() if line.strip().startswith("if:"))
    assert "!inputs.dry_run" in condition
    assert "github.ref_name == 'develop'" in condition and "github.ref_name == 'main'" in condition
    assert "startsWith(github.ref_name, 'trial/lyrical-')" in condition, (
        "без trial/lyrical-* выкатка набора Lyrical не ставит хостовые файлы (набор №6: запись загрузки #6792)"
    )
    prefixes = re.findall(r"startsWith\(github\.ref_name, '([^']*)'\)", condition)
    assert prefixes == ["trial/lyrical-"], f"хостовые файлы меняют только develop, main и trial/lyrical-*: {prefixes}"


@pytest.mark.parametrize("role", sorted(ROLES))
def test_failed_sync_warns_and_does_not_stop_the_deploy(role: str) -> None:
    """Плата с прежним юнитом и агентом работает; остановленный на полпути деплой — нет."""
    _, body = _sync_step(role)
    assert '|| echo "::warning title=Host files sync (#4375)::' in body


def test_script_is_tracked_as_executable() -> None:
    listed = subprocess.run(
        ["git", "-C", str(REPO_ROOT), "ls-files", "-s", "--", SCRIPT], capture_output=True, text=True, encoding="utf-8"
    )
    if listed.returncode != 0 or not listed.stdout.strip():
        pytest.skip("git недоступен или файл не отслеживается: проверка идёт только в чекауте git")
    assert listed.stdout.split()[0] == "100755", f"{SCRIPT} должен быть исполняемым в git: {listed.stdout.strip()}"
