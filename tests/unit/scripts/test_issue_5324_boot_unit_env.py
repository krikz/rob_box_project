"""Guard #5324: юнит автозапуска поднимает стек с окружением деплоя, а не с одним ``.env``.

Sound Pi, 09.12.2026: ``robbox-sound.service`` звал ``docker compose up -d --pull never`` и читал
только ``.env``. Имена образов выходили с голым тегом канала (``…:voice-assistant-humble-dev``),
деплой же ставит ``…-dev-31dca63``. Образов с голым тегом на плате нет, а юнит при остановке
делает ``compose down`` — после штатной перезагрузки стек не поднялся бы.

Проверяется поведение, а не тексты комментариев:

* строка ``ExecStart`` всех четырёх источников юнита одна и та же, и её команда на деле доходит
  до ``docker compose`` с SHA-тегами (прогон строки через bash с фейковым docker);
* без скрипта в чекауте (ветка старше правки) та же строка запускает стек как раньше;
* деплой записывает своё окружение перед ``compose up`` и не падает, если запись не удалась;
* условие пропуска переустановки юнита Vision отвергает юнит без ``deployed_env.sh``.

Сам скрипт проверяет ``scripts/deploy/tests/test_deployed_env.sh``.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT = REPO_ROOT / "scripts" / "deploy" / "deployed_env.sh"
WORKFLOW = REPO_ROOT / ".github" / "workflows" / "L-Deploy and Verify.yml"

STACK_COMMAND = "/usr/bin/docker compose up -d --pull never"
EXEC_START = (
    "/bin/bash -c 'if [ -f ../../scripts/deploy/deployed_env.sh ]; then "
    f"exec /bin/bash ../../scripts/deploy/deployed_env.sh exec {STACK_COMMAND}; fi; "
    f"exec {STACK_COMMAND}'"
)

REGISTRY = "10.1.1.249:5000"
PREFIX = f"{REGISTRY}/krikz/rob_box"

needs_bash = pytest.mark.skipif(sys.platform == "win32", reason="строка юнита исполняется через /bin/bash")


def _heredoc_unit(script: Path, description: str) -> str:
    """Тело heredoc-а ``<< SERVICEEOF`` с нужным ``Description=`` — шаблон юнита в setup-скрипте."""
    text = script.read_text(encoding="utf-8")
    bodies = re.findall(r"<<\s*SERVICEEOF\s*\n(.*?)\nSERVICEEOF", text, re.DOTALL)
    found = [body for body in bodies if re.search(rf"^Description={description}", body, re.MULTILINE)]
    assert len(found) == 1, f"{script.name}: шаблонов юнита «{description}» — {len(found)}"
    return found[0]


def _unit_sources() -> dict[str, str]:
    return {
        "host/sound/robbox-sound.service": (REPO_ROOT / "host/sound/robbox-sound.service").read_text(encoding="utf-8"),
        "host/main/robbox-main.service": (REPO_ROOT / "host/main/robbox-main.service").read_text(encoding="utf-8"),
        "scripts/setup/setup_vision_pi.sh": _heredoc_unit(
            REPO_ROOT / "scripts/setup/setup_vision_pi.sh", "ROBBOX Vision Pi Docker Containers"
        ),
        "scripts/setup/setup_node.sh": _heredoc_unit(REPO_ROOT / "scripts/setup/setup_node.sh", "ROBBOX "),
    }


UNIT_NAMES = sorted(_unit_sources())


def _exec_start(unit_text: str) -> str:
    lines = re.findall(r"^ExecStart=(.*)$", unit_text, re.MULTILINE)
    assert len(lines) == 1, f"ожидалась одна строка ExecStart, найдено {len(lines)}"
    return lines[0]


def _steps() -> dict[str, str]:
    parts = re.split(r"(?m)^      - name: ", WORKFLOW.read_text(encoding="utf-8"))[1:]
    return {part.splitlines()[0].strip().strip('"'): part for part in parts}


# --- юнит ---------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("name", UNIT_NAMES)
def test_every_unit_source_has_the_same_exec_start(name: str) -> None:
    """Четыре источника юнита (sound, main, vision, запасной) не расходятся в команде запуска."""
    assert _exec_start(_unit_sources()[name]) == EXEC_START, name


def test_exec_start_has_nothing_for_systemd_or_heredoc_to_substitute() -> None:
    """``$`` и ``%`` systemd подставляет сам, а в шаблонах setup-скриптов ``$`` раскрыл бы ещё и bash."""
    assert "$" not in EXEC_START and "%" not in EXEC_START and "`" not in EXEC_START


@needs_bash
@pytest.mark.parametrize(
    ("script", "description"),
    [
        ("scripts/setup/setup_vision_pi.sh", "ROBBOX Vision Pi Docker Containers"),
        ("scripts/setup/setup_node.sh", "ROBBOX "),
    ],
)
def test_exec_start_survives_the_setup_script_heredoc(script: str, description: str) -> None:
    """Шаблон юнита пишется незакавыченным heredoc-ом: bash не должен изменить строку запуска."""
    body = _heredoc_unit(REPO_ROOT / script, description)
    rendered = subprocess.run(
        ["bash", "-c", f"cat << SERVICEEOF\n{body}\nSERVICEEOF\n"],
        env={
            "PATH": os.environ["PATH"],
            "COMPOSE_DIR": "/home/ros2/rob_box_project/docker/vision",
            "DOCKER_COMPOSE_DIR": "/home/ros2/rob_box_project/docker/sound",
            "NODE_NAME": "Sound Pi",
            "USER": "ros2",
        },
        capture_output=True,
        text=True,
        encoding="utf-8",
        check=True,
    ).stdout
    assert _exec_start(rendered) == EXEC_START


# --- строка юнита на деле -----------------------------------------------------------------------------------

FAKE_DOCKER = r"""#!/usr/bin/env bash
# Имена образов — как в docker/sound/docker-compose.yaml: тег сервиса, иначе тег канала.
env_file_value() { sed -n "s/^$1=//p" .env 2>/dev/null | tail -n 1; }
images() {
    local tag="${IMAGE_TAG:-$(env_file_value IMAGE_TAG)}"
    local prefix="${SERVICE_IMAGE_PREFIX:-$(env_file_value REGISTRY)/krikz/rob_box}"
    echo "$prefix:voice-assistant-humble-${VOICE_ASSISTANT_TAG:-$tag}"
    echo "$prefix:quest-humble-${QUEST_TAG:-$tag}"
}
case "$1 $2" in
    "compose config") images; exit 0 ;;
    "image inspect") printf '%s\n' "$FAKE_PRESENT" | grep -qxF -- "$3" && exit 0; exit 1 ;;
    "compose up") echo "$* :: $(images | tr '\n' ' ')" >> "$FAKE_LOG"; exit 0 ;;
esac
exit 0
"""


def _board(tmp_path: Path, with_script: bool) -> tuple[Path, Path, Path]:
    """Чекаут на плате в миниатюре: каталог роли, файл версий, фейковый docker; скрипт — по флагу."""
    role_dir = tmp_path / "rob_box_project" / "docker" / "sound"
    role_dir.mkdir(parents=True)
    (role_dir / ".env").write_text(f"ROS_DISTRO=humble\nIMAGE_TAG=dev\nREGISTRY={REGISTRY}\n", encoding="utf-8")
    (role_dir / ".image-versions.dev").write_text(
        "# Sound Pi image versions\n\nVOICE_ASSISTANT_TAG=dev-31dca63\nQUEST_TAG=dev-315f79e\n", encoding="utf-8"
    )
    if with_script:
        target = tmp_path / "rob_box_project" / "scripts" / "deploy"
        target.mkdir(parents=True)
        shutil.copy(SCRIPT, target / "deployed_env.sh")
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    docker = bin_dir / "docker"
    docker.write_text(FAKE_DOCKER, encoding="utf-8", newline="\n")
    docker.chmod(0o755)
    return role_dir, docker, tmp_path / "docker.log"


def _run_exec_start(tmp_path: Path, with_script: bool) -> str:
    """Исполнить строку ExecStart так, как это сделал бы systemd в каталоге роли; вернуть журнал docker."""
    role_dir, docker, log = _board(tmp_path, with_script)
    payload = re.fullmatch(r"/bin/bash -c '(.*)'", EXEC_START)
    assert payload is not None
    # В юните путь к docker абсолютный; в тесте на его месте фейк. Больше в строке ничего не меняется.
    command = payload.group(1).replace("/usr/bin/docker", str(docker))
    env = {
        "PATH": f"{docker.parent}{os.pathsep}{os.environ['PATH']}",
        "FAKE_LOG": str(log),
        "FAKE_PRESENT": f"{PREFIX}:voice-assistant-humble-dev-31dca63\n{PREFIX}:quest-humble-dev-315f79e",
    }
    done = subprocess.run(["/bin/bash", "-c", command], cwd=role_dir, env=env, capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    return log.read_text(encoding="utf-8")


@needs_bash
def test_exec_start_asks_compose_for_the_images_the_deploy_installed(tmp_path: Path) -> None:
    """Случай #5324: на плате только SHA-теги — команда юнита запрашивает их, а не голый тег канала."""
    log = _run_exec_start(tmp_path, with_script=True)
    assert log.count("compose up -d --pull never :: ") == 1, log
    assert f" {PREFIX}:voice-assistant-humble-dev-31dca63 " in log, log
    assert f" {PREFIX}:quest-humble-dev-315f79e " in log, log
    assert f" {PREFIX}:voice-assistant-humble-dev " not in log, log


@needs_bash
def test_exec_start_still_starts_the_stack_when_the_checkout_has_no_script(tmp_path: Path) -> None:
    """Чекаут на ветке старше правки: скрипта нет — стек запускается прежней командой, юнит не падает."""
    log = _run_exec_start(tmp_path, with_script=False)
    assert log.count("compose up -d --pull never :: ") == 1, log
    assert f" {PREFIX}:voice-assistant-humble-dev " in log, log


# --- деплой -------------------------------------------------------------------------------------------------

START_STEPS = ("[Vision Pi] Start Containers", "[Sound Pi] Start Containers", "[Main Pi] Start Containers")
PULL_STEPS = ("[Vision Pi] Pull Docker Images", "[Sound Pi] Pull Docker Images", "[Main Pi] Pull Docker Images")
RECORD_CALL = "bash ~/rob_box_project/scripts/deploy/deployed_env.sh record"


@pytest.mark.parametrize("step", START_STEPS)
def test_deploy_records_its_environment_before_compose_up(step: str) -> None:
    """Запись делается после загрузки ``.image-versions`` (иначе в ней нет ``*_TAG``) и до ``compose up``."""
    body = _steps()[step]
    assert body.count(RECORD_CALL) == 1, f"{step}: вызовов record — {body.count(RECORD_CALL)}"
    sourced = body.index(". .image-versions.${{ env.IMAGE_TAG }}")
    recorded = body.index(RECORD_CALL)
    started = body.index("docker compose up -d --force-recreate")
    assert sourced < recorded < started, f"{step}: порядок source → record → up нарушен"


@pytest.mark.parametrize("step", START_STEPS)
def test_failed_record_does_not_leave_the_board_without_a_stack(step: str) -> None:
    """Контейнеры к этому шагу уже сняты: сбой записи — предупреждение, а не отмена ``compose up``."""
    line = next(line for line in _steps()[step].splitlines() if RECORD_CALL in line)
    assert re.search(r"\{ bash .*deployed_env\.sh record \|\| echo '::warning [^']*'; \} && \\$", line.strip()), line


@pytest.mark.parametrize("step", PULL_STEPS)
def test_pull_step_does_not_record(step: str) -> None:
    """Проверка образов до остановки стека ничего не поднимает — записи там не место."""
    assert RECORD_CALL not in _steps()[step]


def test_vision_reinstall_rejects_a_unit_that_bypasses_the_script() -> None:
    """Юнит Vision переставляет деплой; старый юнит с голым ``docker compose up`` не должен пройти как годный."""
    body = _steps()["[Vision Pi] Reinstall Systemd Units + Health Timer (issue #3018)"]
    wanted = (
        "systemctl cat robbox-vision.service | grep -q "
        "'^ExecStart=.*scripts/deploy/deployed_env.sh exec /usr/bin/docker compose up -d --pull never' && \\"
    )
    assert wanted in body
    pattern = re.search(r"grep -q '(\^ExecStart=[^']*)'", body)
    assert pattern is not None
    assert re.search(pattern.group(1), f"ExecStart={EXEC_START}"), "условие не узнаёт новый юнит"
    assert not re.search(pattern.group(1), f"ExecStart={STACK_COMMAND}"), "условие пропускает старый юнит"


def test_record_file_is_ignored_by_git() -> None:
    """``git status`` на роботе должен оставаться чистым (AGENTS.md, раздел «Робот»)."""
    ignored = (REPO_ROOT / ".gitignore").read_text(encoding="utf-8").splitlines()
    assert "docker/*/.deployed.env" in ignored
