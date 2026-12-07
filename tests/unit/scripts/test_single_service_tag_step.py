"""Шаг «Tag with SHA and update .image-versions» одиночной сборки (issue #5264).

Шаг закрепляет собранный образ: кладёт в реестр неизменяемый тег ``<docker_tag>-<sha>`` и
записывает его в ``docker/*/.image-versions.<docker_tag>``, откуда его читает деплой. До #5264
шаг не выполнился ни разу — условие сравнивало булев вход со строкой, — и за этим прятались ещё
три ошибки: проверка реестра спрашивала несуществующий адрес, тег коммитился в ветку, которую
деплой не читает, а базовый образ ``rtabmap`` переписал бы тег сервисного образа.

Тесты достают тело шага из YAML, подставляют выражения GitHub и исполняют его в песочнице:
настоящие bash, git, манифест и ``scripts/ci/*``; подставные только ``docker`` и ``curl``.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Optional

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
WORKFLOWS = REPO_ROOT / ".github" / "workflows"
SINGLE_WF = WORKFLOWS / "L-Build Single Service.yml"
STEP_NAME = "Tag with SHA and update .image-versions"

#: То, что шаг берёт из репозитория: кладём в песочницу копии настоящих файлов.
SANDBOX_FILES = (
    "scripts/ci/gen_build_matrix.py",
    "scripts/ci/write-image-versions.sh",
    "scripts/ci/push-image-versions.sh",
    "scripts/ci/resolve-image-versions-conflict.sh",
    "scripts/ci/verify-image-in-registry.sh",
    "docker/build-manifest.yaml",
    "docker/main/.image-versions.dev",
    "docker/sound/.image-versions.dev",
    "docker/vision/.image-versions.dev",
)

needs_linux_shell = pytest.mark.skipif(
    sys.platform == "win32" or shutil.which("bash") is None,
    reason="шаг исполняется в bash на Linux-раннере",
)


def _load(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _tag_step() -> dict:
    steps = _load(SINGLE_WF)["jobs"]["build-service"]["steps"]
    found = [step for step in steps if step.get("name") == STEP_NAME]
    assert len(found) == 1, f"шаг «{STEP_NAME}» в build-service должен быть один, найдено {len(found)}"
    return found[0]


# --------------------------------------------------------------------------- условие шага


def test_step_condition_is_true_for_a_boolean_input() -> None:
    """``inputs.push_to_registry`` — булев вход: сравнение со строкой 'true' ложно всегда."""
    condition = str(_tag_step()["if"])
    assert "inputs.push_to_registry != false" in condition
    assert not re.search(r"inputs\.push_to_registry\s*[=!]=\s*'", condition), condition


_STRING_COMPARE = re.compile(r"(?<![\w.])inputs\.(\w+)\s*[=!]=\s*'(?:true|false)'")


def _boolean_inputs(workflow: dict) -> set:
    triggers = workflow.get(True) or workflow.get("on") or {}  # YAML читает ключ `on` как True
    names = set()
    if not isinstance(triggers, dict):
        return names
    for trigger in ("workflow_dispatch", "workflow_call"):
        inputs = (triggers.get(trigger) or {}).get("inputs") or {}
        names.update(name for name, spec in inputs.items() if isinstance(spec, dict) and spec.get("type") == "boolean")
    return names


@pytest.mark.parametrize("path", sorted(WORKFLOWS.glob("*.yml")), ids=lambda path: path.name)
def test_no_workflow_compares_a_boolean_input_only_with_a_string(path: Path) -> None:
    """Булев вход в контексте ``inputs`` — настоящий bool. ``inputs.x == 'true'`` GitHub приводит к числам
    (true → 1, 'true' → NaN) и получает ложь: шаг молча не выполняется. Строкой вход приходит только как
    ``github.event.inputs.x``. Допустима пара «и так, и так» в одном выражении."""
    booleans = _boolean_inputs(_load(path))
    for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        if line.strip().startswith("#"):
            continue
        for match in _STRING_COMPARE.finditer(line):
            name = match.group(1)
            if name not in booleans:
                continue
            proper = re.search(rf"(?<![\w.])inputs\.{name}\s*(?:==\s*true|!=\s*false)", line)
            assert proper, (
                f"{path.name}:{number}: булев вход `{name}` сравнивается со строкой — условие всегда ложно. "
                f"Пишите `inputs.{name} != false` или `inputs.{name} == true`."
            )


def test_step_env_carries_what_the_script_reads() -> None:
    env = _tag_step().get("env") or {}
    assert env.get("IMAGE_NAME") == "${{ needs.prepare.outputs.image_name }}"
    assert env.get("BUILD_BRANCH") == "${{ inputs.branch }}"


def test_step_does_not_write_to_a_branch_the_deploy_never_reads() -> None:
    run = _tag_step()["run"]
    assert "scripts/ci/push-image-versions.sh" in run
    assert "commit-image-versions.sh" not in run
    assert not (REPO_ROOT / "scripts" / "ci" / "commit-image-versions.sh").exists()
    code = "\n".join(line for line in run.splitlines() if not line.strip().startswith("#"))
    assert "ci/image-versions" not in code


# --------------------------------------------------------------------------- песочница


class Sandbox:
    def __init__(self, root: Path) -> None:
        self.root = root
        self.work = root / "work"
        self.origin = root / "origin.git"
        self.stubs = root / "bin"
        self.logs = root / "logs"

    def git(self, *args: str, cwd: Optional[Path] = None) -> str:
        done = subprocess.run(
            ("git", *args),
            cwd=cwd or self.work,
            capture_output=True,
            text=True,
            env={**os.environ, "GIT_TERMINAL_PROMPT": "0"},
        )
        assert done.returncode == 0, f"git {' '.join(args)}: {done.stdout}{done.stderr}"
        return done.stdout.strip()

    @property
    def head(self) -> str:
        return self.git("rev-parse", "HEAD")

    def remote_file(self, relative: str) -> str:
        return self.git("show", f"develop:{relative}", cwd=self.origin)

    def remote_subjects(self) -> List[str]:
        return self.git("log", "--format=%s", "develop", cwd=self.origin).splitlines()

    def log(self, name: str) -> List[str]:
        path = self.logs / name
        return path.read_text(encoding="utf-8").splitlines() if path.exists() else []

    def run_step(
        self,
        *,
        pi_type: str,
        image_name: str,
        registry_repo: str = "krikz/rob_box",
        docker_tag: str = "dev",
        http_code: str = "",
        github_sha: str = "",
        ref_name: str = "develop",
    ) -> subprocess.CompletedProcess:
        values = {
            "needs.prepare.outputs.local_tag": f"localhost:5000/{registry_repo}:{image_name}-humble-{docker_tag}",
            "needs.prepare.outputs.docker_tag": docker_tag,
            "inputs.pi_type": pi_type,
        }
        # Незнакомое выражение — KeyError: тест обязан знать всё, что шаг берёт у GitHub.
        script = re.sub(r"\$\{\{\s*(.*?)\s*\}\}", lambda match: values[match.group(1)], _tag_step()["run"])
        env: Dict[str, str] = {
            **os.environ,
            "PATH": f"{self.stubs}{os.pathsep}{os.environ['PATH']}",
            "GITHUB_SHA": github_sha or self.head,
            "GITHUB_REF_NAME": ref_name,
            "IMAGE_NAME": image_name,
            "BUILD_BRANCH": "develop",
            "LOCAL_REGISTRY": "localhost:5000",
            "ROS_DISTRO": "humble",
            "STUB_LOGS": str(self.logs),
            "STUB_HTTP_CODE": http_code,
            "IMAGE_VERSIONS_PUSH_RETRY_DELAY": "0",
            "GIT_TERMINAL_PROMPT": "0",
        }
        return subprocess.run(["bash", "-e", "-c", script], cwd=self.work, capture_output=True, text=True, env=env)


#: Реестр отвечает 200 только на правильный адрес манифеста: репозиторий и тег без «:» и «/».
CURL_STUB = r"""#!/usr/bin/env bash
url="${@: -1}"
echo "$url" >> "$STUB_LOGS/curl.log"
if [ -n "$STUB_HTTP_CODE" ]; then
    printf '%s' "$STUB_HTTP_CODE"
elif [[ "$url" =~ ^http://localhost:5000/v2/krikz/rob_box(_base)?/manifests/[A-Za-z0-9._-]+$ ]]; then
    printf '200'
else
    printf '404'
fi
"""

DOCKER_STUB = r"""#!/usr/bin/env bash
echo "$*" >> "$STUB_LOGS/docker.log"
"""


@pytest.fixture()
def sandbox(tmp_path: Path) -> Sandbox:
    box = Sandbox(tmp_path)
    for directory in (box.work, box.origin, box.stubs, box.logs):
        directory.mkdir()
    box.git("init", "--bare", "--initial-branch=develop", cwd=box.origin)
    box.git("init", "--initial-branch=develop")
    box.git("config", "user.email", "seed@rob-box.local")
    box.git("config", "user.name", "Seed")
    for relative in SANDBOX_FILES:
        target = box.work / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(REPO_ROOT / relative, target)
    # Генератор и в режиме tags считает хэш образа сообщений: ему нужны Dockerfile и пакеты из манифеста.
    msgs = _load(REPO_ROOT / "docker" / "build-manifest.yaml").get("msgs_image") or {}
    if msgs:
        (box.work / msgs["dockerfile"]).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(REPO_ROOT / msgs["dockerfile"], box.work / msgs["dockerfile"])
        for package in msgs["packages"]:
            shutil.copytree(REPO_ROOT / "src" / package, box.work / "src" / package)
    box.git("add", "-A")
    box.git("commit", "--message=seed")
    box.git("remote", "add", "origin", str(box.origin))
    box.git("push", "-u", "origin", "develop")
    for name, body in (("docker", DOCKER_STUB), ("curl", CURL_STUB)):
        stub = box.stubs / name
        stub.write_text(body, encoding="utf-8")
        stub.chmod(0o755)
    return box


def _field(text: str, name: str) -> str:
    lines = [line for line in text.splitlines() if line.startswith(f"{name}=")]
    assert len(lines) == 1, f"{name}: строк {len(lines)}"
    return lines[0].split("=", 1)[1]


# --------------------------------------------------------------------------- шаг целиком


@needs_linux_shell
def test_service_image_is_pinned_in_the_branch_the_deploy_reads(sandbox: Sandbox) -> None:
    sha7 = sandbox.head[:7]
    before = sandbox.remote_file("docker/sound/.image-versions.dev")

    done = sandbox.run_step(pi_type="sound", image_name="telegram-bot")

    assert done.returncode == 0, done.stdout + done.stderr
    image = "localhost:5000/krikz/rob_box:telegram-bot-humble-dev"
    assert sandbox.log("docker.log") == [f"tag {image} {image}-{sha7}", f"push {image}-{sha7}"]
    assert sandbox.log("curl.log") == [
        f"http://localhost:5000/v2/krikz/rob_box/manifests/telegram-bot-humble-dev-{sha7}"
    ]
    after = sandbox.remote_file("docker/sound/.image-versions.dev")
    assert _field(after, "TELEGRAM_BOT_TAG") == f"dev-{sha7}"
    for neighbour in ("VOICE_ASSISTANT_TAG", "SUPERVISOR_TAG", "QUEST_TAG", "PERCEPTION_TAG"):
        assert _field(after, neighbour) == _field(before, neighbour), neighbour
    assert sandbox.remote_subjects()[0] == f"ci: telegram-bot SHA tag → dev-{sha7} [skip ci]"


@needs_linux_shell
@pytest.mark.parametrize(
    ("pi_type", "image_name", "field"),
    [
        ("sound", "voice-assistant", "VOICE_ASSISTANT_TAG"),
        ("sound", "quest", "QUEST_TAG"),  # в прежней ручной таблице шага его не было
        ("vision", "vision-hailo", "VISION_HAILO_TAG"),  # и его тоже
        ("main", "rtabmap", "RTABMAP_TAG"),
    ],
)
def test_field_name_comes_from_the_manifest(sandbox: Sandbox, pi_type: str, image_name: str, field: str) -> None:
    sha7 = sandbox.head[:7]
    done = sandbox.run_step(pi_type=pi_type, image_name=image_name)
    assert done.returncode == 0, done.stdout + done.stderr
    assert _field(sandbox.remote_file(f"docker/{pi_type}/.image-versions.dev"), field) == f"dev-{sha7}"


@needs_linux_shell
def test_field_declared_on_two_pis_is_written_to_both(sandbox: Sandbox) -> None:
    """``perception`` собирает Main, а читают его ``docker/main`` и ``docker/sound`` (ADR-0159 §2.5)."""
    sha7 = sandbox.head[:7]
    done = sandbox.run_step(pi_type="main", image_name="perception")
    assert done.returncode == 0, done.stdout + done.stderr
    for pi in ("main", "sound"):
        assert _field(sandbox.remote_file(f"docker/{pi}/.image-versions.dev"), "PERCEPTION_TAG") == f"dev-{sha7}"


@needs_linux_shell
def test_base_image_gets_its_tag_but_never_touches_image_versions(sandbox: Sandbox) -> None:
    """База ``rtabmap`` и сервис ``rtabmap`` называются одинаково. База не должна писать ``RTABMAP_TAG``:
    сервисного образа с таким тегом нет, и деплой Main упал бы на первом же pull."""
    sha7 = sandbox.head[:7]
    before = sandbox.remote_file("docker/main/.image-versions.dev")

    done = sandbox.run_step(pi_type="base", image_name="rtabmap", registry_repo="krikz/rob_box_base")

    assert done.returncode == 0, done.stdout + done.stderr
    assert sandbox.log("curl.log") == [
        f"http://localhost:5000/v2/krikz/rob_box_base/manifests/rtabmap-humble-dev-{sha7}"
    ]
    assert sandbox.remote_file("docker/main/.image-versions.dev") == before
    assert sandbox.remote_subjects() == ["seed"]


@needs_linux_shell
def test_image_without_a_field_in_the_manifest_changes_nothing(sandbox: Sandbox) -> None:
    """``supercollider``: в манифесте ``image_versions: false`` — compose берёт его по общему тегу."""
    done = sandbox.run_step(pi_type="sound", image_name="supercollider")
    assert done.returncode == 0, done.stdout + done.stderr
    assert sandbox.remote_subjects() == ["seed"]


@needs_linux_shell
def test_missing_image_in_registry_fails_before_anything_is_written(sandbox: Sandbox) -> None:
    done = sandbox.run_step(pi_type="sound", image_name="telegram-bot", http_code="404")
    assert done.returncode != 0
    assert "Verify FAIL" in done.stderr
    assert sandbox.remote_subjects() == ["seed"]


@needs_linux_shell
def test_second_build_of_the_same_commit_is_a_no_op(sandbox: Sandbox) -> None:
    sha = sandbox.head  # коммит запуска один на оба прогона; после первого HEAD песочницы уже другой
    assert sandbox.run_step(pi_type="sound", image_name="telegram-bot", github_sha=sha).returncode == 0
    subjects = sandbox.remote_subjects()

    done = sandbox.run_step(pi_type="sound", image_name="telegram-bot", github_sha=sha)

    assert done.returncode == 0, done.stdout + done.stderr
    assert sandbox.remote_subjects() == subjects
    assert "ушла вперёд" in done.stdout  # собран уже следующий коммит ветки — шаг говорит об этом


@needs_linux_shell
def test_build_from_another_branch_is_called_out(sandbox: Sandbox) -> None:
    """Запуск с ветки A, сборка из ветки B: тег получает SHA ветки A. Образ рабочий, имя — нет."""
    foreign = "0123456789abcdef0123456789abcdef01234567"
    done = sandbox.run_step(pi_type="sound", image_name="telegram-bot", github_sha=foreign, ref_name="main")
    assert done.returncode == 0, done.stdout + done.stderr
    assert "::warning::" in done.stdout and "--ref develop" in done.stdout
    assert _field(sandbox.remote_file("docker/sound/.image-versions.dev"), "TELEGRAM_BOT_TAG") == "dev-0123456"
