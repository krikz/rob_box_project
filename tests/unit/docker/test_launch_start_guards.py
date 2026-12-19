"""Сторож старта в Dockerfile служб, которые стартуют `exec ros2 launch` (#6302).

``ros2 launch`` исполняет файл запуска в своём процессе. Если файл или то, что он импортирует при чтении, не видит тот
интерпретатор, которым пойдёт ``ros2``, контейнер падает на старте, а сборка зелёная (так на Lyrical не стартовал бы
голос — находка Зуба, доска KEK 20:02Z 19.12). Поэтому Dockerfile такой службы при сборке читает тот же файл запуска:
``ros2 launch <то же, что в стартовом скрипте> --show-args``.

Тест держит сторож в лад со стартовым скриптом: сменили файл запуска в скрипте — сторож обязан смениться с ним. Файл
запуска, которого в образе нет (у ``lslidar`` его монтирует compose из ``docker/main/config``), сторож подключает из
контекста сборки ``RUN --mount=type=bind``: источник берётся из контекста службы (``docker/build-manifest.yaml``) и
должен пройти через ``.dockerignore`` этого контекста.

Новая служба со стартом ``exec ros2 launch`` — строка в ``SERVICES``.
"""

import fnmatch
import re
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
MANIFEST = ROOT / "docker" / "build-manifest.yaml"

# служба манифеста -> стартовый скрипт с `exec ros2 launch`
SERVICES = {
    "perception": "docker/main/scripts/perception/start_perception.sh",
    "lslidar": "docker/main/scripts/lslidar/start_lslidar.sh",
}


def _manifest_service(name: str) -> dict:
    manifest = yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))
    for pi in manifest["pis"].values():
        if name in pi["services"]:
            return pi["services"][name]
    raise AssertionError(f"{name}: нет в {MANIFEST.relative_to(ROOT)}")


def _instructions(dockerfile: Path) -> list[str]:
    """Инструкции Dockerfile одной строкой каждая, без комментариев и продолжений строк."""
    lines = [line for line in dockerfile.read_text(encoding="utf-8").splitlines() if not line.lstrip().startswith("#")]
    joined = re.sub(r"\\\n", " ", "\n".join(lines))
    return [" ".join(line.split()) for line in joined.splitlines() if line.strip()]


def _launch_args(start_script: str) -> str:
    """Аргументы `exec ros2 launch` стартового скрипта (одна строка)."""
    found = re.findall(r"^\s*exec ros2 launch (.+?)\s*$", (ROOT / start_script).read_text(encoding="utf-8"), re.M)
    assert len(found) == 1, f"{start_script}: ожидался один `exec ros2 launch`, найдено {len(found)}"
    assert not found[0].endswith("\\"), f"{start_script}: аргументы на нескольких строках — тест их не разбирает"
    return found[0]


def _guard(service: str) -> tuple[str, str]:
    args = _launch_args(SERVICES[service])
    dockerfile = ROOT / _manifest_service(service)["dockerfile"]
    guards = [line for line in _instructions(dockerfile) if f"ros2 launch {args} --show-args" in line]
    return args, guards[0] if len(guards) == 1 else ""


@pytest.mark.parametrize("service", sorted(SERVICES))
def test_dockerfile_reads_the_launch_file_of_the_start_script(service: str) -> None:
    args, guard = _guard(service)
    assert guard.startswith("RUN "), (
        f"{service}: в Dockerfile нет сторожа `ros2 launch {args} --show-args` — образ соберётся зелёным, "
        "а контейнер упадёт на старте, если файл запуска не читается"
    )


@pytest.mark.parametrize("service", sorted(SERVICES))
def test_launch_file_outside_the_image_is_mounted_from_the_build_context(service: str) -> None:
    args, guard = _guard(service)
    launch_file = args.split()[0]
    if not launch_file.startswith("/"):
        pytest.skip(f"{service}: файл запуска из пакета в образе ({args})")
    mounts = re.findall(r"--mount=type=bind,source=([^,\s]+),target=([^,\s]+)", guard)
    covering = [(source, target) for source, target in mounts if launch_file.startswith(target.rstrip("/") + "/")]
    assert covering, f"{service}: {launch_file} в образе нет — сторож должен подключить его RUN --mount=type=bind"
    source, target = covering[0]
    context = ROOT / _manifest_service(service).get("build_context", ".")
    in_context = context / source / launch_file[len(target.rstrip("/")) + 1:]
    assert in_context.is_file(), f"{service}: {in_context.relative_to(ROOT)} нет — сторож прочтёт не тот файл"
    dockerignore = context / ".dockerignore"
    if dockerignore.exists():
        rules = [line.strip() for line in dockerignore.read_text(encoding="utf-8").splitlines()
                 if line.strip() and not line.lstrip().startswith("#")]
        relative = in_context.relative_to(context).as_posix()
        included = True
        for rule in rules:
            negate = rule.startswith("!")
            pattern = rule[1:] if negate else rule
            pattern = pattern.rstrip("/")
            parts = relative.split("/")
            prefixes = ["/".join(parts[:n]) for n in range(1, len(parts) + 1)]
            if any(fnmatch.fnmatchcase(prefix, pattern) for prefix in prefixes):
                included = negate
        assert included, (
            f"{service}: {relative} не проходит через {dockerignore.relative_to(ROOT)} — "
            "сборка упадёт «failed to calculate checksum … not found»"
        )
