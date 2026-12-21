"""Сторож старта в Dockerfile служб, которые стартуют через `ros2 launch` (#6302).

``ros2 launch`` исполняет файл запуска в своём процессе. Если файл или то, что он импортирует при чтении, не видит тот
интерпретатор, которым пойдёт ``ros2``, контейнер падает на старте, а сборка зелёная (так на Lyrical не стартовал бы
голос — находка Зуба, доска KEK 20:02Z 19.12). Поэтому Dockerfile такой службы при сборке читает тот же файл запуска:
``ros2 launch <то же, что в стартовом скрипте> --show-args``.

Тест держит сторож в лад со стартовым скриптом: сменили файл запуска в скрипте — сторож обязан смениться с ним. Файл
запуска, которого в образе нет (у ``lslidar``, ``oak-d``, ``ceiling-camera`` его монтирует compose из ``config``),
сторож подключает из контекста сборки ``RUN --mount=type=bind``: источник берётся из контекста службы
(``docker/build-manifest.yaml``) и должен пройти через ``.dockerignore`` этого контекста.

Старт — ``exec ros2 launch …`` или ``ros2 launch … &`` в фоне рядом со сторожем (``oak-d``, ``ceiling-camera``);
аргументы в массиве bash (``exec ros2 launch "${LAUNCH_ARGS[@]}"``) раскрываются до первой строки массива — пакета
и файла запуска. Новая служба со стартом через ``ros2 launch`` — строка в ``SERVICES``; у одного образа может быть
несколько стартовых скриптов (``vision-face`` в compose идёт на образе ``vision-hailo``).
"""

import fnmatch
import re
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
MANIFEST = ROOT / "docker" / "build-manifest.yaml"

# служба манифеста -> стартовые скрипты её образа, в каждом один `ros2 launch`
SERVICES = {
    "perception": ("docker/main/scripts/perception/start_perception.sh",),
    "lslidar": ("docker/main/scripts/lslidar/start_lslidar.sh",),
    "oak-d": ("docker/vision/scripts/oak-d/start_oak_d.sh",),
    "ceiling-camera": ("docker/vision/scripts/ceiling-camera/start_ceiling_camera.sh",),
    "led-matrix": ("docker/vision/scripts/led_matrix/start_led_matrix.sh",),
    "vision-hailo": (
        "docker/vision/scripts/vision-hailo/start_vision_hailo.sh",
        "docker/vision/scripts/vision-hailo/start_vision_face.sh",
    ),
}
CASES = [
    pytest.param(service, script, id=f"{service}:{Path(script).name}")
    for service, scripts in sorted(SERVICES.items())
    for script in scripts
]

# `[exec] ros2 launch <аргументы> [>> журнал] [2>&1] [&]`
_LAUNCH = re.compile(r"^\s*(?:exec\s+)?ros2 launch (?P<args>.+?)(?:\s+>>?\s*\S+)?(?:\s+2>&1)?(?:\s+&)?\s*$", re.M)
_ARRAY = re.compile(r'^"\$\{(?P<name>\w+)\[@\]\}"$')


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
    """Аргументы `ros2 launch` стартового скрипта (одна строка); массив bash — его первая строка."""
    text = (ROOT / start_script).read_text(encoding="utf-8")
    found = [match.group("args") for match in _LAUNCH.finditer(text)]
    assert len(found) == 1, f"{start_script}: ожидался один `ros2 launch`, найдено {len(found)}"
    args = found[0]
    assert not args.endswith("\\"), f"{start_script}: аргументы на нескольких строках — тест их не разбирает"
    array = _ARRAY.match(args)
    if array:
        body = re.search(rf"^\s*{array['name']}=\((?P<body>.*?)^\s*\)\s*$", text, re.M | re.S)
        assert body, f"{start_script}: `ros2 launch` берёт массив {array['name']}, а его объявления `=( … )` нет"
        items = [line.strip() for line in body["body"].splitlines() if line.strip() and not line.strip().startswith("#")]
        assert items, f"{start_script}: массив {array['name']} пуст"
        args = items[0]
    return args


def _guard(service: str, start_script: str) -> tuple[str, str]:
    args = _launch_args(start_script)
    dockerfile = ROOT / _manifest_service(service)["dockerfile"]
    guards = [line for line in _instructions(dockerfile) if f"ros2 launch {args} --show-args" in line]
    return args, guards[0] if len(guards) == 1 else ""


@pytest.mark.parametrize(("service", "start_script"), CASES)
def test_dockerfile_reads_the_launch_file_of_the_start_script(service: str, start_script: str) -> None:
    args, guard = _guard(service, start_script)
    assert guard.startswith("RUN "), (
        f"{service}: в Dockerfile нет сторожа `ros2 launch {args} --show-args` — образ соберётся зелёным, "
        "а контейнер упадёт на старте, если файл запуска не читается"
    )


@pytest.mark.parametrize(("service", "start_script"), CASES)
def test_launch_file_outside_the_image_is_mounted_from_the_build_context(service: str, start_script: str) -> None:
    args, guard = _guard(service, start_script)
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
