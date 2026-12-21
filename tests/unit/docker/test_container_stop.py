"""Каждый контейнер робота останавливается по ``docker stop``, а не по таймауту (#5340).

``docker stop`` и ``compose down`` шлют сигнал только PID 1 контейнера. PID 1 пространства имён получает лишь
те сигналы, на которые сам поставил обработчик (``pid_namespaces(7)``). Замер 09.12.2026, деплой 48428607848:
23 контейнера из 29 SIGTERM не услышали, простояли 20 с и получили SIGKILL — шаг остановки занял 42–63 с на
плату, узлы завершались без своих деструкторов.

Тест сам выясняет, что станет PID 1 сервиса (по ``entrypoint``, ``command`` и стартовому скрипту), и требует
настройку compose под этот случай:

==========  ==========================================  ===================================================
PID 1       Пример                                      Что нужно в compose
==========  ==========================================  ===================================================
``self``    скрипт с ``trap … TERM``, узел с своим      ничего: SIGTERM доходит и обрабатывается
            обработчиком SIGTERM
``image``   cadvisor, promtail, ollama                  ничего: программы на Go ловят SIGTERM сами
``plain``   ``/zenohd``, python-скрипт, bash без trap   ``init: true`` — сигнал получает уже не PID 1
``launch``  ``exec ros2 launch …``                      ``stop_signal: SIGINT`` — launch гасит узлы и ждёт
``run``     ``exec ros2 run …``                         ``init: true``, ``stop_signal: SIGINT`` и
                                                        ``TINI_KILL_PROCESS_GROUP=1``: обёртка ``ros2 run``
                                                        сигнал узлу не передаёт, его получает вся группа
==========  ==========================================  ===================================================

SIGINT, а не SIGTERM: узел rclpy на rmw_zenoh (rclpy 3.3.22, rmw_zenoh_cpp 0.1.11) по SIGTERM закрывает
сессию и остаётся в ``spin``; по SIGINT выходит за доли секунды. Опыты — в описании PR.

Исключение — клиенты службы ``hailort_service`` (том ``/tmp/hailort_uds.sock``): им ``stop_signal: SIGKILL``.
Штатный выход клиента HailoRT 4.24 роняет службу на хосте с SIGSEGV; убитого клиента служба переживает
(«Client disconnected»). Замер 10.12.2026: три остановки по SIGINT — три падения службы, до этого месяц
остановок по SIGKILL — ни одного (#5365). Другим сервисам SIGKILL запрещён: это отказ от штатной остановки.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
ROLES = ("main", "vision", "sound")
GROUP_ENV = "TINI_KILL_PROCESS_GROUP=1"
# Обёртки, которые делают `exec "$@"` и PID 1 не остаются.
WRAPPERS = {"/ros_scripts/ros_with_namespace.sh", "/bin/bash", "/bin/sh", "bash", "sh"}
# Сторонние образы без своего entrypoint в compose: программа образа ловит SIGTERM сама.
IMAGES_THAT_HANDLE_SIGTERM = (
    "gcr.io/cadvisor/cadvisor",
    "ghcr.io/google/cadvisor",
    "grafana/promtail",
    "ollama/ollama",
)
# Сокет службы hailort_service на хосте. Сервис с таким томом — клиент HailoRT.
HAILORT_SOCKET = "/tmp/hailort_uds.sock"
TRAP_TERM = re.compile(r"^\s*trap\b.*\bTERM\b", re.MULTILINE)
EXEC_LINE = re.compile(r"^\s*exec\s+(.+)$", re.MULTILINE)
SIGTERM_HANDLER = re.compile(r"signal\.signal\(\s*signal\.SIGTERM")

# Опорные сервисы: если разбор сломается и начнёт считать всё подряд «self», тест это покажет.
KNOWN = {
    ("main", "zenoh-router"): "plain",
    # Lyrical (#6302): start_twist_mux.sh держит twist_mux и twist_stamper и сам пересылает им остановку.
    ("main", "twist-mux"): "self",
    ("main", "ros2-control"): "run",
    ("main", "imu-filter"): "run",
    ("main", "perception"): "launch",
    ("main", "lslidar"): "launch",
    ("main", "teleop"): "plain",
    ("main", "rtabmap"): "self",
    ("main", "nav2"): "self",
    ("main", "proximity-guard"): "self",
    ("main", "health-agent"): "plain",
    ("main", "cadvisor"): "image",
    ("vision", "oak-d"): "self",
    ("vision", "led-matrix"): "launch",
    ("vision", "ceiling-camera"): "run",
    ("sound", "supercollider"): "plain",
    ("sound", "voice-assistant"): "launch",
    ("sound", "telegram-bot"): "run",
    ("sound", "sensor-bridge"): "run",
    ("sound", "health-alert"): "plain",
}


def _services(role: str) -> dict:
    compose = yaml.safe_load((REPO / "docker" / role / "docker-compose.yaml").read_text(encoding="utf-8"))
    return compose["services"]


def _argv(service: dict) -> list[str]:
    """Что compose запускает в контейнере: entrypoint и command одним списком слов."""
    words: list[str] = []
    for key in ("entrypoint", "command"):
        value = service.get(key)
        if isinstance(value, str):
            words += value.split()
        elif isinstance(value, list):
            words += [str(item) for item in value]
    return words


def _host_file(role: str, service: dict, container_path: str) -> Path | None:
    """Файл репозитория, который bind-mount сервиса кладёт по этому пути в контейнере."""
    for volume in service.get("volumes", []):
        if not isinstance(volume, str) or not volume.startswith("."):
            continue
        parts = volume.split(":")
        if len(parts) < 2:
            continue
        host, mounted = parts[0], parts[1].rstrip("/")
        if container_path == mounted or container_path.startswith(mounted + "/"):
            candidate = (REPO / "docker" / role / host / container_path.removeprefix(mounted).lstrip("/")).resolve()
            if candidate.is_file():
                return candidate
    return None


def _python_handles_sigterm(source: Path | None) -> bool:
    return bool(source and SIGTERM_HANDLER.search(source.read_text(encoding="utf-8")))


def _module_file(module: str) -> Path | None:
    """``pkg.mod`` → ``src/pkg/pkg/mod.py``: так лежат узлы Python этого репозитория."""
    top = module.split(".")[0]
    candidate = REPO / "src" / top / Path(*module.split(".")).with_suffix(".py")
    return candidate if candidate.is_file() else None


def _kind_of_command(role: str, service: dict, command: str) -> str:
    """Класс одной командной строки (строка `exec …` скрипта или содержимое `bash -c`)."""
    words = command.replace("\\", " ").split()
    if words[:2] == ["ros2", "run"] or " ros2 run " in f" {command} ":
        return "run"
    if words[:2] == ["ros2", "launch"] or " ros2 launch " in f" {command} ":
        return "launch"
    if words and words[0].startswith("python"):
        if "-m" in words:
            module = words[words.index("-m") + 1]
            return "self" if _python_handles_sigterm(_module_file(module)) else "plain"
        script = next((word for word in words[1:] if word.endswith(".py")), None)
        return "self" if script and _python_handles_sigterm(_host_file(role, service, script)) else "plain"
    return "plain"


def _kind_of_script(role: str, service: dict, script: Path) -> str:
    text = script.read_text(encoding="utf-8")
    if TRAP_TERM.search(text):
        return "self"
    kinds = {_kind_of_command(role, service, line) for line in EXEC_LINE.findall(text)}
    # Несколько веток `exec`: нужна настройка под самую требовательную из них.
    for kind in ("run", "launch", "self"):
        if kind in kinds:
            return kind
    return "plain"


def pid1_kind(role: str, name: str, service: dict) -> str:
    argv = _argv(service)
    if not any(word.startswith("/") or word in WRAPPERS for word in argv):
        image = str(service.get("image", ""))
        assert image.startswith(IMAGES_THAT_HANDLE_SIGTERM), (
            f"docker/{role}: сервис {name} запускает программу образа {image}. Проверьте, что она выходит по "
            "SIGTERM, и добавьте образ в IMAGES_THAT_HANDLE_SIGTERM — или дайте сервису `init: true`"
        )
        return "image"
    rest = list(argv)
    while rest and rest[0] in WRAPPERS:
        rest.pop(0)
    assert rest, f"docker/{role}: у сервиса {name} после обёрток нет команды: {argv}"
    if rest[0] == "-c":
        return _kind_of_command(role, service, " ".join(rest[1:]))
    if rest[0].endswith(".sh"):
        script = _host_file(role, service, rest[0])
        assert script, f"docker/{role}: стартовый скрипт {rest[0]} сервиса {name} не найден среди его volumes"
        return _kind_of_script(role, service, script)
    return _kind_of_command(role, service, " ".join(rest))


def _environment(service: dict) -> list[str]:
    environment = service.get("environment") or []
    if isinstance(environment, dict):
        return [f"{key}={value}" for key, value in environment.items()]
    return [str(item) for item in environment]


def _is_hailort_client(service: dict) -> bool:
    """Сервис подключает сокет службы ``hailort_service`` — значит, держит в ней конвейер HailoRT."""
    return any(
        isinstance(volume, str) and volume.split(":")[0] == HAILORT_SOCKET for volume in service.get("volumes", [])
    )


def _missing(kind: str, service: dict) -> list[str]:
    """Каких строк compose не хватает сервису с таким PID 1."""
    if _is_hailort_client(service):
        # Штатный выход клиента роняет службу на хосте (#5365): клиента только убивать.
        return [] if service.get("stop_signal") == "SIGKILL" else ["stop_signal: SIGKILL (клиент hailort_service)"]
    need: list[str] = []
    if kind in ("plain", "run") and service.get("init") is not True:
        need.append("init: true")
    if kind in ("launch", "run") and service.get("stop_signal") != "SIGINT":
        need.append("stop_signal: SIGINT")
    if kind == "run" and GROUP_ENV not in _environment(service):
        need.append(f"environment: - {GROUP_ENV} (якорь *stop-process-group)")
    return need


@pytest.mark.parametrize("role", ROLES)
def test_every_service_hears_docker_stop(role: str) -> None:
    problems = {}
    for name, service in _services(role).items():
        kind = pid1_kind(role, name, service)
        if missing := _missing(kind, service):
            problems[name] = f"PID 1 — {kind}, не хватает: {', '.join(missing)}"
    assert not problems, (
        f"docker/{role}/docker-compose.yaml: эти сервисы `docker stop` не услышат и будут убиты по таймауту: "
        f"{problems}. Пояснение — в начале compose-файла, раздел «Остановка контейнера»"
    )


def test_sigkill_only_for_hailort_clients() -> None:
    """SIGKILL — не способ «починить» остановку: он разрешён только клиентам ``hailort_service``."""
    clients = set()
    for role in ROLES:
        for name, service in _services(role).items():
            if _is_hailort_client(service):
                clients.add((role, name))
            else:
                assert service.get("stop_signal") != "SIGKILL", (
                    f"docker/{role}: сервис {name} останавливается по SIGKILL, а клиентом hailort_service не "
                    "является. Настройте штатную остановку по его PID 1 (раздел «Остановка контейнера»)"
                )
    # Правило не пустое: если том сокета переименуют, тест это покажет, а не станет молча зелёным.
    assert clients == {("vision", "vision-hailo"), ("vision", "vision-face")}


@pytest.mark.parametrize("role", ROLES)
def test_group_signal_only_with_init(role: str) -> None:
    """``TINI_KILL_PROCESS_GROUP`` читает docker-init: без ``init: true`` переменная ничего не делает."""
    orphans = [
        name
        for name, service in _services(role).items()
        if GROUP_ENV in _environment(service) and service.get("init") is not True
    ]
    assert not orphans, f"docker/{role}: {GROUP_ENV} без `init: true` у {orphans}"


def test_classifier_still_tells_the_classes_apart() -> None:
    seen = {
        (role, name): pid1_kind(role, name, service)
        for role in ROLES
        for name, service in _services(role).items()
        if (role, name) in KNOWN
    }
    assert seen == KNOWN


def test_self_handling_is_backed_by_the_script_or_the_node() -> None:
    """«Сам ловит SIGTERM» — это trap в скрипте или обработчик в узле, а не отсутствие находок разбора."""
    for role in ROLES:
        for name, service in _services(role).items():
            if pid1_kind(role, name, service) != "self":
                continue
            script_path = next((word for word in _argv(service) if word.endswith(".sh") and word not in WRAPPERS), None)
            script = _host_file(role, service, script_path) if script_path else None
            assert script, f"docker/{role}: {name} отнесён к self, а стартового скрипта нет"
            text = script.read_text(encoding="utf-8")
            if TRAP_TERM.search(text):
                continue
            modules = re.findall(r"exec\s+python3\s+-m\s+([\w.]+)", text)
            assert modules and all(
                _python_handles_sigterm(_module_file(module)) for module in modules
            ), f"docker/{role}: {name} отнесён к self, но ни trap в {script.name}, ни обработчика SIGTERM в узле нет"
