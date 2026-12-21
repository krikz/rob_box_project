"""docker/build/docker-compose.yaml: что сборочная машина запускает по умолчанию (#5382).

10.12.2026 на katana нашлись два дефекта compose сборочной машины:

* ``build-deepseek-proxy`` перезапускался по кругу с 05.11.2026 (217 812 раз): образ litellm без
  ``LITELLM_MASTER_KEY`` выходит сразу после старта, а интеграционные тесты, которым прокси нужен, выключены;
* ``build-apt-cache`` стоял ``unhealthy`` при исправной работе: проверка здоровья искала файл ``pid``,
  а сервер создаёт ``socket``.

19.12.2026 (#6302) нашёлся третий: раннеры сборки — контейнеры и каталога ``/opt/rob_box/vendor`` сборочной
машины не видели. Сборка ``vision-hailo`` брала колесо HailoRT и ``libhailort.so`` из ``/tmp``, куда их когда-то
скопировали руками, а ``/tmp`` система чистит при загрузке: после перезагрузки машины сборка упала бы на хуке.

21.12.2026 (#6302): шаг выкатки «консоль следует за чекаутом» идёт на раннере и двигает стек площадки, а каталога
``/home/ros2/rob_box_site`` раннеры не видели — консоль после каждой выкатки ставили руками.
"""

from __future__ import annotations

from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
COMPOSE = REPO / "docker" / "build" / "docker-compose.yaml"
#: Где ищем обращения к прокси: workflow и скрипты CI.
CALLERS = (REPO / ".github" / "workflows", REPO / "scripts" / "ci")
#: Каталог закрытых артефактов поставщика на сборочной машине (docs/deployment/hailo-vendor-artifacts.md §4.1).
VENDOR_DIR = "/opt/rob_box/vendor"
#: Стек площадки на сборочной машине: умолчание SITE_HOME в scripts/deploy/site_console_follow.py (feature/lyrical).
SITE_DIR = "/home/ros2/rob_box_site"
HAILO_HOOK = REPO / "scripts" / "ci" / "fetch_hailort_wheel.sh"


def _services() -> dict:
    return yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))["services"]


def _depends(service: dict) -> set:
    depends = service.get("depends_on") or []
    return set(depends if isinstance(depends, list) else depends.keys())


def test_deepseek_proxy_does_not_start_by_default():
    """`docker compose up -d` (его делают при пересоздании раннеров) прокси не запускает."""
    assert _services()["deepseek-proxy"].get("profiles") == ["integration"]


def test_nothing_started_by_default_depends_on_a_profile_service():
    """Иначе compose поднял бы сервис профиля вслед за зависимым от него."""
    services = _services()
    optional = {name for name, service in services.items() if service.get("profiles")}
    assert optional == {"deepseek-proxy"}
    for name, service in services.items():
        if name not in optional:
            assert not (_depends(service) & optional), f"{name} зависит от сервиса профиля"


def test_no_workflow_or_ci_script_calls_the_proxy_port():
    """Появится обращение на порт прокси — прокси пора возвращать в запуск по умолчанию."""
    hits = []
    for root in CALLERS:
        for path in sorted(root.rglob("*")):
            if path.is_file() and path.suffix in (".yml", ".yaml", ".sh", ".py") and path != Path(__file__):
                text = path.read_text(encoding="utf-8", errors="replace")
                if "localhost:4000" in text or "127.0.0.1:4000" in text or "host.docker.internal:4000" in text:
                    hits.append(str(path.relative_to(REPO)))
    assert hits == [], hits


def test_apt_cache_healthcheck_asks_the_server_not_a_pid_file():
    test = _services()["apt-cacher-ng"]["healthcheck"]["test"]
    assert test[0] == "CMD-SHELL"
    command = test[1]
    assert "pid" not in command, "образ sameersbn файла pid не создаёт — проверка всегда красная"
    assert "http://127.0.0.1:3142/" in command and command.rstrip().endswith("|| exit 1")
    assert command.split()[0] == "wget", "в образе есть wget; curl, nc и python3 в нём нет"


def _runner_labels(service: dict) -> set:
    for item in service.get("environment") or []:
        name, _, value = str(item).partition("=")
        if name == "LABELS":
            return set(value.split(","))
    return set()


def _build_runners() -> dict:
    """Раннеры, на которых идут сборки образов: метка rob-box."""
    return {name: service for name, service in _services().items() if "rob-box" in _runner_labels(service)}


def test_every_build_runner_sees_the_vendor_directory_read_only():
    """Сборку может взять любой раннер с меткой rob-box: каталог нужен каждому, и только для чтения."""
    runners = _build_runners()
    assert len(runners) >= 2, sorted(runners)
    for name, service in runners.items():
        assert f"{VENDOR_DIR}:{VENDOR_DIR}:ro" in service["volumes"], f"{name}: {service['volumes']}"


def test_the_e2e_runner_is_not_a_build_runner():
    """Раннер e2e образы не собирает: каталог поставщика ему не нужен, и проверка выше его не касается."""
    assert "github-runner-e2e" not in _build_runners()


def test_the_hailo_hook_reads_the_directory_the_runners_mount():
    """Хук и compose называют один каталог: разойдутся — хук снова останется с одним /tmp."""
    assert f'"{VENDOR_DIR}/${{f}}"' in HAILO_HOOK.read_text(encoding="utf-8")


def test_every_build_runner_sees_the_site_stack_writable_at_the_same_path():
    """Шаг консоли выкатки двигает клон стека площадки и пишет site.env: каталог нужен на запись и тем же путём —
    пути томов compose площадки разворачивает демон машины, а не раннер."""
    for name, service in _build_runners().items():
        volumes = service["volumes"]
        assert f"{SITE_DIR}:{SITE_DIR}" in volumes, f"{name}: {volumes}"
        assert f"{SITE_DIR}:{SITE_DIR}:ro" not in volumes, name


def test_the_e2e_runner_does_not_get_the_site_stack():
    volumes = _services()["github-runner-e2e"]["volumes"]
    assert not [volume for volume in volumes if str(volume).startswith(SITE_DIR)], volumes
