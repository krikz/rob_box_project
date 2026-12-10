"""docker/build/docker-compose.yaml: что сборочная машина запускает по умолчанию (#5382).

10.12.2026 на katana нашлись два дефекта compose сборочной машины:

* ``build-deepseek-proxy`` перезапускался по кругу с 05.11.2026 (217 812 раз): образ litellm без
  ``LITELLM_MASTER_KEY`` выходит сразу после старта, а интеграционные тесты, которым прокси нужен, выключены;
* ``build-apt-cache`` стоял ``unhealthy`` при исправной работе: проверка здоровья искала файл ``pid``,
  а сервер создаёт ``socket``.
"""

from __future__ import annotations

from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
COMPOSE = REPO / "docker" / "build" / "docker-compose.yaml"
#: Где ищем обращения к прокси: workflow и скрипты CI.
CALLERS = (REPO / ".github" / "workflows", REPO / "scripts" / "ci")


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
