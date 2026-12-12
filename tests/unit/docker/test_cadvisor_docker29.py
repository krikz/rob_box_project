"""Guard #3664 п.2: cAdvisor должен видеть контейнеры на Docker 29 (containerd snapshotter).

cAdvisor <= 0.52.1 ищет слой контейнера в image/overlayfs/layerdb/mounts, а на Docker 29
с containerd image store (Vision, Sound) там пусто: поконтейнерных метрик нет
(google/cadvisor#3709, исправлено в 0.54.0). Проверяем сами compose-файлы: версия образа
и тома, без которых cAdvisor не читает ни cgroup, ни /var/lib/docker.

#5595: на том же хранилище cAdvisor ради метрики ``disk`` обходит корень каждого контейнера со всеми
слоями образа. Замер 12.12.2026: 13,5 % ядра и 726 МиБ кеша ядра на Sound Pi, 8,9 % и 338 МиБ на
Vision Pi; на Main Pi (overlay2) — 0,6 % и 0 МиБ. Второй cAdvisor на Vision Pi с выключенной ``disk``
за те же 265 с взял 0,49 с процессора против 22,46 с.
"""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
DOCKER29_ROLES = ("vision", "sound")  # на них Docker 29 + containerd snapshotter (измерено 09.11)
FIXED_IN = (0, 54, 0)
REQUIRED_MOUNTS = ("/:/rootfs:ro", "/var/run:/var/run:ro", "/sys:/sys:ro", "/var/lib/docker/:/var/lib/docker:ro")
#: Что cAdvisor v0.60.6 выключает сам (`cadvisor --help`, ключ -disable_metrics). Ключ в compose заменяет этот
#: список целиком: имя, которое в нём забыли, включается.
DEFAULT_DISABLED = (
    "advtcp",
    "cpu_topology",
    "cpuset",
    "hugetlb",
    "memory_numa",
    "process",
    "referenced_memory",
    "resctrl",
    "sched",
    "tcp",
    "udp",
)
#: Метрики, которые читают дашборды, проверки и скрипты репозитория: container_cpu_usage_seconds_total,
#: container_memory_working_set_bytes, container_network_receive_bytes_total и соседние.
METRICS_IN_USE = ("cpu", "memory", "network")


def _cadvisor(role: str) -> dict:
    compose = yaml.safe_load((REPO_ROOT / "docker" / role / "docker-compose.yaml").read_text(encoding="utf-8"))
    return compose["services"]["cadvisor"]


def _version(image: str) -> tuple[int, ...]:
    tag = image.rsplit(":", 1)[1]
    return tuple(int(p) for p in tag.lstrip("v").split("."))


def _disabled_metrics(role: str) -> list[str]:
    flags = [arg for arg in _cadvisor(role)["command"] if arg.startswith("--disable_metrics=")]
    assert len(flags) <= 1, f"{role}: ключ --disable_metrics задан {len(flags)} раза — действует последний"
    return flags[0].split("=", 1)[1].split(",") if flags else []


@pytest.mark.parametrize("role", DOCKER29_ROLES)
def test_cadvisor_version_understands_containerd_snapshotter(role: str) -> None:
    assert _version(_cadvisor(role)["image"]) >= FIXED_IN


@pytest.mark.parametrize("role", DOCKER29_ROLES)
def test_cadvisor_image_comes_from_registry_that_has_fixed_versions(role: str) -> None:
    # в gcr.io/cadvisor выше 0.52.1 образов нет
    assert _cadvisor(role)["image"].startswith("ghcr.io/google/cadvisor:")


@pytest.mark.parametrize("role", (*DOCKER29_ROLES, "main"))
def test_cadvisor_mounts_what_it_needs_to_see_containers(role: str) -> None:
    svc = _cadvisor(role)
    for mount in REQUIRED_MOUNTS:
        assert mount in svc["volumes"], mount
    assert "--docker_only=true" in svc["command"]


@pytest.mark.parametrize("role", (*DOCKER29_ROLES, "main"))
def test_cadvisor_on_containerd_storage_does_not_walk_container_roots(role: str) -> None:
    """Версия для хранилища containerd (>= 0.54) идёт с выключенной метрикой disk (#5595).

    Main Pi сейчас на overlay2 и cAdvisor 0.52.1: там обходится только слой записи контейнера. Когда плату
    переведут на новое хранилище и поднимут версию cAdvisor, это правило потребует ключ и у неё.
    """
    if _version(_cadvisor(role)["image"]) < FIXED_IN:
        pytest.skip(f"{role}: cAdvisor до 0.54 хранилище containerd не читает и корни контейнеров не обходит")
    assert "disk" in _disabled_metrics(role), (
        f"{role}: без disk в --disable_metrics cAdvisor раз в минуту обходит корень каждого контейнера: "
        "9–13 % ядра и сотни МиБ кеша ядра на плате"
    )


@pytest.mark.parametrize("role", (*DOCKER29_ROLES, "main"))
def test_disabling_metrics_keeps_the_default_list_and_the_metrics_in_use(role: str) -> None:
    disabled = _disabled_metrics(role)
    if not disabled:
        pytest.skip(f"{role}: ключа --disable_metrics нет, действует список cAdvisor по умолчанию")
    forgotten = sorted(set(DEFAULT_DISABLED) - set(disabled))
    assert not forgotten, f"{role}: ключ заменяет список по умолчанию целиком; не названы: {forgotten}"
    assert not set(METRICS_IN_USE) & set(disabled), f"{role}: выключены метрики, которые читает репозиторий"
    assert len(disabled) == len(set(disabled)), f"{role}: имя повторяется: {disabled}"


def test_both_boards_with_containerd_storage_carry_the_rule() -> None:
    """Правило не должно выродиться в пропуск: на Vision Pi и Sound Pi оно действует сейчас."""
    for role in DOCKER29_ROLES:
        assert _version(_cadvisor(role)["image"]) >= FIXED_IN
        assert "disk" in _disabled_metrics(role)
