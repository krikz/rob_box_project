"""cAdvisor на трёх платах: видит контейнеры (#3664 п.2) и отдаёт только то, что читаем (#5595, ADR-0180).

Видит контейнеры. cAdvisor <= 0.52.1 ищет слой контейнера в image/overlayfs/layerdb/mounts, а на Docker 29
с containerd image store (Vision, Sound) там пусто: поконтейнерных метрик нет (google/cadvisor#3709, исправлено
в 0.54.0). Проверяем сами compose-файлы: версия образа и тома, без которых cAdvisor не читает ни cgroup, ни
/var/lib/docker.

Отдаёт только CPU и память. Две причины:

* Выдача уходит с робота на площадку по радио (ADR-0180). Замер 23.12.2026, три платы за один опрос, gzip: со
  списком по умолчанию 49 040 байт, с cpu и memory — 24 469. Сеть тоже лишняя: контейнеры сидят в сети хоста, и
  cAdvisor показал бы каждому одни и те же счётчики платы.
* Метрика ``disk`` на хранилище образов containerd обходит корень каждого контейнера со всеми слоями образа
  (#5595). Замер 12.12.2026: 13,5 % ядра и 726 МиБ кеша ядра на Sound Pi, 8,9 % и 338 МиБ на Vision Pi; на
  Main Pi (overlay2) — 0,6 % и 0 МиБ. Второй cAdvisor на Vision Pi без ``disk`` за те же 265 с взял 0,49 с
  процессора против 22,46 с.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
ROLES = ("main", "vision", "sound")
DOCKER29_ROLES = ("vision", "sound")  # на них Docker 29 + containerd snapshotter (измерено 09.11)
FIXED_IN = (0, 54, 0)
REQUIRED_MOUNTS = ("/:/rootfs:ro", "/var/run:/var/run:ro", "/sys:/sys:ro", "/var/lib/docker/:/var/lib/docker:ro")
MONITORING_CONFIG = REPO_ROOT / "docker" / "monitoring" / "config"
#: Кто читает ряды cAdvisor: панели и правила площадки, ТАРС, панель капитана.
READERS = (
    *sorted(MONITORING_CONFIG.rglob("*.json")),
    *sorted(MONITORING_CONFIG.rglob("*.yml")),
    REPO_ROOT / "src/rob_box_mcp_tools/rob_box_mcp_tools/tools/operator_admin.py",
    REPO_ROOT / "src/rob_box_supervisor/rob_box_supervisor/metrics_source.py",
)
#: Эти ряды cAdvisor отдаёт всегда, остальные — по ключу --enable_metrics.
ALWAYS_EXPORTED = {"container_last_seen", "container_start_time_seconds"}
SECONDS = {"s": 1, "m": 60, "h": 3600}


def _cadvisor(role: str) -> dict:
    compose = yaml.safe_load((REPO_ROOT / "docker" / role / "docker-compose.yaml").read_text(encoding="utf-8"))
    return compose["services"]["cadvisor"]


def _version(image: str) -> tuple[int, ...]:
    tag = image.rsplit(":", 1)[1]
    return tuple(int(p) for p in tag.lstrip("v").split("."))


def _seconds(duration: str) -> int:
    return int(duration[:-1]) * SECONDS[duration[-1]]


def _robot_scrape_interval() -> str:
    prometheus = yaml.safe_load((MONITORING_CONFIG / "prometheus.yml").read_text(encoding="utf-8"))
    return next(job for job in prometheus["scrape_configs"] if job["job_name"] == "robot")["scrape_interval"]


@pytest.mark.parametrize("role", DOCKER29_ROLES)
def test_cadvisor_version_understands_containerd_snapshotter(role: str) -> None:
    assert _version(_cadvisor(role)["image"]) >= FIXED_IN


@pytest.mark.parametrize("role", DOCKER29_ROLES)
def test_cadvisor_image_comes_from_registry_that_has_fixed_versions(role: str) -> None:
    # в gcr.io/cadvisor выше 0.52.1 образов нет
    assert _cadvisor(role)["image"].startswith("ghcr.io/google/cadvisor:")


@pytest.mark.parametrize("role", ROLES)
def test_cadvisor_mounts_what_it_needs_to_see_containers(role: str) -> None:
    svc = _cadvisor(role)
    for mount in REQUIRED_MOUNTS:
        assert mount in svc["volumes"], mount
    assert "--docker_only=true" in svc["command"]


@pytest.mark.parametrize("role", ROLES)
def test_cadvisor_exports_only_cpu_and_memory(role: str) -> None:
    """``--enable_metrics`` включает ровно названное и отменяет ``--disable_metrics``."""
    chosen = [arg for arg in _cadvisor(role)["command"] if re.match(r"--(enable|disable)_metrics\b", arg)]

    assert chosen == ["--enable_metrics=cpu,memory"], (
        f"{role}: {chosen}. Новая метрика едет с робота по радио при каждом опросе — нужна ли она всегда, решает "
        "ADR-0180; disk на хранилище containerd к тому же обходит корни всех контейнеров (#5595)"
    )


def test_readers_ask_only_for_the_series_cadvisor_exports() -> None:
    """Панель или правило по выключенной метрике не падает, а молча остаётся пустой."""
    asked: dict[str, str] = {}
    for path in READERS:
        for name in re.findall(r"\bcontainer_[a-z_]+_(?:total|bytes|seconds|seen)\b", path.read_text(encoding="utf-8")):
            asked.setdefault(name, path.relative_to(REPO_ROOT).as_posix())

    assert "container_cpu_usage_seconds_total" in asked, "ни одного запроса к cAdvisor не нашлось: тест смотрит мимо"
    missing = {
        name: reader
        for name, reader in asked.items()
        if name not in ALWAYS_EXPORTED and not name.startswith(("container_cpu_", "container_memory_"))
    }
    assert not missing, f"cAdvisor этого не отдаёт (--enable_metrics=cpu,memory): {missing}"


@pytest.mark.parametrize("role", ROLES)
def test_robot_is_not_scraped_more_often_than_cadvisor_updates(role: str) -> None:
    housekeeping = [arg.split("=", 1)[1] for arg in _cadvisor(role)["command"] if "--housekeeping_interval=" in arg]

    assert housekeeping == [_robot_scrape_interval()], "опрос чаще обновления повторяет по радио те же числа"


def test_rate_windows_hold_enough_scrapes() -> None:
    """``rate()`` по окну, где меньше двух точек, пуст: один пропущенный опрос — и дыра. Держим четыре."""
    shortest = 4 * _seconds(_robot_scrape_interval())
    short = [
        (path.relative_to(REPO_ROOT).as_posix(), window)
        for path in READERS
        for window in re.findall(r"rate\(container_[^\[]*\[(\d+[smh])\]", path.read_text(encoding="utf-8"))
        if _seconds(window) < shortest
    ]

    assert not short, f"окно короче {shortest} с: {short}"
