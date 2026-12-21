"""Guard #4531: холодный старт Sound Pi переживает неготовый zenoh-роутер.

Проверяет поля compose и юнита (поведение конфигурации, не тексты комментариев):
окно ожидания healthy у роутера не меньше порога, юнит повторяет запуск и ждёт сеть/время.
"""

from __future__ import annotations

import configparser
import re
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
COMPOSE = REPO_ROOT / "docker" / "sound" / "docker-compose.yaml"
UNIT = REPO_ROOT / "host" / "sound" / "robbox-sound.service"

# Замер 07.11: на холодном старте роутер не успел за 30 + 20 x 5 = 130 с.
MIN_WAIT_SECONDS = 180
# Замер 21.12.2026 (включение питания): адрес eth0 по DHCP — на 47-й секунде загрузки Sound Pi.
ETH0_ADDRESS_SECONDS = 47


def _seconds(value: str) -> int:
    m = re.fullmatch(r"(\d+)(s|m)?", str(value).strip())
    assert m, f"не умею разобрать длительность {value!r}"
    return int(m.group(1)) * (60 if m.group(2) == "m" else 1)


def _unit() -> configparser.ConfigParser:
    cp = configparser.ConfigParser(strict=False, interpolation=None)
    cp.optionxform = str
    cp.read(UNIT, encoding="utf-8")
    return cp


def test_zenoh_router_waits_long_enough_for_cold_start() -> None:
    hc = yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))["services"]["zenoh-router"]["healthcheck"]
    window = _seconds(hc["start_period"]) + hc["retries"] * _seconds(hc["interval"])
    assert window >= MIN_WAIT_SECONDS, f"окно ожидания роутера {window} с < {MIN_WAIT_SECONDS} с"


def test_zenoh_router_waits_for_eth0_address_inside_health_window() -> None:
    """Включение питания 21.12.2026: адрес eth0 пришёл на 47-й секунде загрузки, zenohd до этого выходил сразу
    (8 перезапусков), и `compose up` юнита дважды упал. Старт роутера ждёт адрес сам; ждать он должен дольше замера
    и меньше окна healthcheck — иначе compose объявит роутер unhealthy раньше, чем скрипт запустит zenohd."""
    router = yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))["services"]["zenoh-router"]
    env = dict(item.split("=", 1) for item in router["environment"])
    default = re.fullmatch(r"\$\{ZENOH_LISTEN_WAIT_S:-(\d+)\}", env["ZENOH_LISTEN_WAIT_S"])
    assert default, env["ZENOH_LISTEN_WAIT_S"]
    wait = int(default.group(1))
    hc = router["healthcheck"]
    window = _seconds(hc["start_period"]) + hc["retries"] * _seconds(hc["interval"])
    assert wait >= 2 * ETH0_ADDRESS_SECONDS, f"ожидание адреса {wait} с — меньше двух замеров по {ETH0_ADDRESS_SECONDS} с"
    assert wait < window, f"ожидание адреса {wait} с не меньше окна healthcheck {window} с"


def test_unit_retries_after_failed_compose_up() -> None:
    svc = _unit()["Service"]
    assert svc["Restart"] == "on-failure"
    assert 1 <= _seconds(svc["RestartSec"]) <= 60
    assert _unit()["Unit"]["StartLimitIntervalSec"] == "0", "лимит повторов не должен оставить юнит в failed"


def test_unit_waits_for_network_and_time_sync() -> None:
    unit = _unit()["Unit"]
    for target in ("network-online.target", "time-sync.target"):
        assert target in unit["After"].split(), f"{target} нет в After="
        assert target in unit["Wants"].split(), f"{target} нет в Wants= (одного After мало)"


def test_failed_docker_start_does_not_cancel_the_unit() -> None:
    """#5324, Vision Pi 10.12.2026: с Requires=docker.service сбой первого старта docker отменял юнит
    («Dependency failed»), и повторов не было. Нужны порядок (After=) и мягкая зависимость (Wants=)."""
    unit = _unit()["Unit"]
    assert "docker.service" in unit["After"].split()
    assert "docker.service" in unit["Wants"].split()
    for hard in ("Requires", "BindsTo", "Requisite"):
        assert "docker.service" not in unit.get(hard, "").split(), f"{hard}=docker.service отменяет юнит при сбое docker"


def test_unit_starts_without_network_pull() -> None:
    svc = _unit()["Service"]
    assert svc["Type"] == "oneshot"
    assert "up -d" in svc["ExecStart"] and "--pull never" in svc["ExecStart"]
    assert svc["ExecStop"].endswith("compose down")
