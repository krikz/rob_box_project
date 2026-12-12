"""Стек площадки для пробы Э1 (ADR-0178 §4): роутер zenoh площадки и консоль Quest на katana.

Что держат тесты:

* деплой и аудит архитектуры этот стек не подхватывают;
* роутер площадки открыт в сеть одним портом ws — для шлюзов роботов; свои сервисы он принимает на 127.0.0.1;
* порт и протокол роутера площадки те же, что ждёт шлюз робота;
* консоль на площадке запускается тем же образом и той же командой, что на роботе; отличия перечислены;
* без адреса, PIN и ID робота стек не стартует: умолчаний нет.

Проба пары «роутер площадки — шлюз робота» настоящими узлами ROS 2 на ПК — ADR-0178 §7. Docker тестам не нужен.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
SITE = REPO / "docker" / "site"
COMPOSE = SITE / "compose.site.yaml"
ROUTER_CONFIG = SITE / "config" / "zenoh_site_router.json5"
START_SCRIPT = SITE / "scripts" / "start_zenoh_site_router.sh"
SOUND_COMPOSE = REPO / "docker" / "sound" / "docker-compose.yaml"
MAIN_COMPOSE = REPO / "docker" / "main" / "docker-compose.yaml"
GATEWAY_COMPOSE = REPO / "docker" / "main" / "compose.site-gateway.yaml"
GATEWAY_START = REPO / "docker" / "common" / "scripts" / "zenoh-router" / "start_zenoh_site_gateway.sh"

SH = shutil.which("sh")
needs_sh = pytest.mark.skipif(SH is None, reason="нет sh в PATH")

# Чем консоль на площадке отличается от консоли на роботе: переменная -> почему.
QUEST_DIFFERENCES = {
    "ZENOH_LISTEN_IP": "роутер площадки принимает свои сервисы на 127.0.0.1",
    "ZENOH_ROUTER_CHECK_ATTEMPTS": "порт 8000 на katana занят другим сервисом",
    "QUEST_HOST": "имя в сертификате — имя площадки",
    "QUEST_IP": "в сертификате адрес katana, а не Sound Pi",
    "QUEST_PIN": "умолчания нет",
    "ROBOT_ID": "умолчания нет",
}


def _services() -> dict:
    return yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))["services"]


def _environment(service: dict) -> dict[str, str]:
    result = {}
    for item in service["environment"]:
        name, _, value = str(item).partition("=")
        result[name] = value
    return result


def _strip_comments(text: str) -> str:
    return "\n".join(line for line in text.splitlines() if not line.strip().startswith("//"))


def test_deploy_and_audit_do_not_pick_the_site_stack_up() -> None:
    """Они читают docker/*/docker-compose*.y*ml. Стек площадки запускают руками, на katana."""
    assert not re.fullmatch(r"docker-compose.*\.ya?ml", COMPOSE.name)
    assert not list(SITE.glob("docker-compose*.y*ml"))


def test_site_router_opens_one_port_to_the_site_network() -> None:
    text = _strip_comments(ROUTER_CONFIG.read_text(encoding="utf-8"))
    endpoints = re.findall(r'"((?:tcp|ws|tls|quic|udp)/[^"]+)"', text)
    assert endpoints == ["tcp/127.0.0.1:7447", "ws/${ZENOH_SITE_IP}:7448"], endpoints
    assert re.search(
        r'rest: \{ http_port: "127\.0\.0\.1:8002" \}', text
    ), "REST роутера площадки — только 127.0.0.1:8002"
    assert "storage_manager" not in text, "хранилище на роутере подписывает его на весь трафик (#3669)"
    assert "connect" not in text, "роутер площадки сам никуда не подключается"


def test_site_router_port_is_the_one_the_robot_gateway_dials() -> None:
    """Шлюз робота принимает только ws/<адрес>:<порт>; порт в подсказках — порт роутера площадки."""
    assert "ws/?*:?*)" in GATEWAY_START.read_text(encoding="utf-8")
    assert "ws/<адрес роутера площадки>:7448" in GATEWAY_COMPOSE.read_text(encoding="utf-8")
    assert '"ws/${ZENOH_SITE_IP}:7448"' in ROUTER_CONFIG.read_text(encoding="utf-8")


def _zenoh_version(image: str) -> str:
    """Версия zenoh из имени образа роутера: штатного `eclipse/zenoh:<версия>` или своего
    `…:zenoh-router-<версия>-pr<номер>` (ADR-0179)."""
    match = re.fullmatch(r"eclipse/zenoh:(\d+\.\d+\.\d+)", image) or re.search(
        r":zenoh-router-(\d+\.\d+\.\d+)-pr\d+$", image
    )
    assert match, f"имя образа роутера не называет версию zenoh: {image}"
    return match.group(1)


def test_site_router_runs_the_same_zenoh_version_as_the_robot() -> None:
    """Роутер платы — свой образ с исправлением (ADR-0179). Роутер площадки до результата на роботе штатный,
    той же версии."""
    main_router = yaml.safe_load(MAIN_COMPOSE.read_text(encoding="utf-8"))["services"]["zenoh-router"]
    router = _services()["zenoh-site-router"]
    assert router["image"].startswith("eclipse/zenoh:"), router["image"]
    assert _zenoh_version(router["image"]) == _zenoh_version(main_router["image"])
    assert router["init"] is True, "zenohd сам SIGTERM не ловит (#5340)"
    assert router["network_mode"] == "host"
    assert router["logging"]["options"] == {"max-size": "50m", "max-file": "4"}
    assert router["entrypoint"] == ["/bin/sh", "/scripts/" + START_SCRIPT.name]
    assert "./config:/site_config:ro" in router["volumes"] and "./scripts:/scripts:ro" in router["volumes"]
    assert "http://127.0.0.1:8002/@/local/router" in " ".join(router["healthcheck"]["test"])


def test_site_console_is_the_robot_console_with_listed_differences() -> None:
    robot_quest = yaml.safe_load(SOUND_COMPOSE.read_text(encoding="utf-8"))["services"]["quest"]
    site_quest = _services()["quest"]
    assert site_quest["command"] == robot_quest["command"]
    assert site_quest["platform"] == "linux/arm64", "в Э1 консоль — образ робота под эмуляцией"
    robot_environment, site_environment = _environment(robot_quest), _environment(site_quest)
    assert set(site_environment) == set(robot_environment), (
        "набор переменных консоли на площадке разошёлся с docker/sound/docker-compose.yaml: "
        f"нет {sorted(set(robot_environment) - set(site_environment))}, "
        f"лишние {sorted(set(site_environment) - set(robot_environment))}"
    )
    different = sorted(name for name in site_environment if site_environment[name] != robot_environment[name])
    assert different == sorted(QUEST_DIFFERENCES), different


def test_site_console_mounts_what_the_robot_console_mounts() -> None:
    site_quest = _services()["quest"]
    expected = {
        "../sound/config:/config:ro": REPO / "docker" / "sound" / "config" / "voice_presets.yaml",
        "../common/scripts:/ros_scripts:ro": REPO / "docker" / "common" / "scripts" / "ros_with_namespace.sh",
        "../common/config:/common_config:ro": REPO / "docker" / "common" / "config" / "zenoh_session_config.json5",
        "../sound/scripts/quest:/scripts:ro": REPO / "docker" / "sound" / "scripts" / "quest" / "start_quest.sh",
    }
    for mount, needed_file in expected.items():
        assert mount in site_quest["volumes"], mount
        assert needed_file.is_file(), needed_file
    assert site_quest["depends_on"]["zenoh-site-router"]["condition"] == "service_healthy"
    assert site_quest["restart"] == "no", "проба: упавшую консоль не перезапускаем"


@pytest.mark.parametrize(
    "service,variable",
    [
        ("zenoh-site-router", "ZENOH_SITE_IP"),
        ("quest", "ROBOT_ID"),
        ("quest", "QUEST_PIN"),
        ("quest", "QUEST_IP"),
    ],
)
def test_no_defaults_for_address_pin_and_robot(service: str, variable: str) -> None:
    """Умолчание из стека робота (PIN, адрес Sound Pi) на площадке — чужое значение, с которым стек стартует молча."""
    value = _environment(_services()[service])[variable]
    assert re.fullmatch(r"\$\{[A-Z_]+:\?[^}]+\}", value), f"{service}: {variable}={value}"


def test_image_of_the_site_console_has_no_default_registry_or_tag() -> None:
    image = _services()["quest"]["image"]
    assert image.startswith("${SERVICE_IMAGE_PREFIX:?") and "${QUEST_TAG:?" in image, image


def _start(tmp_path: Path, **environment: str) -> tuple[subprocess.CompletedProcess, Path]:
    rendered = tmp_path / "router.json5"
    variables = {
        "PATH": os.environ.get("PATH", ""),
        "ZENOH_SITE_ROUTER_CONFIG": ROUTER_CONFIG.as_posix(),
        "ZENOH_SITE_ROUTER_CONFIG_OUT": rendered.as_posix(),
        "ZENOH_RENDER_ONLY": "1",
        "ZENOH_SITE_IP": "192.0.2.7",
        **environment,
    }
    result = subprocess.run(
        [SH, START_SCRIPT.as_posix()], env=variables, capture_output=True, text=True, encoding="utf-8", check=False
    )
    return result, rendered


@needs_sh
def test_start_script_puts_the_site_address_into_the_config(tmp_path: Path) -> None:
    result, rendered = _start(tmp_path)
    assert result.returncode == 0, result.stderr
    text = rendered.read_text(encoding="utf-8")
    assert '"ws/192.0.2.7:7448"' in text and '"tcp/127.0.0.1:7447"' in text
    assert "${" not in text


@needs_sh
@pytest.mark.parametrize("address", ["", "katana.local", "0.0.0.0", "192.0.2.7:7448"])
def test_start_script_refuses_a_bad_site_address(tmp_path: Path, address: str) -> None:
    result, rendered = _start(tmp_path, ZENOH_SITE_IP=address)
    assert result.returncode != 0
    assert "ZENOH_SITE_IP" in result.stderr
    assert not rendered.exists()
