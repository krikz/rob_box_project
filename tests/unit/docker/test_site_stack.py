"""Стек площадки для пробы Э1 (ADR-0178 §4): роутер zenoh площадки, его ворота и консоль Quest на katana.

Что держат тесты:

* деплой и аудит архитектуры этот стек не подхватывают;
* роутер площадки в сеть не слушает: и свои сервисы, и шлюзы роботов он принимает на 127.0.0.1;
* в сеть площадки открыт один порт — ворота; они пускают только адреса роботов, остальным отвечают 403;
* порт и протокол ворот те же, что ждёт шлюз робота;
* консоль живёт только здесь: на роботе её нет с #5848 (ADR-0178 Э3); набор её переменных закреплён списком;
* без адреса, списка адресов роботов, PIN и ID робота стек не стартует: умолчаний нет.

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
GATE_CONFIG = SITE / "config" / "Caddyfile.gate"
GATE_START = SITE / "scripts" / "start_site_gate.sh"
MAIN_COMPOSE = REPO / "docker" / "main" / "docker-compose.yaml"
GATEWAY_COMPOSE = REPO / "docker" / "main" / "compose.site-gateway.yaml"
GATEWAY_START = REPO / "docker" / "common" / "scripts" / "zenoh-router" / "start_zenoh_site_gateway.sh"

SH = shutil.which("sh")
needs_sh = pytest.mark.skipif(SH is None, reason="нет sh в PATH")

# Окружение консоли площадки: переменная -> кто её читает. До #5848 набор сверялся с сервисом quest на Sound Pi;
# консоли на роботе больше нет, и эталон — этот список. Новая переменная консоли — сюда и в compose.site.yaml.
SITE_CONSOLE_ENVIRONMENT = {
    "ROS_DOMAIN_ID": "ROS 2",
    "ROS_DISTRO": "start_quest.sh: source /opt/ros/$ROS_DISTRO",
    "RMW_IMPLEMENTATION": "ROS 2: rmw_zenoh",
    "ROS_AUTOMATIC_DISCOVERY_RANGE": "ROS 2",
    "ROBOT_ID": "ros_with_namespace.sh: пространство имён сессии zenoh — какого робота смотрит консоль; умолчания нет",
    "ZENOH_SESSION_CONFIG_URI": "rmw_zenoh: конфиг сессии из шаблона docker/common",
    "ZENOH_LISTEN_IP": "шаблон сессии: роутер площадки принимает свои сервисы на 127.0.0.1",
    "ZENOH_ROUTER_CHECK_ATTEMPTS": "start_quest.sh: сколько раз ждать REST роутера",
    "ZENOH_ROUTER_REST_URL": "start_quest.sh: REST роутера площадки, порт 8002 (8000 на katana занят)",
    "PYTHONUNBUFFERED": "журнал узла без буфера",
    "ROB_BOX_VOICE_PRESETS_YAML": "ws_server: белый список стилей голоса",
    "QUEST_HOST": "start_quest.sh: имя в сертификате — имя площадки",
    "QUEST_IP": "start_quest.sh: адрес katana в сертификате; умолчания нет",
    "CERT_DAYS": "start_quest.sh: срок сертификата",
    "WS_PORT": "start_quest.sh и Caddyfile: порт WebSocket узла",
    "WS_HOST": "start_quest.sh: WebSocket узла слушает только 127.0.0.1 — вход шлема через Caddy",
    "QUEST_ARBITER_STATE_MAX_AGE_S": "start_quest.sh: срок свежести снимка арбитра — без него руль неизвестен",
    "QUEST_WIFI_IFACE": "start_quest.sh: источник Wi-Fi выключен — это сигнал машины площадки, а не робота",
    "QUEST_PIN": "quest_node: PIN входа; умолчания нет",
}


def _services() -> dict:
    return yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))["services"]


def _environment(service: dict) -> dict[str, str]:
    result = {}
    for item in service["environment"]:
        name, _, value = str(item).partition("=")
        result[name] = value
    return result


def _strip_comments(text: str, marker: str = "//") -> str:
    return "\n".join(line for line in text.splitlines() if not line.strip().startswith(marker))


def test_deploy_and_audit_do_not_pick_the_site_stack_up() -> None:
    """Они читают docker/*/docker-compose*.y*ml. Стек площадки запускают руками, на katana."""
    assert not re.fullmatch(r"docker-compose.*\.ya?ml", COMPOSE.name)
    assert not list(SITE.glob("docker-compose*.y*ml"))


def test_site_router_listens_on_loopback_only() -> None:
    """У роутера нет проверки подлинности: в сеть площадки смотрят ворота, а не он."""
    text = _strip_comments(ROUTER_CONFIG.read_text(encoding="utf-8"))
    endpoints = re.findall(r'"((?:tcp|ws|tls|quic|udp)/[^"]+)"', text)
    assert endpoints == ["tcp/127.0.0.1:7447", "ws/127.0.0.1:7450"], endpoints
    assert "${" not in text, "конфиг роутера без подстановок: его запускает штатная точка входа образа"
    assert re.search(
        r'rest: \{ http_port: "127\.0\.0\.1:8002" \}', text
    ), "REST роутера площадки — только 127.0.0.1:8002"
    assert "storage_manager" not in text, "хранилище на роутере подписывает его на весь трафик (#3669)"
    assert "connect" not in text, "роутер площадки сам никуда не подключается"


def test_gate_port_is_the_one_the_robot_gateway_dials() -> None:
    """Шлюз робота принимает только ws/<адрес>:<порт>; порт в подсказках — порт ворот."""
    assert "ws/?*:?*)" in GATEWAY_START.read_text(encoding="utf-8")
    assert "ws/<адрес роутера площадки>:7448" in GATEWAY_COMPOSE.read_text(encoding="utf-8")
    gate = _strip_comments(GATE_CONFIG.read_text(encoding="utf-8"), "#")
    assert re.search(r"^:7448 \{$", gate, flags=re.MULTILINE), "ворота слушают порт 7448"
    assert "reverse_proxy 127.0.0.1:7450" in gate
    assert '"ws/127.0.0.1:7450"' in ROUTER_CONFIG.read_text(encoding="utf-8")


def test_gate_lets_only_listed_addresses_through() -> None:
    """Кто дошёл до роутера по ws, может публиковать в /cmd_vel_quest: доходить должны только роботы."""
    gate = _strip_comments(GATE_CONFIG.read_text(encoding="utf-8"), "#")
    assert "bind {$ZENOH_SITE_IP}" in gate, "ворота слушают один названный адрес"
    assert "@robots remote_ip {$SITE_ROBOT_ADDRS}" in gate
    proxied = re.search(r"handle @robots \{(.*?)\n    \}", gate, flags=re.DOTALL)
    assert proxied and "reverse_proxy 127.0.0.1:7450" in proxied.group(1), "к роутеру идёт только @robots"
    assert gate.count("reverse_proxy") == 1, "другого пути к роутеру в воротах нет"
    rest = gate[proxied.end() :]
    assert re.search(r"handle \{\s+respond \"[^\"]*\" 403\s+\}", rest), "остальным — 403"
    assert "auto_https off" in gate and "admin off" in gate
    assert "{$SITE_ROBOT_ADDRS:" not in gate and "{$ZENOH_SITE_IP:" not in gate, "умолчаний у адресов нет"


def test_gate_service_guards_the_router() -> None:
    services = _services()
    gate = services["zenoh-site-gate"]
    assert gate["image"].startswith("caddy:2"), gate["image"]
    assert gate["network_mode"] == "host"
    assert gate["restart"] == "unless-stopped"
    assert gate["logging"]["options"] == {"max-size": "50m", "max-file": "4"}
    assert gate["entrypoint"] == ["/bin/sh", "/scripts/" + GATE_START.name]
    assert "./config:/site_config:ro" in gate["volumes"] and "./scripts:/scripts:ro" in gate["volumes"]
    assert gate["depends_on"]["zenoh-site-router"]["condition"] == "service_healthy"
    health = " ".join(gate["healthcheck"]["test"])
    assert ":7448/" in health and "403" in health, "живые ворота отвечают своей машине 403"
    assert "caddy run --config" in GATE_START.read_text(encoding="utf-8")


def _zenoh_version(image: str) -> str:
    """Версия zenoh из имени образа роутера: штатного `eclipse/zenoh:<версия>` или своего
    `…:zenoh-router-<версия>-pr<номер>` (ADR-0179)."""
    match = re.fullmatch(r"eclipse/zenoh:(\d+\.\d+\.\d+)", image) or re.search(
        r":zenoh-router-(\d+\.\d+\.\d+)-pr\d+(?:-amd64)?$", image
    )
    assert match, f"имя образа роутера не называет версию zenoh: {image}"
    return match.group(1)


def test_site_router_runs_the_same_zenoh_version_as_the_robot() -> None:
    """Роутер площадки — тот же рецепт с исправлением возврата ExprId, что у роутера платы (ADR-0179), собранный под
    amd64 (#6219): штатный `eclipse/zenoh` на площадке рос ~1,5 МиБ/ч к лимиту 256 МиБ."""
    main_router = yaml.safe_load(MAIN_COMPOSE.read_text(encoding="utf-8"))["services"]["zenoh-router"]
    router = _services()["zenoh-site-router"]
    board_tag = main_router["image"].rsplit(":", 1)[1]
    assert router["image"] == f"${{SERVICE_IMAGE_PREFIX:?задай реестр образов}}:{board_tag}-amd64", router["image"]
    assert _zenoh_version(router["image"]) == _zenoh_version(main_router["image"])
    assert router["init"] is True, "zenohd сам SIGTERM не ловит (#5340)"
    assert router["network_mode"] == "host"
    assert router["logging"]["options"] == {"max-size": "50m", "max-file": "4"}
    assert "entrypoint" not in router, "конфиг без подстановок: zenohd запускает штатная точка входа образа"
    assert router["command"] == ["-c", "/site_config/" + ROUTER_CONFIG.name]
    assert "./config:/site_config:ro" in router["volumes"]
    assert "http://127.0.0.1:8002/@/local/router" in " ".join(router["healthcheck"]["test"])


def test_site_console_environment_is_pinned() -> None:
    """Набор переменных консоли закреплён списком: на роботе консоли больше нет, сверять не с чем (#5848)."""
    site_quest = _services()["quest"]
    assert site_quest["command"] == ["/ros_scripts/ros_with_namespace.sh", "/bin/bash", "/scripts/start_quest.sh"]
    # По умолчанию — родной образ площадки: новых образов quest под arm64 сборка робота не делает (site_only, #5848).
    assert site_quest["platform"] == "${QUEST_PLATFORM:-linux/amd64}"
    site_environment = _environment(site_quest)
    assert set(site_environment) == set(SITE_CONSOLE_ENVIRONMENT), (
        f"нет {sorted(set(SITE_CONSOLE_ENVIRONMENT) - set(site_environment))}, "
        f"лишние {sorted(set(site_environment) - set(SITE_CONSOLE_ENVIRONMENT))}"
    )

def test_site_console_websocket_is_not_open_to_the_site_network() -> None:
    """WebSocket узла на площадке слушает только петлевой адрес (#5408).

    12.12.2026 на katana консоль из родного образа слушала `0.0.0.0:8766`: контейнер работает в сети хоста, и вход
    без TLS был открыт всей сети площадки в обход Caddy. На плате тот же порт виден только во внутренней сети робота.
    """
    site_environment = _environment(_services()["quest"])
    assert site_environment["WS_HOST"] == "127.0.0.1"
    script = (REPO / "docker" / "sound" / "scripts" / "quest" / "start_quest.sh").read_text(encoding="utf-8")
    assert '-p ws_host:="${WS_HOST:-0.0.0.0}"' in script, "start_quest.sh должен передать WS_HOST узлу"
    # Caddy ходит к узлу по петлевому адресу — вход https от этой правки не зависит.
    caddyfile = (REPO / "docker" / "sound" / "quest" / "Caddyfile").read_text(encoding="utf-8")
    proxied = re.findall(r"reverse_proxy\s+(\S+):8766", caddyfile)
    assert proxied and set(proxied) == {"127.0.0.1"}, proxied
    assert _services()["quest"]["network_mode"] == "host"


def test_site_console_limits_the_age_of_arbiter_snapshots() -> None:
    """Срок свежести снимка арбитра на площадке включён (#5621); умолчание узла и скрипта — срока нет.

    Без срока узел годится для запуска рядом с арбитром на одной машине: там срок дал бы только ложные снятия руля.
    На площадке арбитр слышен через линк Wi-Fi, и без срока консоль держала `ARM` при потерянном роботе.
    Срок не короче трёх секунд: снимок идёт раз в секунду, а шлюз при заторе теряет публикации в сторону
    площадки — одиночная потеря молчанием считаться не должна.
    """
    site_value = _environment(_services()["quest"])["QUEST_ARBITER_STATE_MAX_AGE_S"]
    default = re.fullmatch(r"\$\{QUEST_ARBITER_STATE_MAX_AGE_S:-([0-9.]+)\}", site_value)
    assert default, site_value
    assert 3.0 <= float(default.group(1)) <= 10.0, site_value
    script = (REPO / "docker" / "sound" / "scripts" / "quest" / "start_quest.sh").read_text(encoding="utf-8")
    assert '-p arbiter_state_max_age_s:="${QUEST_ARBITER_STATE_MAX_AGE_S:-0}"' in script, (
        "start_quest.sh должен передать срок узлу; без переменной — 0 (срока нет)"
    )
    node = (REPO / "src" / "rob_box_quest" / "rob_box_quest" / "quest_node.py").read_text(encoding="utf-8")
    assert 'declare_parameter("arbiter_state_max_age_s", 0.0, ' in node, "умолчание узла — срока нет"


def test_site_console_switches_the_wifi_source_off() -> None:
    """На площадке уровень сигнала Wi-Fi в robot_status выключен (#5768).

    Узел читает /proc/net/wireless своей машины. 14.12.2026 консоль площадки показывала на мостике «WI-FI -34 дБм» —
    сигнал katana до точки доступа — и по тому же числу считала бы тревогу «слабый Wi-Fi — связь с роботом
    нестабильна». Как давно робот на связи, мостик показывает по возрасту одометрии (robot_age_ms).
    """
    assert _environment(_services()["quest"])["QUEST_WIFI_IFACE"] == "none"
    wifi = (REPO / "src" / "rob_box_quest" / "rob_box_quest" / "streams" / "wifi.py").read_text(encoding="utf-8")
    assert 'NO_WIFI_SOURCE = "none"' in wifi, "значение стека площадки должно совпадать с тем, что узел считает «источника нет»"
    script = (REPO / "docker" / "sound" / "scripts" / "quest" / "start_quest.sh").read_text(encoding="utf-8")
    assert 'WIFI_ARGS=(-p "wifi_iface:=${QUEST_WIFI_IFACE}")' in script, "start_quest.sh должен передать значение узлу"
    node = (REPO / "src" / "rob_box_quest" / "rob_box_quest" / "quest_node.py").read_text(encoding="utf-8")
    assert 'self.declare_parameter("wifi_iface", "")' in node, "умолчание узла — первый интерфейс"
    assert "read_wifi_rssi(iface=self._wifi_iface)" in node


def test_site_console_mounts_its_scripts_and_configs() -> None:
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
    assert site_quest["restart"] == "unless-stopped", "упавшая консоль поднимается сама (start_quest.sh выходит с кодом 1)"


def test_site_console_waits_for_the_site_router_rest() -> None:
    """start_quest.sh ждёт REST роутера по ZENOH_ROUTER_REST_URL; на площадке это REST роутера площадки."""
    site_environment = _environment(_services()["quest"])
    router_health = " ".join(_services()["zenoh-site-router"]["healthcheck"]["test"])
    assert site_environment["ZENOH_ROUTER_REST_URL"] in router_health
    script = (REPO / "docker" / "sound" / "scripts" / "quest" / "start_quest.sh").read_text(encoding="utf-8")
    assert 'wget -qO- "${ZENOH_ROUTER_REST_URL}"' in script


def test_console_healthcheck_goes_through_the_https_entry() -> None:
    """Проверка здоровья консоли идёт путём шлема: https → Caddy → quest_node.

    12.12.2026 на katana Caddy упал, а контейнер остался healthy: проверка была `pgrep -f 'caddy run' && …`
    в форме CMD-SHELL, и pgrep находил оболочку самой проверки — в её командной строке есть оба шаблона.
    """
    kind, command = _services()["quest"]["healthcheck"]["test"]
    assert kind == "CMD-SHELL"
    assert "pgrep" not in command, "pgrep -f в CMD-SHELL находит оболочку самой проверки"
    assert "curl -fsk" in command and "https://127.0.0.1:8443/healthz" in command, command
    caddyfile = (REPO / "docker" / "sound" / "quest" / "Caddyfile").read_text(encoding="utf-8")
    assert re.search(r"handle /healthz \{\s*reverse_proxy 127\.0\.0\.1:8766", caddyfile), (
        "/healthz должен уходить в quest_node: иначе проверка видит только Caddy"
    )
    assert ":8443" in caddyfile


@pytest.mark.parametrize(
    "service,variable",
    [
        ("zenoh-site-gate", "ZENOH_SITE_IP"),
        ("zenoh-site-gate", "SITE_ROBOT_ADDRS"),
        ("quest", "ROBOT_ID"),
        ("quest", "QUEST_PIN"),
        ("quest", "QUEST_IP"),
    ],
)
def test_no_defaults_for_address_pin_and_robot(service: str, variable: str) -> None:
    """Умолчание из стека робота (PIN, адрес Sound Pi) на площадке — чужое значение, с которым стек стартует молча.
    Умолчание в списке адресов роботов — ворота, открытые не тому."""
    value = _environment(_services()[service])[variable]
    assert re.fullmatch(r"\$\{[A-Z_]+:\?[^}]+\}", value), f"{service}: {variable}={value}"


def test_image_of_the_site_console_has_no_default_registry_or_tag() -> None:
    image = _services()["quest"]["image"]
    assert image.startswith("${SERVICE_IMAGE_PREFIX:?") and "${QUEST_TAG:?" in image, image


def _start_gate(**environment: str) -> subprocess.CompletedProcess:
    variables = {
        "PATH": os.environ.get("PATH", ""),
        "SITE_GATE_CONFIG": GATE_CONFIG.as_posix(),
        "SITE_GATE_CHECK_ONLY": "1",
        "ZENOH_SITE_IP": "192.0.2.7",
        "SITE_ROBOT_ADDRS": "192.0.2.21",
        **environment,
    }
    return subprocess.run(
        [SH, GATE_START.as_posix()], env=variables, capture_output=True, text=True, encoding="utf-8", check=False
    )


@needs_sh
@pytest.mark.parametrize("addresses", ["192.0.2.21", "192.0.2.21 192.0.2.22", "10.0.0.255"])
def test_gate_start_script_accepts_exact_robot_addresses(addresses: str) -> None:
    result = _start_gate(SITE_ROBOT_ADDRS=addresses)
    assert result.returncode == 0, result.stderr
    assert addresses in result.stdout and "192.0.2.7:7448" in result.stdout


@needs_sh
@pytest.mark.parametrize("address", ["", "katana.local", "0.0.0.0", "192.0.2.7:7448", "192.0.2.300"])
def test_gate_start_script_refuses_a_bad_site_address(address: str) -> None:
    result = _start_gate(ZENOH_SITE_IP=address)
    assert result.returncode != 0
    assert "ZENOH_SITE_IP" in result.stderr


@needs_sh
@pytest.mark.parametrize(
    "addresses,reason",
    [
        ("", "не задан"),
        ("   ", "ни одного адреса"),
        ("0.0.0.0", "все адреса"),
        ("192.0.2.0/24", "без маски"),
        ("192.0.2.21,192.0.2.22", "без маски"),
        ("robot-router.lan", "без маски"),
        ("192.0.2.21 192.0.2.999", "без маски"),
        ("192.0.2.7", "самой машины"),
    ],
)
def test_gate_start_script_refuses_an_open_or_wrong_list(addresses: str, reason: str) -> None:
    """Пустой список, «все», сеть целиком или адрес самой машины — это открытые ворота или сломанная проверка."""
    result = _start_gate(SITE_ROBOT_ADDRS=addresses)
    assert result.returncode != 0, result.stdout
    assert "SITE_ROBOT_ADDRS" in result.stderr and reason in result.stderr, result.stderr


@needs_sh
def test_gate_start_script_stops_on_missing_config(tmp_path: Path) -> None:
    result = _start_gate(SITE_GATE_CONFIG=(tmp_path / "нет.Caddyfile").as_posix())
    assert result.returncode != 0
    assert "не найден" in result.stderr
