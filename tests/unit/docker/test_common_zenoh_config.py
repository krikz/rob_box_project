"""Guards for docker/common — общие Zenoh-шаблоны и скрипты всех Pi (ADR-0159 В4, PR-2a).

До PR-2a router/session-конфиги, ``ros_with_namespace.sh`` и старт роутера
лежали двумя копиями (docker/main и docker/vision) и отличались только
адресами. Теперь шаблон один, адреса — ``ZENOH_LISTEN_IP`` /
``ZENOH_CONNECT_ENDPOINTS`` с дефолтами в compose узла.

Тесты исполняют НАСТОЯЩИЕ скрипты (``sh``/``bash``) над НАСТОЯЩИМИ
шаблонами с дефолтами, вычитанными из compose, и сверяют endpoint'ы с
адресами, на которых робот работал до PR-2a (develop @ d79692c15):

* Main Pi:   listen ``tcp/10.1.1.10:7447``, наружу не подключается (#3672): connect - закрытый порт петли
* Vision Pi: listen ``tcp/10.1.1.11:7447``, connect ``tcp/10.1.1.10:7447#iface=eth0``
* сессии нод: ``tcp/<IP узла>:7447`` (до #5417 - с хвостом ``#so_sndbuf=16777216;so_rcvbuf=16777216``)

Плюс гард issue #3669: у роутеров нет ``storage_manager`` на ключ ``robots/**`` —
иначе каждый роутер подписан на весь трафик робота, и соседи шлют ему сырые
кадры камер (~24 МБ/с на роутер) ради in-memory копии, у которой не нашлось потребителей.

Docker не нужен.
"""

from __future__ import annotations

import ipaddress
import os
import re
import shutil
import subprocess
import sys
import threading
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
COMMON = REPO_ROOT / "docker" / "common"
ROUTER_TEMPLATE = COMMON / "config" / "zenoh_router_config.json5"
SESSION_TEMPLATE = COMMON / "config" / "zenoh_session_config.json5"
ROUTER_SCRIPT = COMMON / "scripts" / "zenoh-router" / "start_zenoh_router.sh"
NS_SCRIPT = COMMON / "scripts" / "ros_with_namespace.sh"

EXPECTED = {
    "main": {
        "ip": "10.1.1.10",
        "connect": ["tcp/127.0.0.1:1"],
    },
    "vision": {
        "ip": "10.1.1.11",
        "connect": ["tcp/10.1.1.10:7447#iface=eth0"],
    },
    # ADR-0159 §2.2 вариант Б (В3): прямой линк на Vision + линк на Main.
    "sound": {
        "ip": "10.1.1.12",
        "connect": ["tcp/10.1.1.10:7447#iface=eth0", "tcp/10.1.1.11:7447#iface=eth0"],
    },
}

SH = shutil.which("sh")
BASH = shutil.which("bash")
needs_sh = pytest.mark.skipif(SH is None, reason="нет sh в PATH")
needs_bash = pytest.mark.skipif(BASH is None, reason="нет bash в PATH")


def _compose(pi: str) -> dict:
    with (REPO_ROOT / "docker" / pi / "docker-compose.yaml").open(encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def _interpolate_defaults(value: str) -> str:
    """``${VAR:-default}`` → ``default`` — как compose при пустом окружении."""
    return re.sub(r"\$\{[A-Z_]+:-([^}]*)\}", r"\1", value)


def _env(service: dict) -> dict[str, str]:
    out = {}
    for item in service.get("environment") or []:
        key, _, val = item.partition("=")
        out[key] = _interpolate_defaults(val)
    return out


def _strip_comments(text: str) -> str:
    return "\n".join(re.sub(r"\s*//.*$", "", line) for line in text.splitlines())


def _endpoints(text: str, section: str) -> list[str]:
    """Строки массива ``<section>: { ... endpoints: [ ... ] }`` без комментариев."""
    body = _strip_comments(text)
    m = re.search(rf"\n  {section}: \{{.*?\n    endpoints: \[(.*?)\]", body, re.S)
    assert m, f"не нашёл {section}.endpoints"
    return re.findall(r'"([^"]*)"', m.group(1))


def _render_router(tmp_path: Path, env: dict[str, str]) -> subprocess.CompletedProcess:
    out = tmp_path / "router.json5"
    full_env = {
        "PATH": os.environ.get("PATH", ""),
        "ZENOH_ROUTER_TEMPLATE": ROUTER_TEMPLATE.as_posix(),
        "ZENOH_ROUTER_CONFIG_OUT": out.as_posix(),
        "ZENOH_RENDER_ONLY": "1",
        **env,
    }
    return subprocess.run(
        [SH, ROUTER_SCRIPT.as_posix()], env=full_env, capture_output=True, text=True,
        encoding="utf-8", check=False,
    )


@needs_sh
@pytest.mark.parametrize("pi", sorted(EXPECTED))
def test_router_renders_todays_addresses_from_compose_defaults(pi: str, tmp_path: Path) -> None:
    router_env = _env(_compose(pi)["services"]["zenoh-router"])
    env = {k: router_env[k] for k in ("ZENOH_LISTEN_IP", "ZENOH_CONNECT_ENDPOINTS")}
    res = _render_router(tmp_path, env)
    assert res.returncode == 0, res.stdout + res.stderr
    text = (tmp_path / "router.json5").read_text(encoding="utf-8")
    assert "${" not in text
    assert _endpoints(text, "listen") == [f"tcp/{EXPECTED[pi]['ip']}:7447"]
    assert _endpoints(text, "connect") == EXPECTED[pi]["connect"]


@needs_sh
def test_router_connect_list_with_two_endpoints(tmp_path: Path) -> None:
    """Sound Pi по ADR-0159 §3.2 (вариант Б): два connect-endpoint'а."""
    res = _render_router(tmp_path, {
        "ZENOH_LISTEN_IP": "10.1.1.12",
        "ZENOH_CONNECT_ENDPOINTS": "tcp/10.1.1.10:7447#iface=eth0,tcp/10.1.1.11:7447#iface=eth0",
    })
    assert res.returncode == 0, res.stdout + res.stderr
    text = (tmp_path / "router.json5").read_text(encoding="utf-8")
    assert _endpoints(text, "listen") == ["tcp/10.1.1.12:7447"]
    assert _endpoints(text, "connect") == [
        "tcp/10.1.1.10:7447#iface=eth0", "tcp/10.1.1.11:7447#iface=eth0",
    ]


# Провод робота: здесь стоят роутеры трёх плат.
ROBOT_WIRE = ipaddress.ip_network("10.1.1.0/24")
ENDPOINT = re.compile(r"tcp/(?P<host>[^:/#]+):\d+(?:#.*)?")


@pytest.mark.parametrize("pi", sorted(EXPECTED))
def test_router_never_dials_outside_the_robot(pi: str) -> None:
    """Роутер платы подключается только к соседям по проводу или никуда (#3672).

    Наружу ходит только отдельный шлюз: правила доступа живут в нём, а не в роутере платы (ADR-0178 §2.2).
    Имя вместо IP - тоже отказ: адреса соседей по проводу постоянны, разрешать здесь нечего.
    """
    endpoints = _env(_compose(pi)["services"]["zenoh-router"])["ZENOH_CONNECT_ENDPOINTS"].split(",")
    for endpoint in endpoints:
        match = ENDPOINT.fullmatch(endpoint)
        assert match, f"{pi}: {endpoint!r} - не tcp/<IP>:<порт>"
        address = ipaddress.ip_address(match["host"])
        assert address.is_loopback or address in ROBOT_WIRE, f"{pi}: роутер платы подключается наружу: {endpoint}"


@needs_sh
@pytest.mark.parametrize("env", [
    {"ZENOH_CONNECT_ENDPOINTS": "tcp/10.1.1.10:7447"},
    {"ZENOH_LISTEN_IP": "vision", "ZENOH_CONNECT_ENDPOINTS": "tcp/10.1.1.10:7447"},
    {"ZENOH_LISTEN_IP": "10.1.1.11"},
    {"ZENOH_LISTEN_IP": "10.1.1.11", "ZENOH_CONNECT_ENDPOINTS": "tcp/a:1,"},
    {"ZENOH_LISTEN_IP": "10.1.1.11", "ZENOH_CONNECT_ENDPOINTS": 'tcp/a:1"'},
    {"ROBOT_ID": "", "ZENOH_LISTEN_IP": "10.1.1.10", "ZENOH_CONNECT_ENDPOINTS": "tcp/a:1"},
    {"ZENOH_LISTEN_IP": "10.1.1.12", "ZENOH_CONNECT_ENDPOINTS": "tcp/a:1", "ZENOH_LISTEN_WAIT_S": "3m"},
], ids=["no-listen-ip", "listen-not-ipv4", "no-connect", "empty-item", "quote", "empty-robot-id", "wait-not-seconds"])
def test_router_fails_loudly_on_bad_env(env: dict[str, str], tmp_path: Path) -> None:
    res = _render_router(tmp_path, env)
    assert res.returncode != 0
    assert "ОШИБКА" in res.stderr


# --- Ожидание адреса перед стартом zenohd (Sound Pi, включение питания 21.12.2026) ---------------------------------
#
# У Sound Pi eth0 в netplan необязателен, docker поднимает роутер раньше DHCP, zenohd без адреса выходит.
# Скрипт с ZENOH_LISTEN_WAIT_S > 0 ждёт адрес сам. Тесты исполняют настоящий скрипт до строки `exec /zenohd`;
# команду ip подменяет файл в PATH: адрес в её выводе появляется с заданного вызова.

FAKE_IP = '''#!/bin/sh
# Подмена `ip -4 -o addr show`: строки как у busybox в образе роутера.
calls="$FAKE_IP_STATE/calls"
count=$(cat "$calls" 2>/dev/null || echo 0)
count=$((count + 1))
echo "$count" > "$calls"
echo "1: lo    inet 127.0.0.1/8 scope host lo\\       valid_lft forever preferred_lft forever"
if [ "$count" -ge "$FAKE_IP_UP_FROM_CALL" ]; then
    echo "2: eth0    inet $FAKE_IP_ADDRESS/24 brd 10.1.1.255 scope global dynamic eth0\\       valid_lft 6434sec"
fi
'''

# Нет /zenohd на машине теста: sh отвечает кодом 127 — скрипт дошёл до запуска роутера.
NO_ZENOHD = 127
NEVER = 1_000_000


def _start_router(
    tmp_path: Path, env: dict[str, str], *, up_from_call: int, address: str = "10.1.1.12"
) -> tuple[subprocess.CompletedProcess, int]:
    """Скрипт без ZENOH_RENDER_ONLY. Возвращает результат и число вызовов подменной ip."""
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    fake_ip = bin_dir / "ip"
    fake_ip.write_text(FAKE_IP, encoding="utf-8", newline="\n")
    fake_ip.chmod(0o755)
    full_env = {
        "PATH": bin_dir.as_posix() + os.pathsep + os.environ.get("PATH", ""),
        "ZENOH_ROUTER_TEMPLATE": ROUTER_TEMPLATE.as_posix(),
        "ZENOH_ROUTER_CONFIG_OUT": (tmp_path / "router.json5").as_posix(),
        "ZENOH_LISTEN_IP": "10.1.1.12",
        "ZENOH_CONNECT_ENDPOINTS": "tcp/10.1.1.10:7447#iface=eth0",
        "FAKE_IP_STATE": tmp_path.as_posix(),
        "FAKE_IP_UP_FROM_CALL": str(up_from_call),
        "FAKE_IP_ADDRESS": address,
        **env,
    }
    res = subprocess.run(
        [SH, ROUTER_SCRIPT.as_posix()], env=full_env, capture_output=True, text=True,
        encoding="utf-8", check=False, timeout=60,
    )
    calls = tmp_path / "calls"
    return res, int(calls.read_text(encoding="utf-8")) if calls.exists() else 0


needs_no_zenohd = pytest.mark.skipif(Path("/zenohd").exists(), reason="на машине есть /zenohd: скрипт запустил бы его")


@needs_sh
@needs_no_zenohd
def test_router_waits_until_listen_address_appears(tmp_path: Path) -> None:
    res, _ = _start_router(tmp_path, {"ZENOH_LISTEN_WAIT_S": "30"}, up_from_call=3)
    assert res.returncode == NO_ZENOHD, res.stdout + res.stderr
    lines = res.stdout.splitlines()
    waiting = next(i for i, line in enumerate(lines) if "жду адрес 10.1.1.12" in line)
    arrived = next(i for i, line in enumerate(lines) if "адрес 10.1.1.12 появился через 2 с" in line)
    launch = lines.index("Запуск Zenoh Router...")
    assert waiting < arrived < launch, res.stdout
    assert "нет на интерфейсах" not in res.stderr


@needs_sh
@needs_no_zenohd
def test_router_starts_at_once_when_address_is_already_there(tmp_path: Path) -> None:
    res, _ = _start_router(tmp_path, {"ZENOH_LISTEN_WAIT_S": "30"}, up_from_call=1)
    assert res.returncode == NO_ZENOHD, res.stdout + res.stderr
    assert "Запуск Zenoh Router..." in res.stdout
    assert "жду адрес" not in res.stdout and "появился" not in res.stdout


@needs_sh
@needs_no_zenohd
def test_router_starts_anyway_when_address_never_comes(tmp_path: Path) -> None:
    """Срок вышел — zenohd запускается: причину («Address not available») назовёт он сам, как и раньше."""
    res, _ = _start_router(tmp_path, {"ZENOH_LISTEN_WAIT_S": "2"}, up_from_call=NEVER)
    assert res.returncode == NO_ZENOHD, res.stdout + res.stderr
    assert "адреса 10.1.1.12 нет на интерфейсах за 2 с" in res.stderr
    assert "Запуск Zenoh Router..." in res.stdout
    assert "появился" not in res.stdout


@needs_sh
@needs_no_zenohd
def test_router_wait_does_not_take_a_longer_address_for_its_own(tmp_path: Path) -> None:
    """10.1.1.120 — не 10.1.1.12: сравнение идёт до косой черты маски, а не по началу строки."""
    res, _ = _start_router(tmp_path, {"ZENOH_LISTEN_WAIT_S": "1"}, up_from_call=1, address="10.1.1.120")
    assert res.returncode == NO_ZENOHD, res.stdout + res.stderr
    assert "адреса 10.1.1.12 нет на интерфейсах за 1 с" in res.stderr


@needs_sh
@needs_no_zenohd
@pytest.mark.parametrize("env", [{}, {"ZENOH_LISTEN_WAIT_S": "0"}], ids=["unset", "zero"])
def test_router_does_not_wait_unless_asked(env: dict[str, str], tmp_path: Path) -> None:
    """Main и Vision Pi ожидание не задают: их роутер стартует как раньше, адрес никто не спрашивает."""
    res, ip_calls = _start_router(tmp_path, env, up_from_call=NEVER)
    assert res.returncode == NO_ZENOHD, res.stdout + res.stderr
    assert ip_calls == 0
    assert "жду адрес" not in res.stdout and "нет на интерфейсах" not in res.stderr


@pytest.mark.parametrize("pi", sorted(EXPECTED))
def test_only_sound_router_waits_for_its_address(pi: str) -> None:
    """eth0 необязателен в netplan только у Sound Pi (scripts/setup/setup_node.sh, ADR-0159)."""
    router_env = _env(_compose(pi)["services"]["zenoh-router"])
    if pi == "sound":
        assert int(router_env["ZENOH_LISTEN_WAIT_S"]) > 0
    else:
        assert "ZENOH_LISTEN_WAIT_S" not in router_env


def _ros_services(pi: str) -> dict[str, dict]:
    return {
        name: svc for name, svc in _compose(pi)["services"].items()
        if (svc.get("command") or [None])[0] == "/ros_scripts/ros_with_namespace.sh"
    }


@pytest.mark.parametrize("pi", sorted(EXPECTED))
def test_every_wrapped_service_gets_common_mounts_and_listen_ip(pi: str) -> None:
    services = _ros_services(pi)
    assert services, f"{pi}: не нашёл ни одного сервиса с ros_with_namespace.sh"
    for name, svc in services.items():
        vols = svc.get("volumes") or []
        assert "../common/scripts:/ros_scripts:ro" in vols, f"{pi}/{name}: {vols}"
        assert "../common/config:/common_config:ro" in vols, f"{pi}/{name}: {vols}"
        assert _env(svc).get("ZENOH_LISTEN_IP") == EXPECTED[pi]["ip"], f"{pi}/{name}"


@needs_bash
@pytest.mark.parametrize("pi", sorted(EXPECTED))
def test_session_config_points_at_local_router(pi: str, tmp_path: Path) -> None:
    out = tmp_path / "session.json5"
    env = {
        "PATH": os.environ.get("PATH", ""),
        "ROBOT_ID": "RBXU100001",
        "ZENOH_LISTEN_IP": EXPECTED[pi]["ip"],
        "ZENOH_SESSION_TEMPLATE": SESSION_TEMPLATE.as_posix(),
        "ZENOH_SESSION_CONFIG_OUT": out.as_posix(),
    }
    res = subprocess.run([BASH, NS_SCRIPT.as_posix(), "true"], env=env, capture_output=True,
                         text=True, encoding="utf-8", check=False)
    assert res.returncode == 0, res.stdout + res.stderr
    text = out.read_text(encoding="utf-8")
    assert "${" not in text
    assert _endpoints(text, "connect") == [f"tcp/{EXPECTED[pi]['ip']}:7447"]
    assert re.search(r'^\s*namespace: "robots/RBXU100001",', text, re.M)


@pytest.mark.parametrize("template", [ROUTER_TEMPLATE, SESSION_TEMPLATE], ids=lambda path: path.name)
def test_templates_do_not_pin_socket_buffer_sizes(template: Path) -> None:
    """issue #5417: размер буфера сокета шаблон не задаёт - ни хвостом endpoint'а, ни ключом ``link.tcp``.

    ``#so_sndbuf=16777216;so_rcvbuf=16777216`` стоял в шаблоне сессии с 05.03.2026 как «защита» больших
    сообщений rtabmap. Ядро обрезает заданный размер до ``net.core.wmem_max`` / ``rmem_max`` (на платах 212992)
    и выключает для сокета автоподбор. Узел получал 425984 байта вместо 16 МБ; без параметра ядро даёт на
    передачу 2,6 МБ сразу и 4 МБ под нагрузкой, на приём - до 6 МБ. «Защита» делала буфер меньше, чем он был бы
    без неё (замер на трёх платах 14.12.2026, #5417). Нужен буфер больше - сначала лимиты хоста, потом параметр.
    """
    body = _strip_comments(template.read_text(encoding="utf-8"))
    found = sorted(set(re.findall(r"so_(?:snd|rcv)buf", body)))
    assert not found, (
        f"{template.name}: вернулся размер буфера сокета ({', '.join(found)}). Без поднятых net.core.wmem_max / "
        "rmem_max на платах ядро обрежет его до 425984 байт и выключит автоподбор (#5417)"
    )


@needs_bash
def test_session_wrapper_refuses_to_start_without_listen_ip(tmp_path: Path) -> None:
    env = {
        "PATH": os.environ.get("PATH", ""),
        "ROBOT_ID": "RBXU100001",
        "ZENOH_SESSION_TEMPLATE": SESSION_TEMPLATE.as_posix(),
        "ZENOH_SESSION_CONFIG_OUT": (tmp_path / "s.json5").as_posix(),
    }
    res = subprocess.run([BASH, NS_SCRIPT.as_posix(), "echo", "NODE-STARTED"], env=env,
                         capture_output=True, text=True, encoding="utf-8", check=False)
    assert res.returncode != 0
    assert "NODE-STARTED" not in res.stdout


def _plugins_block(text: str) -> str:
    """Тело ``plugins: { ... }`` верхнего уровня (без комментариев), по счёту скобок."""
    body = _strip_comments(text)
    m = re.search(r"\n  plugins: \{", body)
    assert m, "не нашёл верхнеуровневый plugins"
    depth, start = 1, m.end()
    for i in range(start, len(body)):
        if body[i] == "{":
            depth += 1
        elif body[i] == "}":
            depth -= 1
            if depth == 0:
                return body[start:i]
    raise AssertionError("plugins: не закрыт")


def _top_level_block(text: str, name: str) -> str:
    """Тело ``<name>: { ... }`` верхнего уровня (без комментариев), по счёту скобок."""
    body = _strip_comments(text)
    m = re.search(rf"\n  {name}: \{{", body)
    assert m, f"не нашёл верхнеуровневый {name}"
    depth, start = 1, m.end()
    for i in range(start, len(body)):
        if body[i] == "{":
            depth += 1
        elif body[i] == "}":
            depth -= 1
            if depth == 0:
                return body[start:i]
    raise AssertionError(f"{name}: не закрыт")


@pytest.mark.parametrize("template", [ROUTER_TEMPLATE, SESSION_TEMPLATE], ids=lambda path: path.name)
def test_templates_carry_no_keys_that_zenoh_calls_deprecated(template: Path) -> None:
    """issue #5699: zenoh 1.10.2 на каждый такой ключ пишет WARN при старте КАЖДОГО контейнера.

    ``routing.router.peers_failover_brokering`` и блок ``routing.peer`` (``mode``, ``linkstate``) пришли из
    образца старой версии: zenoh их читает, предупреждает («deprecated and has no effect») и не использует.
    Два предупреждения на контейнер трёх плат забивали отчёт выкатки (#5665). Ключи убраны; тест не даёт
    им вернуться с новой копией образца. Блок ``routing.router.linkstate`` zenoh устаревшим не называет.
    """
    routing = _top_level_block(template.read_text(encoding="utf-8"), "routing")
    assert "peers_failover_brokering" not in routing, (
        f"{template.name}: вернулся routing.router.peers_failover_brokering"
    )
    # Ключи первого уровня блока routing: имя перед «: {» на глубине 0.
    depth, keys = 0, []
    for line in routing.splitlines():
        stripped = line.strip()
        opened = re.match(r"([a-z_]+): \{", stripped)
        if depth == 0 and opened:
            keys.append(opened.group(1))
        depth += stripped.count("{") - stripped.count("}")
    assert "router" in keys and "interests" in keys, f"{template.name}: блок routing разобран неверно: {keys}"
    assert "peer" not in keys, f"{template.name}: вернулся блок routing.peer (mode, linkstate)"


@pytest.mark.parametrize("template", [ROUTER_TEMPLATE, SESSION_TEMPLATE], ids=["router", "session"])
def test_templates_have_no_rules_by_keys_that_never_match(template: Path) -> None:
    """#6441: правила qos.publication по ключам rt/… не совпадали ни с одним ключом темы и не действовали.

    У узла rmw_zenoh ключ темы — <домен>/<тема>/<тип>/<хеш> (Humble 0.1.x и Lyrical 0.10.9), на роутере — с
    приставкой сессии robots/<ROBOT_ID>/…; приставки rt/ нет нигде. Комментарии шаблона не в счёт.
    """
    live = [
        line
        for line in template.read_text(encoding="utf-8").splitlines()
        if not line.lstrip().startswith("//")
    ]
    dead = [line.strip() for line in live if re.search(r"[\"']rt/", line)]
    assert dead == [], f"{template.name}: ключи rt/… не совпадут ни с одной темой: {dead}"


def test_router_template_has_no_storage_manager() -> None:
    """issue #3669: хранилище ``robots/**`` на роутере = подписка роутера на весь трафик.

    Все топики ROS лежат под ``robots/<ROBOT_ID>/…``, поэтому storage с таким ключом
    заставляет каждого соседа слать роутеру ВСЁ (в т.ч. кадры oak-d ~24 МБ/с) ради
    копии последнего значения в памяти. transient_local хранилища роутера не требует
    (история берётся из кэша издателя по ``<топик>/@adv/**``, а ``**`` не матчит ``@adv``).
    """
    plugins = _plugins_block(ROUTER_TEMPLATE.read_text(encoding="utf-8"))
    assert "storage_manager" not in plugins, "storage_manager вернулся в шаблон роутера (#3669)"
    assert "storages" not in plugins
    assert "key_expr" not in plugins


def test_router_template_keeps_rest_admin_on_8000() -> None:
    """REST-админка нужна: healthcheck всех Pi и ожидание роутера в start_*.sh ходят на :8000."""
    plugins = _plugins_block(ROUTER_TEMPLATE.read_text(encoding="utf-8"))
    assert re.search(r"rest:\s*\{\s*http_port:\s*8000,?\s*\}", plugins), plugins


@pytest.mark.parametrize("pi", sorted(EXPECTED))
def test_router_healthcheck_uses_rest_admin(pi: str) -> None:
    """Связка: healthcheck compose ↔ плагин rest в шаблоне (его нельзя убрать вместе со storage)."""
    check = _compose(pi)["services"]["zenoh-router"]["healthcheck"]["test"]
    assert "http://localhost:8000/@/local/router" in " ".join(check)


def test_no_router_config_under_docker_declares_storage_manager() -> None:
    """Копированием чужого шаблона хранилище не должно вернуться ни в один конфиг docker/."""
    offenders = [
        path.relative_to(REPO_ROOT).as_posix()
        for path in sorted((REPO_ROOT / "docker").rglob("*.json5"))
        if "storage_manager" in _strip_comments(path.read_text(encoding="utf-8"))
    ]
    assert offenders == [], f"storage_manager в конфигах роутера (#3669): {offenders}"


@pytest.mark.parametrize("rel", [
    "main/scripts/ros_with_namespace.sh",
    "vision/scripts/ros_with_namespace.sh",
    "main/scripts/zenoh-router/start_zenoh_router.sh",
    "vision/scripts/zenoh-router/start_zenoh_router.sh",
    "main/config/zenoh_router_config.json5",
    "vision/config/zenoh_router_config.json5",
    "main/config/zenoh_session_config.json5",
    "vision/config/zenoh_session_config.json5",
    "main/zenoh-router/Dockerfile",
    "vision/zenoh-router/Dockerfile",
    "sound/scripts/ros_with_namespace.sh",
    "sound/scripts/zenoh-router/start_zenoh_router.sh",
    "sound/config/zenoh_router_config.json5",
    "sound/config/zenoh_session_config.json5",
    "sound/zenoh-router/Dockerfile",
])
def test_no_per_node_copies_left(rel: str) -> None:
    """Одна реализация в docker/common, не копия на узел (ADR-0159 В4)."""
    assert not (REPO_ROOT / "docker" / rel).exists()


def _render_session(tmp_path: Path, **extra: str) -> tuple[subprocess.CompletedProcess, Path]:
    out = tmp_path / "session.json5"
    env = {
        "PATH": os.environ.get("PATH", ""),
        "ROBOT_ID": "RBXU100001",
        "ZENOH_LISTEN_IP": "10.1.1.11",
        "ZENOH_SESSION_TEMPLATE": SESSION_TEMPLATE.as_posix(),
        "ZENOH_SESSION_CONFIG_OUT": out.as_posix(),
        **extra,
    }
    res = subprocess.run([BASH, NS_SCRIPT.as_posix(), "echo", "NODE-STARTED"], env=env,
                         capture_output=True, text=True, encoding="utf-8", check=False)
    return res, out


def _rx_buffer_size(text: str) -> int:
    m = re.search(r"\n      rx: \{.*?\n        buffer_size: (\d+),", _strip_comments(text), re.S)
    assert m, "не нашёл transport.link.rx.buffer_size"
    return int(m.group(1))


@needs_bash
def test_session_rx_buffer_defaults_to_one_batch(tmp_path: Path) -> None:
    """#5242: без переменной пул приёма — один буфер на линк, 65535 (умолчание zenoh и rmw_zenoh).

    Замер на стенде ПК 11.12.2026 (rmw_zenoh 0.1.11, роутер 1.10.2), 100 короткоживущих узлов рядом с долгоживущим:
    при 16 МБ долгоживущий узел держит 342-514 КиБ на каждый появившийся и исчезнувший узел, при 65535 - 23,5 КиБ.
    Два подписчика одной темы, 65535 и 16 МБ: сообщения 5,76-200 МБ при RELIABLE KEEP_ALL дошли все у обоих,
    поток 0,3 МБ 30 Гц BEST_EFFORT через два роутера - 599 и 600 из 600.
    На роботе при сериях HIL долгоживущие узлы rclpy на Main доходили до 2 ГиБ (#5242, 08.12.2026).
    """
    res, out = _render_session(tmp_path)
    assert res.returncode == 0, res.stdout + res.stderr
    assert _rx_buffer_size(out.read_text(encoding="utf-8")) == 65535


def _service_env_value(service: dict, key: str) -> str | None:
    """Значение переменной сервиса compose: окружение бывает списком строк и словарём."""
    environment = service.get("environment") or []
    if isinstance(environment, dict):
        value = environment.get(key)
        return None if value is None else _interpolate_defaults(str(value))
    for item in environment:
        name, _, value = str(item).partition("=")
        if name == key:
            return _interpolate_defaults(value)
    return None


class _ComposeLoader(yaml.SafeLoader):
    """Файлы-наложения compose несут теги ``!override`` и ``!reset``: для чтения окружения они не важны."""


def _construct_tagged(loader: yaml.SafeLoader, _suffix: str, node: yaml.Node):
    if isinstance(node, yaml.MappingNode):
        return loader.construct_mapping(node, deep=True)
    if isinstance(node, yaml.SequenceNode):
        return loader.construct_sequence(node, deep=True)
    return loader.construct_scalar(node)


_ComposeLoader.add_multi_constructor("!", _construct_tagged)


def test_no_service_raises_the_rx_buffer_back() -> None:
    """Большой пул — плата памятью за каждого соседа. Сервис, которому он нужен, обязан назвать причину здесь."""
    allowed: dict[str, str] = {}
    raised = {}
    compose_files = sorted((REPO_ROOT / "docker").glob("*/docker-compose*.yaml"))
    compose_files += sorted((REPO_ROOT / "docker").glob("*/compose*.yaml"))
    assert len(compose_files) >= 3, compose_files
    for path in compose_files:
        with path.open(encoding="utf-8") as fh:
            services = (yaml.load(fh, Loader=_ComposeLoader) or {}).get("services") or {}  # noqa: S506 — свой SafeLoader
        for name, service in services.items():
            size = _service_env_value(service, "ZENOH_RX_BUFFER_SIZE")
            if size is not None and int(size) > 65535:
                raised[f"{path.parent.name}/{path.name}:{name}"] = size
    assert raised == allowed, f"пул приёма zenoh больше 65535 без записи в allowed: {raised}"


@needs_bash
def test_led_matrix_gets_small_rx_buffer_from_compose(tmp_path: Path) -> None:
    """#4307: пул приёма zenoh = buffer_size на КАЖДЫЙ линк, и сессия его не отдаёт.

    Замер на песочнице (rmw_zenoh 0.1.11, zenoh 1.10.1; на роботе 0.1.8 / 1.6.2 с тем же пулом):
    rclpy-нода при подключениях-отключениях соседей выросла 34 -> 141 МБ anon за 160 с при
    16 МБ и 23 -> 35 МБ при 65535. В led-matrix три такие ноды при лимите 512 МБ.
    """
    led = _compose("vision")["services"]["led-matrix"]
    size = _env(led).get("ZENOH_RX_BUFFER_SIZE")
    assert size == "65535", f"led-matrix: ZENOH_RX_BUFFER_SIZE={size!r}"
    res, out = _render_session(tmp_path, ZENOH_RX_BUFFER_SIZE=size)
    assert res.returncode == 0, res.stdout + res.stderr
    text = out.read_text(encoding="utf-8")
    assert _rx_buffer_size(text) == 65535
    assert "${" not in text


@needs_bash
@pytest.mark.parametrize("bad", ["16M", "-1", "1e6", "65535;"])
def test_session_wrapper_rejects_bad_rx_buffer(bad: str, tmp_path: Path) -> None:
    res, _ = _render_session(tmp_path, ZENOH_RX_BUFFER_SIZE=bad)
    assert res.returncode != 0
    assert "NODE-STARTED" not in res.stdout
    assert "ZENOH_RX_BUFFER_SIZE" in res.stdout


# ── Размер батча zenoh у контейнеров со слушателем TF (#5242, опыт Э9) ────────


def _tx_batch_size(text: str) -> int:
    m = re.search(r"\n      tx: \{.*?\n        batch_size: (\d+),", _strip_comments(text), re.S)
    assert m, "не нашёл transport.link.tx.batch_size"
    return int(m.group(1))


# Сервис -> причина малого батча. Новый сервис сюда попадает только с замером.
SMALL_BATCH = {
    "main/docker-compose.yaml:rtabmap": "rtabmap и icp_odometry: скрытый узел слушателя TF, очередь /parameter_events",
    "main/docker-compose.yaml:nav2": "пять серверов nav2: та же очередь",
}


@needs_bash
def test_session_tx_batch_defaults_to_the_zenoh_default(tmp_path: Path) -> None:
    """Без переменной батч прежний, 65535: узлы без непрочитанной очереди ничего не выигрывают от малого батча.

    Стенд ПК 12.12.2026 (опыт Э9б): у узла rclpy остаток от короткоживущего соседа одинаков при 65535 и 8192.
    """
    res, out = _render_session(tmp_path)
    assert res.returncode == 0, res.stdout + res.stderr
    assert _tx_batch_size(out.read_text(encoding="utf-8")) == 65535


@needs_bash
@pytest.mark.parametrize("name", ["rtabmap", "nav2"])
def test_tf_listener_containers_get_a_small_batch_from_compose(name: str, tmp_path: Path) -> None:
    """Очередь /parameter_events скрытого узла слушателя TF держит по буферу приёма на сообщение, до 1000 сообщений.

    Буфер приёма имеет размер батча, стороны линка берут меньший батч. Стенд ПК 12.12.2026 (опыт Э9), tf2_echo,
    6000 сообщений: очередь 52,4 МиБ при 65535, 17,8 при 16384, 9,0 при 8192. Сообщения 2,7 МБ 5 Гц и 5,76 МБ 1 Гц
    при 8192 доходят так же, как при 65535.
    """
    size = _env(_compose("main")["services"][name]).get("ZENOH_TX_BATCH_SIZE")
    assert size == "8192", f"{name}: ZENOH_TX_BATCH_SIZE={size!r}"
    res, out = _render_session(tmp_path, ZENOH_TX_BATCH_SIZE=size)
    assert res.returncode == 0, res.stdout + res.stderr
    text = out.read_text(encoding="utf-8")
    assert _tx_batch_size(text) == 8192
    assert _rx_buffer_size(text) == 65535, "пул приёма не трогаем: при батче 8192 это семь буферов на линк"
    assert "${" not in text


def test_only_listed_services_change_the_batch() -> None:
    """Малый батч — это больше фрагментов на больших сообщениях. Сервис получает его только с причиной здесь."""
    changed = {}
    compose_files = sorted((REPO_ROOT / "docker").glob("*/docker-compose*.yaml"))
    compose_files += sorted((REPO_ROOT / "docker").glob("*/compose*.yaml"))
    assert len(compose_files) >= 3, compose_files
    for path in compose_files:
        with path.open(encoding="utf-8") as fh:
            document = yaml.load(fh, Loader=_ComposeLoader) or {}  # noqa: S506 — свой SafeLoader
        for name, service in (document.get("services") or {}).items():
            size = _service_env_value(service, "ZENOH_TX_BATCH_SIZE")
            if size is not None:
                changed[f"{path.parent.name}/{path.name}:{name}"] = size
    assert set(changed) == set(SMALL_BATCH), f"батч zenoh задан не там, где записано в SMALL_BATCH: {changed}"
    assert set(changed.values()) == {"8192"}, changed


@needs_bash
@pytest.mark.parametrize("bad", ["8K", "-1", "8192;", "08192", "4096", "8191", "65536", "99999999999999999999"])
def test_session_wrapper_rejects_bad_tx_batch(bad: str, tmp_path: Path) -> None:
    """Ниже 8192 нельзя: на стенде при 4096 из 60 сообщений по 2,7 МБ дошло 57. Выше 65535 батча в zenoh нет."""
    res, _ = _render_session(tmp_path, ZENOH_TX_BATCH_SIZE=bad)
    assert res.returncode != 0
    assert "NODE-STARTED" not in res.stdout
    assert "ZENOH_TX_BATCH_SIZE" in res.stdout


@needs_bash
@pytest.mark.parametrize("good", ["8192", "16384", "65535"])
def test_session_wrapper_accepts_the_batch_range(good: str, tmp_path: Path) -> None:
    res, out = _render_session(tmp_path, ZENOH_TX_BATCH_SIZE=good)
    assert res.returncode == 0, res.stdout + res.stderr
    assert _tx_batch_size(out.read_text(encoding="utf-8")) == int(good)


# ── Конфиг сессии на месте всегда целый (#5354) ───────────────────────────────


@needs_bash
@pytest.mark.skipif(sys.platform != "linux", reason="гонка процессов — на Linux, как в контейнере")
def test_concurrent_wrappers_never_expose_an_empty_or_partial_session_config(tmp_path: Path) -> None:
    """Робот, 10.12.2026: ``docker exec rtabmap /ros_scripts/ros_with_namespace.sh …`` во время старта контейнера.

    Обёртка собирала ``/tmp/zenoh_session_config.json5`` на месте: ``cp`` шаблона поверх файла и три ``sed -i``.
    Два запуска пересеклись, файл остался пустым, rtabmap и icp_odometry прочли его и упали
    (``Invalid configuration file``, ``RCLBadAlloc``). Читатель обязан видеть только целый конфиг.
    """
    res, out = _render_session(tmp_path)
    assert res.returncode == 0, res.stdout + res.stderr
    expected = out.read_bytes()
    env = {
        "PATH": os.environ.get("PATH", ""),
        "ROBOT_ID": "RBXU100001",
        "ZENOH_LISTEN_IP": "10.1.1.11",
        "ZENOH_SESSION_TEMPLATE": SESSION_TEMPLATE.as_posix(),
        "ZENOH_SESSION_CONFIG_OUT": out.as_posix(),
    }
    stop = threading.Event()
    seen_broken: list[str] = []
    reads = [0]

    def read_like_a_starting_node() -> None:
        while not stop.is_set() and not seen_broken:
            try:
                data = out.read_bytes()
            except FileNotFoundError:
                seen_broken.append("файла нет")
                return
            reads[0] += 1
            if data != expected:
                seen_broken.append(f"{len(data)} байт вместо {len(expected)}")

    reader = threading.Thread(target=read_like_a_starting_node)
    reader.start()
    codes = []
    try:
        for _ in range(30):
            wrappers = [
                subprocess.Popen(
                    [BASH, NS_SCRIPT.as_posix(), "true"], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
                )
                for _ in range(4)
            ]
            codes += [wrapper.wait(timeout=30) for wrapper in wrappers]
            if seen_broken:
                break
    finally:
        stop.set()
        reader.join()
    assert not seen_broken, f"читатель увидел неполный конфиг: {seen_broken[0]} (прочитал {reads[0]} раз)"
    assert set(codes) == {0}, f"обёртка отказала в гонке: коды {sorted(set(codes))}"
    assert reads[0] > 100
    assert out.read_bytes() == expected
    # Временных файлов сборки рядом не осталось.
    assert [path.name for path in tmp_path.iterdir()] == [out.name]


@needs_bash
def test_failed_render_keeps_the_previous_config_and_leaves_no_temporary_file(tmp_path: Path) -> None:
    res, out = _render_session(tmp_path)
    assert res.returncode == 0, res.stdout + res.stderr
    good = out.read_bytes()
    broken = tmp_path / "template.json5"
    broken.write_text(SESSION_TEMPLATE.read_text(encoding="utf-8") + "\n// ${NOT_A_PLACEHOLDER}\n", encoding="utf-8")
    res, _ = _render_session(tmp_path, ZENOH_SESSION_TEMPLATE=broken.as_posix())
    assert res.returncode != 0
    assert "NODE-STARTED" not in res.stdout
    # Узлы, которые уже работают с прежним конфигом или стартуют рядом, читают его же — целый.
    assert out.read_bytes() == good
    assert sorted(path.name for path in tmp_path.iterdir()) == [out.name, broken.name]


@needs_bash
def test_session_config_is_readable_by_every_user_of_the_container(tmp_path: Path) -> None:
    res, out = _render_session(tmp_path)
    assert res.returncode == 0, res.stdout + res.stderr
    if sys.platform == "linux":
        assert out.stat().st_mode & 0o777 == 0o644
