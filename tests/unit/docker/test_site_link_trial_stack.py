"""Проба всего линка (``docker/site/compose.link-trial.yaml``): закрыта от боевого стека и собрана из штатного (#6302).

Проба ставит в путь шлюз с белым списком и ворота площадки — то место, где 19.12.2026 на Lyrical пропали камеры и звук
(ключ ``…/_buf_cpu``, #6409). Она полезна, только пока в ней стоит то же, что у площадки и робота: образы, конфиги и
стартовые скрипты ветки. И она безопасна, только пока закрыта: её «робот» издаёт одометрию и камеру в то же
пространство имён, что настоящий. Тест держит оба свойства:

* сеть хоста проба не берёт; наружу открыт один порт — вход консоли пробы, по умолчанию на петлевом адресе;
* имена контейнеров, том сертификата, порт и PIN — свои; сокет Docker не монтируется;
* роутер площадки, ворота, консоль, роутер платы и шлюз — те же образы, тома и команды, что в их штатных compose;
* адреса двух «машин» согласованы: ворота пускают адрес робота, шлюз идёт на адрес площадки;
* «робот» и сверка говорят об одних темах и числах, а темы пробы стоят по нужную сторону белого списка;
* отказ Nav2 «пути нет»: «робот» берёт код ошибки из ``nav2_msgs`` по имени, сверка ждёт причину с тем же именем.

Docker тестам не нужен.
"""

from __future__ import annotations

import ast
import re
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
SITE = REPO / "docker" / "site"
LINK = SITE / "compose.link-trial.yaml"
TRIAL = SITE / "compose.trial.yaml"
LIVE = SITE / "compose.site.yaml"
GATEWAY = REPO / "docker" / "main" / "compose.site-gateway.yaml"
MAIN = REPO / "docker" / "main" / "docker-compose.yaml"
WHITELIST = REPO / "docker" / "main" / "config" / "site_gateway" / "whitelist.yaml"
ROBOT = SITE / "scripts" / "link_trial_robot.py"
CHECK = SITE / "scripts" / "link_trial_check.py"

SITE_IP, ROBOT_IP = "172.31.250.10", "172.31.250.20"


def _services(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))["services"]


def _environment(service: dict) -> dict[str, str]:
    return dict(item.split("=", 1) for item in service["environment"])


def _constants(path: Path) -> dict[str, object]:
    """Константы верхнего уровня скрипта: имена тем и числа, без запуска и без ROS."""
    values: dict[str, object] = {}
    for node in ast.parse(path.read_text(encoding="utf-8")).body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            try:
                values[node.targets[0].id] = ast.literal_eval(node.value)
            except ValueError:
                continue
    return values


def test_the_link_trial_never_joins_the_host_network() -> None:
    services = _services(LINK)
    assert set(services) == {
        "link-site-router",
        "link-site-gate",
        "link-site-quest",
        "link-robot-router",
        "link-robot-gateway",
    }
    for name, service in services.items():
        assert service.get("network_mode") != "host", f"{name}: сеть хоста — это сеть боевого стека"
        assert "privileged" not in service and "cap_add" not in service, name
        assert service["restart"] == "no", f"{name}: проба сама не перезапускается"
        for volume in service.get("volumes", []):
            assert "docker.sock" not in volume, f"{name}: сокет Docker пробе не нужен"
    # Две «машины»: у каждой свой адрес в закрытой сети, остальные сервисы сидят в сети своей машины.
    assert services["link-site-router"]["networks"] == {"link": {"ipv4_address": SITE_IP}}
    assert services["link-robot-router"]["networks"] == {"link": {"ipv4_address": ROBOT_IP}}
    for name in ("link-site-gate", "link-site-quest"):
        assert services[name]["network_mode"] == "service:link-site-router", name
    assert services["link-robot-gateway"]["network_mode"] == "service:link-robot-router"
    networks = yaml.safe_load(LINK.read_text(encoding="utf-8"))["networks"]
    assert networks == {"link": {"driver": "bridge", "ipam": {"config": [{"subnet": "172.31.250.0/24"}]}}}


def test_only_the_console_entrance_is_published_and_on_loopback_by_default() -> None:
    services = _services(LINK)
    published = {name: service["ports"] for name, service in services.items() if "ports" in service}
    assert published == {"link-site-router": ["${TRIAL_BIND:-127.0.0.1}:9444:8443"]}
    trial_port = _services(TRIAL)["trial-router"]["ports"][0].rsplit(":", 2)[1]
    live_ports = {"443", "8443", "8766", "7447", "7448", "7450", "8002", trial_port}
    assert "9444" not in live_ports, "порт пробы линка не совпадает с портами боевого стека и пробного стека консоли"


def test_names_volume_and_pin_are_not_the_live_ones() -> None:
    link = _services(LINK)
    taken = {service["container_name"] for path in (LIVE, TRIAL, GATEWAY) for service in _services(path).values()}
    names = {service["container_name"] for service in link.values()}
    assert not names & taken
    assert all(name.startswith("link-trial-") for name in names), names
    console = link["link-site-quest"]
    assert "link-trial-certs:/certs" in console["volumes"]
    assert _environment(console)["QUEST_PIN"] == "${TRIAL_PIN:?задай PIN входа в пробную консоль}"
    assert "${QUEST_PIN" not in LINK.read_text(encoding="utf-8"), "переменную боевого PIN проба не читает"


def test_the_site_side_is_the_site_stack() -> None:
    link, live, trial = _services(LINK), _services(LIVE), _services(TRIAL)
    router, live_router = link["link-site-router"], live["zenoh-site-router"]
    assert router["image"] == live_router["image"] and router["command"] == live_router["command"]
    assert router["volumes"] == live_router["volumes"]
    gate, live_gate = link["link-site-gate"], live["zenoh-site-gate"]
    assert gate["image"] == live_gate["image"] and gate["entrypoint"] == live_gate["entrypoint"]
    assert gate["volumes"] == live_gate["volumes"]
    assert set(_environment(gate)) == set(_environment(live_gate))
    # Консоль — та же, что в пробном стеке консоли (а он сверен с боевой своим тестом): отличаются сеть, том, имя.
    console, trial_console = link["link-site-quest"], trial["trial-quest"]
    assert console["image"] == trial_console["image"] and console["command"] == trial_console["command"]
    assert _environment(console) == _environment(trial_console)
    mounts = {volume.split(":", 1)[1] for volume in console["volumes"]}
    assert mounts == {volume.split(":", 1)[1] for volume in trial_console["volumes"]}


def test_the_robot_side_is_the_board_router_and_the_site_gateway() -> None:
    link = _services(LINK)
    router, board_router = link["link-robot-router"], _services(MAIN)["zenoh-router"]
    assert router["entrypoint"] == ["/bin/sh", "/scripts/start_zenoh_router.sh"]
    board_start = board_router.get("entrypoint") or board_router.get("command")
    assert "start_zenoh_router.sh" in " ".join(board_start), "роутер платы стартует тем же скриптом"
    assert "../common/config:/common_config:ro" in router["volumes"]
    assert "../common/scripts/zenoh-router:/scripts:ro" in router["volumes"]
    gateway, live_gateway = link["link-robot-gateway"], _services(GATEWAY)["zenoh-site-gateway"]
    assert gateway["image"].split(":")[-1] == live_gateway["image"].split(":")[-1] + "-amd64", "тот же роутер, под amd64"
    assert gateway["entrypoint"] == live_gateway["entrypoint"]
    assert gateway["volumes"] == ["../main/config/site_gateway:/site_gateway:ro", "../common/scripts/zenoh-router:/scripts:ro"]
    live_mounts = {volume.split(":", 1)[1] for volume in live_gateway["volumes"]}
    assert {volume.split(":", 1)[1] for volume in gateway["volumes"]} == live_mounts
    assert set(_environment(gateway)) == set(_environment(live_gateway))


def test_the_two_machines_point_at_each_other() -> None:
    link = _services(LINK)
    gate = _environment(link["link-site-gate"])
    assert gate == {"ZENOH_SITE_IP": SITE_IP, "SITE_ROBOT_ADDRS": ROBOT_IP}, "ворота пускают только «машину» робота"
    gateway = _environment(link["link-robot-gateway"])
    assert gateway["ZENOH_SITE_ENDPOINT"] == f"ws/{SITE_IP}:7448" and gateway["ZENOH_LISTEN_IP"] == ROBOT_IP
    router = _environment(link["link-robot-router"])
    assert router["ZENOH_LISTEN_IP"] == ROBOT_IP
    assert router["ZENOH_CONNECT_ENDPOINTS"].startswith("tcp/127.0.0.1:"), "облачный роутер в пробе — пустышка на петле"


def test_deploy_and_architecture_audit_do_not_pick_the_file_up() -> None:
    assert sorted(path.name for path in SITE.glob("docker-compose*.y*ml")) == []
    assert LINK.name == "compose.link-trial.yaml"


def test_robot_and_check_agree_and_the_topics_sit_on_the_right_side_of_the_whitelist() -> None:
    robot, check = _constants(ROBOT), _constants(CHECK)
    shared = (
        "ODOM_TOPIC",
        "COLOR_TOPIC",
        "CEILING_TOPIC",
        "TTS_AUDIO_TOPIC",
        "QUEST_AUDIO_TOPIC",
        "LATCHED_TOPIC",
        "MAP_TOPIC",
        "GET_MAP_SERVICE",
        "REPUBLISH_MAP_FILTER",
        "OFF_LIST_TOPIC",
        "OFF_LIST_SERVICE",
        "BASE_HZ",
        "CEILING_HZ",
        "FRAME_BYTES",
        "AUDIO_BYTES",
        "PHOTO_BYTES",
        "MAP_SIDE",
        "NAV_NO_PATH_BELOW_Y",
        "DOCK_ID",
    )
    for name in shared:
        assert robot[name] == check[name], name
    whitelist = yaml.safe_load(WHITELIST.read_text(encoding="utf-8"))
    from_robot, to_robot = set(whitelist["from_robot"]), set(whitelist["to_robot"])
    for name in ("ODOM_TOPIC", "COLOR_TOPIC", "CEILING_TOPIC", "TTS_AUDIO_TOPIC"):
        assert robot[name] in from_robot, name
    assert robot["QUEST_AUDIO_TOPIC"] in to_robot
    # Камеры и звук пробы — темы с байтовым буфером: ради их второго ключа проба и нужна.
    for name in ("COLOR_TOPIC", "CEILING_TOPIC", "TTS_AUDIO_TOPIC", "QUEST_AUDIO_TOPIC"):
        assert robot[name] in whitelist["byte_buffers"], name
    # «Защёлкнутые» темы пробы — по одной из каждого списка: с историей и без неё.
    assert robot["LATCHED_TOPIC"] in whitelist["from_robot_latched"]
    assert robot["MAP_TOPIC"] in whitelist["from_robot_latched_no_history"]
    assert robot["GET_MAP_SERVICE"] in whitelist["services"]
    listed = from_robot | to_robot | set(whitelist["from_robot_latched"]) | set(whitelist["from_robot_latched_no_history"])
    assert robot["OFF_LIST_TOPIC"] not in listed
    assert robot["OFF_LIST_SERVICE"] not in whitelist["services"]
    source = ROBOT.read_text(encoding="utf-8")
    for service in ("/supervisor/execute", "/perception/people"):
        assert f'"{service}"' in source and service in whitelist["services"], service
    assert '"navigate_to_pose"' in source and "/navigate_to_pose" in whitelist["actions"]
    # Плитка «СТАНЦИЯ» (#6302): действия стыковки «робота» — в белом списке, как у консоли.
    for action in ("dock_robot", "undock_robot"):
        assert f'"{action}"' in source and f"/{action}" in whitelist["actions"], action
    assert "cmd_vel" not in source, "«робот» пробы не издаёт руля"


def test_the_ceiling_rate_the_check_expects_matches_the_gateway_rule() -> None:
    """Сверка ждёт потолочную камеру прореженной до частоты из правил шлюза; издатель шлёт заметно чаще."""
    rendered = (REPO / "docker" / "main" / "config" / "site_gateway" / "zenoh_site_gateway.json5").read_text(encoding="utf-8")
    topic = _constants(ROBOT)["CEILING_TOPIC"].lstrip("/")
    rules = [line for line in rendered.splitlines() if topic in line and "freq:" in line]
    assert rules, "в конфиге шлюза нет правила прореживания потолочной камеры"
    frequencies = {float(line.split("freq:")[1].split("}")[0].strip().rstrip(",")) for line in rules}
    assert len(frequencies) == 1, frequencies
    passed = frequencies.pop()
    low, high = _constants(CHECK)["CEILING_PASSED_HZ"]
    assert low < passed < high, (low, passed, high)
    assert _constants(ROBOT)["CEILING_HZ"] > high, "издатель должен слать чаще, чем пропускает шлюз, иначе прореживание не видно"


def test_the_check_reads_the_health_of_the_trial_console_on_its_own_port() -> None:
    """Сверка спрашивает /healthz у консоли пробы: тот же порт, что WS_PORT консоли, и петлевой адрес её сети."""
    console = _environment(_services(LINK)["link-site-quest"])
    assert _constants(CHECK)["CONSOLE_HEALTH_URL"] == f"http://{console['WS_HOST']}:{console['WS_PORT']}/healthz"
    source = CHECK.read_text(encoding="utf-8")
    assert '"type_mismatch" not in robot' in source, "образ консоли без сверки типов (до #6448) пробу не роняет"


def test_the_abort_reason_the_check_expects_is_the_code_the_robot_sends() -> None:
    """Отказ «пути нет» (#6472): «робот» берёт код из ``nav2_msgs`` по имени константы, сверка ждёт причину с ним же."""
    robot_source = ROBOT.read_text(encoding="utf-8")
    check_source = CHECK.read_text(encoding="utf-8")
    assert _constants(ROBOT)["NAV_NO_PATH_BELOW_Y"] < 0, "отказ «пути нет» не должен задевать цели «доехал» и «отмена»"
    constant = re.search(r'getattr\(ComputePathToPose\.Result, "([A-Z_]+)", None\)', robot_source)
    assert constant is not None, "«робот» берёт код ошибки из nav2_msgs по имени константы"
    assert not re.search(r"error_code = \d", robot_source), "числа кода ошибки в «роботе» быть не должно"
    # Причина у моста консоли — nav2_error_<источник>_<константа>; планировщик — источник кодов ComputePathToPose.
    assert _constants(CHECK)["NAV_NO_PATH_REASON"] == f"nav2_error_planner_{constant.group(1).lower()}"
    # Nav2 без кодов ошибок (Humble) и образ консоли старше #6472 пробу не роняют: отказ доходит без причины.
    assert '"error_code" not in NavigateToPose.Result.get_fields_and_field_types()' in check_source
    assert 'hasattr(nav_goal, "nav2_error_names")' in check_source


def test_the_dock_refusal_the_check_expects_is_the_code_the_robot_sends() -> None:
    """Отказ «станции нет в базе» (#6302): «робот» ставит код DOCK_NOT_IN_DB по имени константы, сверка ждёт причину,
    которой мост консоли называет этот код (имя константы строчными, core/dock.py: dock_error_names)."""
    robot_source = ROBOT.read_text(encoding="utf-8")
    check_source = CHECK.read_text(encoding="utf-8")
    assert "result.error_code = DockRobot.Result.DOCK_NOT_IN_DB" in robot_source
    assert _constants(CHECK)["DOCK_NOT_IN_DB_REASON"] == "dock_not_in_db"
    # Станцию не из базы сверка просит у моста с другим dock_id, «робот» знает только DOCK_ID.
    assert "dock_id != DOCK_ID" in robot_source and 'dock_id=DOCK_ID + "-nope"' in check_source
    # Образ консоли без моста стыковки (до #6630) и Nav2 без DockRobot (Humble) пробу не роняют.
    assert "from rob_box_quest.dock_bridge import create_dock_bridge" in check_source
    assert "except ImportError:" in check_source and "DockRobot = UndockRobot = None" in robot_source
