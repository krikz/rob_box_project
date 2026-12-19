"""Пробный стек консоли (``docker/site/compose.trial.yaml``) закрыт от боевого стека площадки и от робота (#6302).

Пробный стек поднимают на той же машине, что и боевой: проверить образ консоли другого дистрибутива ROS до
переключения. Цена ошибки в его описании — вторая консоль в боевой сети: её узел издаёт ``cmd_vel_quest`` и
``/teleop_heartbeat`` в то же пространство имён, что и настоящая. Поэтому тест держит не «файл разбирается», а саму
закрытость:

* сеть хоста пробный стек не берёт: роутер — в своей сети Docker, консоль — в сети этого роутера;
* наружу открыт один порт — вход пробной консоли, и по умолчанию только на петлевом адресе;
* имена контейнеров, том сертификата и PIN — свои; сокет Docker не монтируется, ворот и сторожа площадки нет;
* консоль пробы берёт тот же набор переменных, что и боевая, — иначе проба проверяет не ту консоль;
* деплой и аудит архитектуры файл не подхватывают.

Docker тестам не нужен.
"""

from __future__ import annotations

from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
SITE = REPO / "docker" / "site"
TRIAL = SITE / "compose.trial.yaml"
LIVE = SITE / "compose.site.yaml"
PROBE = SITE / "scripts" / "trial_robot_probe.py"


def _services(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))["services"]


def _environment(service: dict) -> dict[str, str]:
    return dict(item.split("=", 1) for item in service["environment"])


def test_the_trial_stack_never_joins_the_host_network() -> None:
    services = _services(TRIAL)
    assert set(services) == {"trial-router", "trial-quest"}, "ворот и сторожа площадки в пробе нет"
    router, console = services["trial-router"], services["trial-quest"]
    assert "network_mode" not in router and router["networks"] == ["trial"]
    assert console["network_mode"] == "service:trial-router", "консоль пробы видит только пробный роутер"
    for name, service in services.items():
        assert service.get("network_mode") != "host", f"{name}: сеть хоста — это сеть боевого стека"
        assert "privileged" not in service and "cap_add" not in service, name
        for volume in service.get("volumes", []):
            assert "docker.sock" not in volume, f"{name}: сокет Docker пробе не нужен"
    networks = yaml.safe_load(TRIAL.read_text(encoding="utf-8"))["networks"]
    assert networks == {"trial": {"driver": "bridge"}}


def test_only_the_console_entrance_is_published_and_on_loopback_by_default() -> None:
    services = _services(TRIAL)
    assert services["trial-router"]["ports"] == ["${TRIAL_BIND:-127.0.0.1}:9443:8443"]
    assert "ports" not in services["trial-quest"], "порты объявляет хозяин сети — пробный роутер"
    live_ports = {"443", "8443", "8766", "7447", "7448", "7450", "8002"}
    published = services["trial-router"]["ports"][0].rsplit(":", 2)[1]
    assert published not in live_ports, "порт пробы не совпадает ни с одним портом боевого стека"


def test_names_volume_and_pin_are_not_the_live_ones() -> None:
    trial, live = _services(TRIAL), _services(LIVE)
    live_names = {service["container_name"] for service in live.values()}
    trial_names = {service["container_name"] for service in trial.values()}
    assert not trial_names & live_names
    assert all(name.startswith("site-trial-") for name in trial_names), trial_names
    console = trial["trial-quest"]
    assert "site-trial-certs:/certs" in console["volumes"]
    assert not any(volume.startswith("quest-site-certs") for volume in console["volumes"])
    environment = _environment(console)
    assert environment["QUEST_PIN"] == "${TRIAL_PIN:?задай PIN входа в пробную консоль}"
    assert "${QUEST_PIN" not in TRIAL.read_text(encoding="utf-8"), "переменную боевого PIN проба не читает"
    assert console["restart"] == "no" and trial["trial-router"]["restart"] == "no"


def test_the_trial_console_is_the_same_console_as_the_live_one() -> None:
    trial, live = _services(TRIAL)["trial-quest"], _services(LIVE)["quest"]
    assert trial["image"].replace("${QUEST_TAG:?задай тег образа quest}", "") == live["image"].replace(
        "${QUEST_TAG:?задай тег образа quest}", ""
    ), "тот же образ: реестр и дистрибутив в имени"
    assert trial["command"] == live["command"]
    trial_env, live_env = _environment(trial), _environment(live)
    assert set(trial_env) == set(live_env), set(trial_env) ^ set(live_env)
    differs = {key for key in live_env if trial_env[key] != live_env[key]}
    assert differs == {"QUEST_HOST", "QUEST_IP", "CERT_DAYS", "WS_PORT", "QUEST_ARBITER_STATE_MAX_AGE_S", "QUEST_PIN"}, differs
    # Порт узла и срок снимка арбитра — те же числа, что умолчания боевого стека; отличается только запись.
    assert trial_env["WS_PORT"] == "8766" and live_env["WS_PORT"] == "${QUEST_WS_PORT:-8766}"
    assert trial_env["QUEST_ARBITER_STATE_MAX_AGE_S"] == "3.5"
    assert live_env["QUEST_ARBITER_STATE_MAX_AGE_S"] == "${QUEST_ARBITER_STATE_MAX_AGE_S:-3.5}"
    live_mounts = {volume.split(":", 1)[1] for volume in live["volumes"]}
    trial_mounts = {volume.split(":", 1)[1] for volume in trial["volumes"]}
    assert trial_mounts == live_mounts
    router_trial, router_live = _services(TRIAL)["trial-router"], _services(LIVE)["zenoh-site-router"]
    assert router_trial["image"] == router_live["image"] and router_trial["command"] == router_live["command"]


def test_deploy_and_architecture_audit_do_not_pick_the_file_up() -> None:
    picked = sorted(path.name for path in SITE.glob("docker-compose*.y*ml"))
    assert picked == [], picked
    assert TRIAL.name == "compose.trial.yaml"


def test_the_probe_robot_publishes_only_what_the_console_reads() -> None:
    source = PROBE.read_text(encoding="utf-8")
    console = (REPO / "src" / "rob_box_quest" / "rob_box_quest" / "quest_node.py").read_text(encoding="utf-8")
    for topic in ("/camera/camera/color/image_raw/compressed", "/odom"):
        assert f'"{topic}"' in source and f'"{topic}"' in console, topic
    assert source.count("create_publisher(") == 2, "проба не издаёт ни руля, ни команд"
    assert "cmd_vel" not in source and "create_client" not in source
