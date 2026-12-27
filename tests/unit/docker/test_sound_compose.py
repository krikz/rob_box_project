"""Guard: docker/sound — голосовой стек переехал с Vision Pi (ADR-0159 PR-2b, волна 2 — PR-7).

Проверяет поведение compose-файлов и дерева каталогов, а не тексты комментариев:
сервисы живут ровно в одном месте (одна реализация), пути состояния и конфигов
указывают на существующее, sensor-bridge не стартует по умолчанию.
"""

from __future__ import annotations

import re
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
SOUND = REPO_ROOT / "docker" / "sound"
VISION = REPO_ROOT / "docker" / "vision"

# supervisor (ТАРС) — решение Шифу 19.10 (ADR-0159 В8): пишет в тот же harness_voice.db.
MOVED_SERVICES = ("voice-assistant", "supercollider", "supervisor")
# ADR-0150 PR-7c ч.4в (#3700): сайдкар без клиентов удалён — его нет ни на одном узле.
REMOVED_SERVICES = ("voice-action-server",)
# Волна 2 (ADR-0159 PR-7, решение Шифу 20.10 — В9): им не нужны устройства Vision Pi, только топики.
WAVE2_SERVICES = ("avatar-arbiter", "telegram-bot")
# Консоль quest переехала с Sound Pi на площадку (ADR-0178 Э3, #5848): на платах робота её нет.
SITE_ONLY_SERVICES = ("quest",)


def _compose(pi_dir: Path) -> dict:
    return yaml.safe_load((pi_dir / "docker-compose.yaml").read_text(encoding="utf-8"))


def _default(value: str) -> str:
    """``${VAR:-default}`` → ``default`` — как compose при пустом окружении."""
    return re.sub(r"\$\{[A-Za-z_]+:-([^}]*)\}", r"\1", value)


def _env(service: dict) -> dict[str, str]:
    out = {}
    for item in service.get("environment") or []:
        key, _, val = item.partition("=")
        out[key] = _default(val)
    return out


def test_voice_stack_lives_on_sound_pi_only() -> None:
    sound, vision = _compose(SOUND)["services"], _compose(VISION)["services"]
    for name in MOVED_SERVICES + WAVE2_SERVICES:
        assert name in sound, f"{name} должен быть в docker/sound"
        assert name not in vision, f"{name} остался в docker/vision — две реализации"
    for name in REMOVED_SERVICES:
        assert name not in sound and name not in vision, f"{name} удалён (ADR-0150 PR-7c ч.4в)"
    for name in SITE_ONLY_SERVICES:
        assert name not in sound and name not in vision, f"{name} — сервис площадки (ADR-0178 Э3, #5848)"
    # Vision не зависит от переехавших сервисов: межузловой depends_on compose не выражает
    for name, svc in vision.items():
        deps = svc.get("depends_on") or {}
        assert not set(deps) & set(MOVED_SERVICES + WAVE2_SERVICES), f"vision/{name} ждёт сервис другого Pi"
    assert "sc_synthdefs" in (_compose(SOUND).get("volumes") or {})
    assert "sc_synthdefs" not in (_compose(VISION).get("volumes") or {})
    # том сертификата консоли уехал вместе с ней на площадку (quest-site-certs, #5848); на Vision из именованных
    # томов остаётся только том позиций promtail (#5409) — он есть на каждой плате
    assert "quest-certs" not in (_compose(SOUND).get("volumes") or {})
    assert set(_compose(VISION).get("volumes") or {}) <= {"promtail-positions"}


def test_moved_files_left_vision() -> None:
    for rel in (
        "config/voice_assistant",
        "config/audio",
        "config/wake_words.yaml",
        "scripts/voice_assistant",
        "scripts/supercollider",
        "scripts/supervisor/start_supervisor.sh",
        # волна 2 (PR-7): арбитр берёт свой скрипт рядом со start_supervisor.sh
        "scripts/supervisor/start_arbiter.sh",
        "scripts/telegram_bot/start_telegram_bot.sh",
        "config/telegram_bot/telegram_bot.yaml",
        "telegram_bot/Dockerfile",
    ):
        assert not (VISION / rel).exists(), f"docker/vision/{rel} вернулся"
        assert (SOUND / rel).exists(), f"docker/sound/{rel} нет"
    # Консоль Quest уехала дальше — на площадку (21.12.2026): ни на Vision, ни на Sound её файлов нет.
    for rel in ("scripts/quest/start_quest.sh", "quest/Dockerfile", "quest/Caddyfile"):
        assert not (VISION / rel).exists(), f"docker/vision/{rel} вернулся"
        assert not (SOUND / rel).exists(), f"docker/sound/{rel} вернулся — консоль живёт в docker/site"
    # каталоги supervisor/quest/telegram на Vision не должны остаться даже пустыми
    for rel in ("scripts/supervisor", "scripts/quest", "scripts/telegram_bot", "quest", "telegram_bot"):
        assert not (VISION / rel).exists(), f"docker/vision/{rel} остался"


def test_supervisor_shares_state_dir_with_voice_assistant_on_one_node() -> None:
    """Смысл переезда ТАРС (В8): оба пишут в один /data/harness_voice.db — каталог один и узел один."""
    services = _compose(SOUND)["services"]
    sup, va = services["supervisor"], services["voice-assistant"]
    assert "./data/voice:/data" in sup["volumes"]
    assert "./data/voice:/data" in va["volumes"]
    # #3655: лица - у владельца (/perception/people на Vision); диск лиц в supervisor не монтируем
    assert all("data/faces" not in str(vol) for vol in sup["volumes"])
    assert sup["container_name"] == "avatar-supervisor"
    # арбитр переехал следом (PR-7), образ и каталог скриптов — те же, что у supervisor;
    # за файлами голосового стека он не ходит
    arbiter = services["avatar-arbiter"]
    assert arbiter["image"] == sup["image"], "арбитр и ТАРС — один образ supervisor, второго нет"
    assert "./scripts/supervisor:/scripts:ro" in arbiter["volumes"]
    for vol in arbiter["volumes"]:
        assert "data/voice" not in vol and "voice_assistant" not in vol
    assert "AVATAR_ARBITER_MODE=active" in arbiter["environment"]
    assert "supervisor" not in _compose(VISION)["services"]


def test_supervisor_dockerfile_copies_script_from_its_new_place() -> None:
    # Каталог сборки supervisor переехал в docker/sound (ADR-0159 PR-3).
    dockerfile = (SOUND / "supervisor" / "Dockerfile").read_text(encoding="utf-8")
    assert "docker/sound/scripts/supervisor/start_supervisor.sh" in dockerfile
    assert "docker/vision/scripts/supervisor/start_supervisor.sh" not in dockerfile


def test_zenoh_router_of_sound_pi() -> None:
    router = _compose(SOUND)["services"]["zenoh-router"]
    assert router["container_name"] == "zenoh-router-sound"
    # свой образ с исправлением zenoh (ADR-0179); единое имя на трёх платах сторожит test_zenoh_router_image.py
    assert router["image"] == "${SERVICE_IMAGE_PREFIX:-ghcr.io/krikz/rob_box}:zenoh-router-1.10.2-pr2835"
    assert router["mem_limit"] == "128m"
    env = _env(router)
    assert env["ZENOH_LISTEN_IP"] == "10.1.1.12"
    # вариант Б (ADR-0159 В3): прямой линк на Vision и линк на Main
    assert env["ZENOH_CONNECT_ENDPOINTS"].split(",") == [
        "tcp/10.1.1.10:7447#iface=eth0",
        "tcp/10.1.1.11:7447#iface=eth0",
    ]


def test_quest_console_lives_on_the_site_only() -> None:
    """Консоль Quest — сервис площадки (ADR-0178 Э3, #5848): на роботе её нет, образ и скрипт — в docker/site.

    Образ консоли собирается из docker/site/quest/Dockerfile (под площадку — scripts/ci/build_site_image.py),
    скрипт запуска — docker/site/quest/scripts; с Sound стек площадки берёт только конфиги (voice_presets.yaml).
    До #5848 каждая выкатка поднимала на роботе вторую консоль рядом с консолью площадки — два quest_node на
    одного робота (ADR-0178 §4).
    """
    for pi in ("sound", "vision", "main"):
        services = _compose(REPO_ROOT / "docker" / pi)["services"]
        assert "quest" not in services, f"docker/{pi}: консоль quest вернулась на робота"
        assert all(
            service.get("container_name") != "rob-box-quest" for service in services.values()
        ), f"docker/{pi}: контейнер rob-box-quest вернулся"
    site = yaml.safe_load((REPO_ROOT / "docker" / "site" / "compose.site.yaml").read_text(encoding="utf-8"))
    site_quest = site["services"]["quest"]
    assert site_quest["container_name"] == "rob-box-quest-site"
    site_dir = REPO_ROOT / "docker" / "site"
    assert "./quest/scripts:/scripts:ro" in site_quest["volumes"]
    assert (site_dir / "quest" / "scripts" / "start_quest.sh").is_file()
    dockerfile = (site_dir / "quest" / "Dockerfile").read_text(encoding="utf-8")
    assert "docker/site/quest/Caddyfile" in dockerfile
    assert "docker/sound/quest" not in dockerfile and "docker/vision" not in dockerfile.replace("Vision Pi", "")

def test_wave2_telegram_bot_reads_host_resources_that_exist_on_sound() -> None:
    bot = _compose(SOUND)["services"]["telegram-bot"]
    assert bot["container_name"] == "telegram-bot"
    assert bot["env_file"] == [".env.secrets"]
    # Vosk-фолбэк — тот же каталог моделей, что у voice-assistant (Ресурсный пак кладёт его на Sound)
    assert "/opt/rob_box/models:/models:ro" in bot["volumes"]
    assert "/opt/rob_box/models:/models:ro" in _compose(SOUND)["services"]["voice-assistant"]["volumes"]
    # issue #3655: список лиц бот берёт у владельца /perception/people (Vision Pi),
    # копия-снимок ./data/faces ему больше не монтируется
    assert not any("/data/faces" in v for v in bot["volumes"])
    assert not any("/data/faces" in v for v in _compose(SOUND)["services"]["supervisor"]["volumes"])
    assert bot["depends_on"] == ["zenoh-router"]
    template = (SOUND / ".env.secrets.template").read_text(encoding="utf-8")
    assert re.search(r"^TELEGRAM_BOT_TOKEN=", template, re.M)
    assert not re.search(r"^TELEGRAM_BOT_TOKEN=", (VISION / ".env.secrets.template").read_text(encoding="utf-8"), re.M)


def test_ollama_is_addressed_over_the_network() -> None:
    env = _env(_compose(SOUND)["services"]["voice-assistant"])
    assert env["OLLAMA_BASE_URL"] == "http://10.1.1.11:11434"
    assert "localhost" not in env["OLLAMA_BASE_URL"]


def test_sensor_bridge_is_opt_in_and_runs_only_the_bridge_node() -> None:
    svc = _compose(SOUND)["services"]["sensor-bridge"]
    assert svc["profiles"] == ["sensors"], "sensor-bridge не должен стартовать по умолчанию"
    # 192m (#6302): на Lyrical узел занял 107.9 МиБ из прежних 128 — кеш графа rmw_zenoh растёт вместе с графом робота
    assert svc["mem_limit"] == svc["memswap_limit"] == "192m"
    env = _env(svc)
    assert env["SENSOR_UART_PORT"] == "/dev/sensor_hub"
    assert env["SENSOR_UART_BAUD"] == "115200"
    assert "perception-" in svc["image"] and "PERCEPTION_TAG" in svc["image"]
    cmd = svc["command"]
    assert cmd[0] == "/ros_scripts/ros_with_namespace.sh"
    assert "ros2 run rob_box_perception perception_bridge" in cmd[-1]
    # не весь internal_dialogue_docker.launch.py: context_aggregator остаётся на Main Pi
    assert "launch" not in cmd[-1]


def test_sensor_bridge_sees_the_live_dev_and_may_open_only_usb_serial_devices() -> None:
    """Плата может быть не воткнута и может быть перевоткнута (#5611): контейнер не привязан к номеру устройства.

    ``devices:`` запоминает номер устройства при создании контейнера. Без платы контейнер тогда не создаётся, а
    после перетыкания (плата стала ttyACM1) старый контейнер её не видит. Поэтому каталог ``/dev`` смонтирован
    целиком и только на чтение, а право открывать дано двум классам устройств: ttyACM (166) и ttyUSB (188).
    """
    svc = _compose(SOUND)["services"]["sensor-bridge"]
    assert "devices" not in svc, "номер устройства не закрепляется при создании контейнера"
    assert "/dev:/dev:ro" in svc["volumes"]
    assert sorted(svc["device_cgroup_rules"]) == ["c 166:* rmw", "c 188:* rmw"]
    assert not svc.get("privileged"), "мосту хватает двух классов устройств, привилегии не нужны"
    assert svc["restart"] == "unless-stopped", "после перезагрузки платы контейнер возвращает docker"


def test_perception_image_has_pyserial() -> None:
    reqs = (REPO_ROOT / "docker" / "main" / "perception" / "requirements.txt").read_text(encoding="utf-8")
    assert re.search(r"^pyserial\b", reqs, re.M), "без pyserial perception_bridge — в stub-режиме"


def test_every_sound_service_pins_pull_policy() -> None:
    for name, svc in _compose(SOUND)["services"].items():
        assert svc.get("pull_policy") == "if_not_present", name


def test_relative_bind_mount_sources_exist() -> None:
    """Каталоги конфигов/скриптов, которые compose монтирует, обязаны лежать в docker/sound
    (иначе docker молча создаст пустой каталог root'ом и сервис стартует без конфигов)."""
    stateful = ("./data/", "./cache/")  # состояние: в git не лежит, создаёт docker/cutover
    for name, svc in _compose(SOUND)["services"].items():
        for vol in svc.get("volumes") or []:
            src = vol.split(":")[0]
            if not src.startswith("."):
                continue
            if src.startswith(stateful):
                continue
            assert (SOUND / src).resolve().exists(), f"{name}: {src} не существует"


def test_promtail_labels_sound_pi_logs_separately() -> None:
    cfg = (SOUND / "config" / "monitoring" / "promtail-config.yaml").read_text(encoding="utf-8")
    assert "host: sound-pi" in cfg
    assert "vision-pi" not in cfg
    names = {s["container_name"] for s in _compose(SOUND)["services"].values()}
    assert {"cadvisor-sound", "promtail-sound"} <= names


def test_image_versions_files_carry_tags_of_sound_services() -> None:
    for env in ("dev", "test", "latest"):
        text = (SOUND / f".image-versions.{env}").read_text(encoding="utf-8")
        assert re.search(r"^VOICE_ASSISTANT_TAG=\S+$", text, re.M), env
        assert re.search(r"^PERCEPTION_TAG=\S+$", text, re.M), env
        assert re.search(r"^TELEGRAM_BOT_TAG=\S+$", text, re.M), env
        assert re.search(r"^SUPERVISOR_TAG=\S+$", text, re.M), env
        # Консоль quest — образ площадки (site_only, #5848): сборка робота её тег не пишет.
        assert not re.search(r"^QUEST_TAG=", text, re.M), env
        vision = (VISION / f".image-versions.{env}").read_text(encoding="utf-8")
        for var in ("VOICE_ASSISTANT_TAG", "TELEGRAM_BOT_TAG", "SUPERVISOR_TAG"):
            assert var not in vision, f"vision/.image-versions.{env}: дубль тега {var}"
