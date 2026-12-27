"""Guard: оверлей Vision Pi для зрения на кадре камеры сима в HIL (docker/vision/compose.hil.yaml, #5801).

Проверяется, что запустит docker compose с оверлеем (слияние env по ключу, томов по target), а не тексты.
Docker не нужен. Порядок шагов on/off проверяет scripts/hil/tests/test_hil.sh, декодер -
tests/unit/scripts/test_hil_camera_decoder.py.
"""

from __future__ import annotations

import importlib.util
import re
import sys
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
VISION = REPO_ROOT / "docker" / "vision"
HIL_SH = REPO_ROOT / "scripts" / "hil" / "hil.sh"
HIL_CONF = REPO_ROOT / "scripts" / "hil" / "hil.conf"
DECODER = REPO_ROOT / "scripts" / "hil" / "vision" / "camera_decoder.py"

_spec = importlib.util.spec_from_file_location("hil_vision_camera_decoder_for_compose", DECODER)
decoder = importlib.util.module_from_spec(_spec)
sys.modules["hil_vision_camera_decoder_for_compose"] = decoder
_spec.loader.exec_module(decoder)

BASE = yaml.safe_load((VISION / "docker-compose.yaml").read_text(encoding="utf-8"))["services"]
OVERLAY = yaml.safe_load((VISION / "compose.hil.yaml").read_text(encoding="utf-8"))["services"]
NODES = ("vision-hailo", "vision-face")
DECODER_SERVICE = "hil-camera-decoder"


def _env(service: dict) -> dict[str, str]:
    env = service.get("environment") or {}
    if isinstance(env, list):
        return dict(item.partition("=")[::2] for item in env)
    return {key: str(value) for key, value in env.items()}


def _volumes(service: dict) -> dict[str, str]:
    """target -> source. Том с переменной в source или target разбирается по последнему двоеточию пути."""
    out = {}
    for volume in service.get("volumes") or []:
        body = volume[: -len(":ro")] if volume.endswith(":ro") else volume
        match = re.match(r"^(.*):((?:\$\{[^}]*\}|/)[^:]*)$", body)
        assert match, volume
        out[match.group(2)] = match.group(1)
    return out


def _conf(name: str) -> str:
    match = re.search(rf'^: "\$\{{{name}:=([^}}]*)\}}"$', HIL_CONF.read_text(encoding="utf-8"), re.M)
    assert match, name
    return match.group(1)


def test_overlay_touches_the_vision_nodes_and_adds_only_the_decoder():
    assert set(OVERLAY) == {*NODES, DECODER_SERVICE}
    for name in NODES:
        assert name in BASE, name
    # Декодера в боевом compose нет: деплой о нём не знает, убирает его hil.sh off.
    assert DECODER_SERVICE not in BASE
    assert OVERLAY[DECODER_SERVICE]["container_name"] == DECODER_SERVICE


def test_overlay_is_not_picked_up_by_deploy_or_audit():
    # Деплой и architecture_audit читают docker/*/docker-compose*.y*ml - оверлей HIL туда не попадает.
    assert not re.fullmatch(r"docker-compose.*\.ya?ml", "compose.hil.yaml")


def test_vision_nodes_take_depth_only_when_the_sim_gives_it():
    """Глубину сима включают флагом: без него узлы ждали бы поток, которого не будет."""
    assert _conf("HIL_SIM_DEPTH") == "false"
    for name in NODES:
        assert _env(OVERLAY[name])["DEPTH_ENABLED"] == "${HIL_SIM_DEPTH:-false}", name
        # Остальное окружение узла - боевое: пороги и модели на стенде те же, что на роботе.
        assert set(_env(OVERLAY[name])) <= {"DEPTH_ENABLED", "FACE_STORE_ROOT"}, name


def test_face_gallery_of_the_stand_is_required_and_is_not_the_live_one():
    env = {**_env(BASE["vision-face"]), **_env(OVERLAY["vision-face"])}
    assert env["FACE_STORE_ROOT"].startswith("${HIL_FACE_STORE:?")  # без пути - отказ compose, а не боевая галерея
    base_volumes = _volumes(BASE["vision-face"])
    overlay_volumes = _volumes(OVERLAY["vision-face"])
    assert base_volumes["/data/faces"] == "./data/faces"
    (target, source), = overlay_volumes.items()
    assert target.startswith("${HIL_FACE_STORE:?")
    assert source == "./data/faces_hil"
    assert source not in base_volumes.values()
    # Путь по умолчанию в hil.conf - не боевой каталог и не внутри него.
    assert _conf("HIL_FACE_STORE") == "/data/faces_hil"
    assert "FACE_STORE_ROOT" not in _env(OVERLAY["vision-hailo"])


def test_decoder_runs_the_repo_script_in_the_image_of_the_vision_nodes():
    service = OVERLAY[DECODER_SERVICE]
    assert service["image"].startswith("${HIL_VISION_IMAGE:?")  # образ - из закрепления hil.sh, не из .env
    assert service["pull_policy"] == "never"
    assert service["network_mode"] == BASE["vision-hailo"]["network_mode"] == "host"
    assert service["restart"] == "no"
    volumes = _volumes(service)
    assert volumes["/camera_decoder.py"].startswith("${HIL_DECODER_SCRIPT:?")
    for target in ("/ros_scripts", "/common_config"):
        assert volumes[target] == _volumes(BASE["vision-hailo"])[target], target
    command = service["command"]
    assert command[0] == BASE["vision-hailo"]["command"][0] == "/ros_scripts/ros_with_namespace.sh"
    assert "exec python3 /camera_decoder.py" in command[-1]
    rate = re.search(r"--hz \$\{HIL_SIM_VISION_HZ:-([\d.]+)\}", command[-1])
    angle = re.search(r"--hfov \$\{HIL_SIM_VISION_HFOV:-([\d.]+)\}", command[-1])
    assert float(rate.group(1)) == decoder.DEFAULT_HZ == float(_conf("HIL_SIM_VISION_HZ"))
    assert float(angle.group(1)) == decoder.DEFAULT_HFOV


def test_decoder_stops_like_an_rclpy_node():
    """Узел rclpy по SIGTERM не выходит (#5340): PID 1 - docker-init, сигнал остановки - SIGINT."""
    service = OVERLAY[DECODER_SERVICE]
    assert service["init"] is True
    assert service["stop_signal"] == "SIGINT"
    assert "hailort" not in yaml.safe_dump(service)  # клиентом службы Hailo декодер не является


def test_decoder_joins_the_same_zenoh_session_settings_as_the_vision_nodes():
    base = _env(BASE["vision-hailo"])
    env = _env(OVERLAY[DECODER_SERVICE])
    for key in ("ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "ROS_AUTOMATIC_DISCOVERY_RANGE", "ROBOT_ID",
                "ZENOH_SESSION_CONFIG_URI", "ZENOH_LISTEN_IP", "ZENOH_ROUTER_CHECK_ATTEMPTS"):
        assert env[key] == base[key], key


def test_hil_sh_names_are_those_of_the_overlay_and_the_decoder():
    script = HIL_SH.read_text(encoding="utf-8")
    assert f"VISION_DECODER={DECODER_SERVICE}\n" in script
    assert f"VISION_SIM=({' '.join(NODES)})\n" in script
    assert f'VISION_FIRST_FRAME_MARK="{decoder.FIRST_FRAME_MARK}"\n' in script
    # hil.sh передаёт compose ровно те переменные, без которых оверлей падает.
    required = set(re.findall(r"\$\{(HIL_[A-Z_]+):\?", (VISION / "compose.hil.yaml").read_text(encoding="utf-8")))
    assert required == {"HIL_VISION_IMAGE", "HIL_FACE_STORE", "HIL_DECODER_SCRIPT"}
    compose_call = re.search(r"^vision_compose\(\) \{.*?^\}", script, re.S | re.M).group(0)
    for name in required | {"HIL_SIM_DEPTH"}:
        assert f"{name}=$(q " in compose_call, name


def test_vision_on_the_stand_is_off_by_default():
    assert _conf("HIL_SIM_VISION") == "false"


def test_runbook_is_linked_and_names_what_the_code_has():
    """docs/runbooks/hil-vision.md: ссылка из оглавления; переменные, сроки и строки журнала - те, что в коде."""
    runbook = (REPO_ROOT / "docs" / "runbooks" / "hil-vision.md").read_text(encoding="utf-8")
    assert "runbooks/hil-vision.md" in (REPO_ROOT / "docs" / "README.md").read_text(encoding="utf-8")
    conf = HIL_CONF.read_text(encoding="utf-8")
    named = set(re.findall(r"\bHIL_[A-Z0-9_]+\b", runbook))
    assert {"HIL_SIM_VISION", "HIL_SIM_VISION_HZ", "HIL_FACE_STORE", "HIL_SIM_CAMERA"} <= named
    for name in named:
        assert re.search(rf'^: "\$\{{{name}:?=', conf, re.M), f"{name} назван в runbook, в hil.conf его нет"
    for name in ("HIL_VISION_FRAME_S", "HIL_VISION_READY_S"):
        assert f"`{name}`, {_conf(name)} с" in runbook, name
    assert f"`{_conf('HIL_FACE_STORE')}` внутри" in runbook
    assert f"«{decoder.FIRST_FRAME_MARK}»" in runbook
    script = HIL_SH.read_text(encoding="utf-8")
    for quoted in ("боевая галерея лиц за HIL не изменилась", "боевая галерея лиц за HIL ИЗМЕНИЛАСЬ"):
        assert quoted in runbook and quoted in script, quoted
    # Код возврата off при изменившейся галерее - тот, что назван в runbook.
    assert "выходит с кодом 3" in runbook
    assert re.search(r"^vision_verify_faces\(\) \{.*?return 3\n\}", script, re.S | re.M)
