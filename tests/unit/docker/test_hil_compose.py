"""Guard: оверлеи HIL (эпик #4371) — сим под ID робота, Main Pi на sim time, боевые данные не тронуты.

План docs/research/2026-11-04-hil-robot-on-gazebo-data.md §1.2, §3.3, §5. Проверяется,
что запустит docker compose с оверлеем (слияние как у compose: env и тома по ключу/target),
а не тексты. Docker не нужен. Боевой режим сима (compose.yaml без оверлея) проверяет
test_sim_compose.py — его тесты не меняются.
"""

from __future__ import annotations

import re
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
SIM = REPO_ROOT / "docker" / "sim"
MAIN = REPO_ROOT / "docker" / "main"
HIL_CONF = REPO_ROOT / "scripts" / "hil" / "hil.conf"

NAV_SERVICES = ("robot-state-publisher", "twist-mux", "rtabmap", "imu-filter", "nav2")


class _Loader(yaml.SafeLoader):
    """SafeLoader + теги слияния compose (``!override`` / ``!reset``)."""


def _passthrough(loader, node):
    if isinstance(node, yaml.SequenceNode):
        return loader.construct_sequence(node)
    if isinstance(node, yaml.MappingNode):
        return loader.construct_mapping(node)
    return loader.construct_scalar(node)


_Loader.add_constructor("!override", _passthrough)
_Loader.add_constructor("!reset", _passthrough)


def _load(path: Path) -> dict:
    return yaml.load(path.read_text(encoding="utf-8"), Loader=_Loader)  # noqa: S506 — SafeLoader


SIM_BASE = _load(SIM / "compose.yaml")["services"]
SIM_HIL = _load(SIM / "compose.hil.yaml")["services"]
MAIN_BASE = _load(MAIN / "docker-compose.yaml")["services"]
MAIN_HIL = _load(MAIN / "compose.hil.yaml")["services"]


def _env(service: dict) -> dict[str, str]:
    env = service.get("environment") or {}
    if isinstance(env, list):
        return dict(item.partition("=")[::2] for item in env)
    return {k: str(v) for k, v in env.items()}


def _merged_env(base: dict, overlay: dict) -> dict[str, str]:
    return {**_env(base), **_env(overlay)}


def _merged_volumes(base: dict, overlay: dict) -> dict[str, str]:
    """target → source, как compose сливает тома оверлея (по target)."""
    out = {}
    for v in [*(base.get("volumes") or []), *(overlay.get("volumes") or [])]:
        parts = v.split(":")
        src, target = (parts[0], parts[1]) if not v.startswith("${") else _split_var_volume(v)
        out[target] = src
    return out


def _split_var_volume(v: str) -> tuple[str, str]:
    m = re.match(r"^(\$\{[^}]*\}[^:]*):([^:]+)", v)
    assert m, v
    return m.group(1), m.group(2)


# ── Песочница ────────────────────────────────────────────────────────────────


def test_hil_runs_only_router_and_gazebo_on_sandbox():
    active = {
        name for name in {*SIM_BASE, *SIM_HIL}
        if not (SIM_HIL.get(name, {}).get("profiles") or SIM_BASE.get(name, {}).get("profiles"))
    }
    assert active == {"zenoh-router", "gazebo"}
    for name in NAV_SERVICES:
        assert SIM_HIL[name]["profiles"] == ["sim-only"], name
    # Сторож сирот в HIL — контейнер робота (оверлей main ниже); его копия на песочнице отменяла бы те же цели.
    assert SIM_HIL["followpath-watchdog"]["profiles"] == ["sim-only"]
    # Сторож корпуса в HIL — тоже контейнер робота (#6629): копия на песочнице слала бы стоп мимо него.
    assert SIM_HIL["proximity-guard"]["profiles"] == ["sim-only"]
    assert SIM_HIL["gazebo"]["depends_on"] == ["zenoh-router"]


def test_hil_publishes_under_robot_id_not_sim():
    for name in ("zenoh-router", "gazebo"):
        env = _merged_env(SIM_BASE[name], SIM_HIL[name])
        assert env["ROBOT_ID"].startswith("${HIL_ROBOT_ID:?"), name   # без ID — отказ compose
        assert env["ZENOH_LISTEN_IP"].startswith("${HIL_SANDBOX_IP:?"), name
        assert SIM_HIL[name]["network_mode"] == "host", name
    assert _env(SIM_HIL["zenoh-router"])["ZENOH_CONNECT_ENDPOINTS"].startswith("${HIL_ZENOH_CONNECT:?")


def test_sim_router_runs_the_stock_zenoh_of_the_robot_version():
    """Роутер сима наследует сервис Main Pi, но не его образ: у платы это образ arm64 из реестра площадки
    (ADR-0179), а сим — amd64. У сима один роутер, памяти он не копит: образ штатный, той же версии zenoh."""
    image = SIM_BASE["zenoh-router"]["image"]
    assert image.startswith("eclipse/zenoh:"), image
    version = image.split(":", 1)[1]
    robot_image = MAIN_BASE["zenoh-router"]["image"]
    assert re.search(rf":zenoh-router-{re.escape(version)}-pr\d+$", robot_image), (image, robot_image)


def test_sandbox_router_in_hil_runs_the_fixed_zenoh_of_the_robot():
    """В HIL роутер песочницы подключён к роутерам робота, и узлы стенда рождаются у него. Со штатным роутером
    каждый такой узел оставляет память в роутерах и узлах робота (ADR-0179 §4, опыт Э6). Поэтому оверлей ставит
    образ с тем же исправлением и той же версии zenoh, что у плат; имя — одно в оверлее и в hil.conf."""
    image = SIM_HIL["zenoh-router"]["image"]
    default = re.fullmatch(r"\$\{HIL_ROUTER_IMAGE:-(rob_box_zenoh_router:(\d+\.\d+\.\d+-pr\d+))\}", image)
    assert default, image
    robot_image = MAIN_BASE["zenoh-router"]["image"]
    assert robot_image.endswith(f":zenoh-router-{default.group(2)}"), (image, robot_image)
    in_conf = re.search(r'^: "\$\{HIL_ROUTER_IMAGE:=([^}]+)\}"$', HIL_CONF.read_text(encoding="utf-8"), re.M)
    assert in_conf, "в scripts/hil/hil.conf нет умолчания HIL_ROUTER_IMAGE"
    assert in_conf.group(1) == default.group(1)


def test_hil_camera_of_the_sim_is_one_switch_for_the_sensor_and_the_stream():
    """Камера сима в HIL (шаг 2b плана HIL): один выключатель SIM_CAMERA включает и сенсор в URDF (окружение
    контейнера gazebo, его читает rob_box.xacro), и мост с JPEG-потоком (аргумент launch). По умолчанию выключена."""
    env = _merged_env(SIM_BASE["gazebo"], SIM_HIL["gazebo"])
    assert env["SIM_CAMERA"] == "${SIM_CAMERA:-false}"
    command = SIM_HIL["gazebo"]["command"]
    assert "camera:=${SIM_CAMERA:-false}" in command
    assert "camera_stream_hz:=${SIM_CAMERA_STREAM_HZ:-5}" in command
    assert "camera_stream_quality:=${SIM_CAMERA_STREAM_QUALITY:-70}" in command
    # Аргументы идут после world:= — их получает hil_run.sh и отдаёт ros2 launch как есть.
    assert command.index("camera:=${SIM_CAMERA:-false}") > command.index("/hil_run.sh")


def test_camera_sensor_size_and_rate_reach_the_urdf_with_its_own_defaults():
    """Частоту и размер кадра сенсора xacro читает из окружения контейнера: compose их туда кладёт, умолчания —
    те же числа, что в rob_box.xacro; в hil.conf — те же (иначе «выключено» и «включено без настройки» разошлись бы)."""
    xacro = (REPO_ROOT / "src" / "rob_box_description" / "urdf" / "rob_box.xacro").read_text(encoding="utf-8")
    conf = HIL_CONF.read_text(encoding="utf-8")
    env = _env(SIM_BASE["gazebo"])
    for name, hil_name in (
        ("SIM_CAMERA_HZ", "HIL_SIM_CAMERA_HZ"),
        ("SIM_CAMERA_WIDTH", "HIL_SIM_CAMERA_WIDTH"),
        ("SIM_CAMERA_HEIGHT", "HIL_SIM_CAMERA_HEIGHT"),
    ):
        in_xacro = re.search(rf"\$\(optenv {name} (\d+)\)", xacro)
        assert in_xacro, name
        assert env[name] == f"${{{name}:-{in_xacro.group(1)}}}", name
        in_conf = re.search(rf'^: "\$\{{{hil_name}:=(\d+)\}}"$', conf, re.M)
        assert in_conf and in_conf.group(1) == in_xacro.group(1), hil_name
    assert re.search(r'^: "\$\{HIL_SIM_CAMERA:=false\}"$', conf, re.M)


def test_base_sim_mode_stays_isolated():
    # Боевой режим сима не меняется: ID sim, сети нет.
    assert _env(SIM_BASE["zenoh-router"])["ROBOT_ID"] == "sim"
    assert SIM_BASE["zenoh-router"]["network_mode"] == "none"
    assert "hil_run.sh" not in " ".join(SIM_BASE["gazebo"]["command"])


def test_hil_gazebo_runs_under_guard():
    cmd = SIM_HIL["gazebo"]["command"]
    assert cmd[:2] == ["/ros_scripts/ros_with_namespace.sh", "/hil_run.sh"]
    assert "./hil_run.sh:/hil_run.sh:ro" in SIM_HIL["gazebo"]["volumes"]
    script = (SIM / "hil_run.sh").read_text(encoding="utf-8")
    # Порядок: precheck до launch, launch с hil:=true, watch рядом.
    assert script.index("python3 -m rob_box_sim.hil precheck") < script.index(
        'ros2 launch rob_box_sim sim.launch.py hil:=true "$@" &'
    )
    assert "python3 -m rob_box_sim.hil watch" in script
    assert _env(SIM_HIL["gazebo"])["HIL_GUARD_NO_LINK"] == "${HIL_GUARD_NO_LINK:-0}"


# ── Main Pi ──────────────────────────────────────────────────────────────────


def test_main_overlay_touches_only_nav_loop():
    # + proximity-guard: звук защиты в HIL гасится флагом HIL_GUARD_SOUND (#4470)
    # + followpath-watchdog (#4458): сторож сирот FollowPath считает таймаут по sim time
    # + perception (#5896): hil.sh пересоздаёт его только в сеансе с перелокализацией (HIL_CEILING_RELOC=true)
    assert set(MAIN_HIL) == set(NAV_SERVICES) | {"proximity-guard", "followpath-watchdog", "perception"}
    assert "ros2-control" not in MAIN_HIL and "lslidar" not in MAIN_HIL
    for name, svc in MAIN_HIL.items():
        assert set(svc) <= {"environment", "volumes"}, name
        assert _env(svc)["USE_SIM_TIME"] == "true", name
        allowed = {"USE_SIM_TIME"} | ({"RTABMAP_START_MODE"} if name == "rtabmap" else set())
        allowed |= {"HIL_GUARD_SOUND"} if name == "proximity-guard" else set()
        allowed |= {"ORPHAN_TIMEOUT_S"} if name == "followpath-watchdog" else set()
        allowed |= {"CEILING_RELOCALIZATION_ENABLED"} if name == "perception" else set()
        # + robot-state-publisher (#5790): наклон камеры в URDF робота на время HIL - тот же, что у камеры сима.
        # + курс лидара (#6715): на роботе звено lslidar_n10 повёрнуто на -7,7°, лидар Gazebo идеальный - в HIL 0.
        allowed |= {"CAMERA_TILT_UP_DEG", "LIDAR_MOUNT_YAW_DEG"} if name == "robot-state-publisher" else set()
        # + дальномеры у пола (#6972): выключены у всех, кто читает TOF_SENSORS, см. test_tof_sensors_switch.py.
        allowed |= {"TOF_SENSORS"} if "TOF_SENSORS" in _env(MAIN_BASE[name]) else set()
        if name == "proximity-guard":
            assert _env(svc)["HIL_GUARD_SOUND"] == "${HIL_GUARD_SOUND:-off}"
        if name == "robot-state-publisher":
            assert _env(svc)["CAMERA_TILT_UP_DEG"] == "${HIL_CAMERA_TILT_UP_DEG:-0}"
            assert _env(svc)["LIDAR_MOUNT_YAW_DEG"] == "0"
        assert set(_env(svc)) == allowed, name


def test_orphan_timeout_of_the_stand_defaults_to_the_robot():
    """Срок сироты FollowPath (#4458) на стенде — как на роботе; длиннее он только на проход обхода у стен (#4607).
    У боевого followpath-watchdog переменной нет: его срок — умолчание стартового скрипта."""
    start = (MAIN / "scripts" / "teleop" / "start_followpath_watchdog.sh").read_text(encoding="utf-8")
    robot = re.search(r"orphan_timeout_s:=\"\$\{ORPHAN_TIMEOUT_S:-([0-9.]+)\}\"", start)
    assert robot, "боевой скрипт больше не задаёт orphan_timeout_s"
    stand = _env(MAIN_HIL["followpath-watchdog"])["ORPHAN_TIMEOUT_S"]
    assert stand == f"${{HIL_ORPHAN_TIMEOUT_S:-{robot.group(1)}}}"
    conf = re.search(r'^: "\$\{HIL_ORPHAN_TIMEOUT_S:=([0-9.]+)\}"$', HIL_CONF.read_text(encoding="utf-8"), re.M)
    assert conf and conf.group(1) == robot.group(1)
    assert "ORPHAN_TIMEOUT_S" not in (MAIN / "docker-compose.yaml").read_text(encoding="utf-8")


def test_main_overlay_moves_maps_off_live_map():
    for name in ("rtabmap", "nav2", "perception"):
        base_maps = _merged_volumes(MAIN_BASE[name], {})["/maps"]
        assert base_maps == "./maps", name   # боевая карта мастерской
        merged = _merged_volumes(MAIN_BASE[name], MAIN_HIL[name])
        assert merged["/maps"].startswith("${HIL_MAPS_DIR:?"), (name, merged["/maps"])
    # Слои карт стенда (#4369) — в том же каталоге HIL, а не среди слоёв мастерской.
    layer = _merged_volumes(MAIN_BASE["perception"], MAIN_HIL["perception"])["/map_layer"]
    assert layer.startswith("${HIL_MAPS_DIR:?") and layer.endswith("}/layer"), layer
    text = (MAIN / "compose.hil.yaml").read_text(encoding="utf-8")
    assert "/data" not in text.split("services:", 1)[1]


def test_ceiling_relocalization_is_a_separate_switch_of_the_stand():
    """Перелокализация по меткам потолка на стенде (#5896): включает её только HIL_CEILING_RELOC, а не значение для
    робота из docker/main/.env. USE_SIM_TIME у perception ставит только оверлей - по нему hil.sh status и off отличают
    контейнер стенда от боевого, когда замка уже нет."""
    base = _env(MAIN_BASE["perception"])
    assert base["CEILING_RELOCALIZATION_ENABLED"] == "${CEILING_RELOCALIZATION_ENABLED:-false}"
    assert "USE_SIM_TIME" not in base
    merged = _merged_env(MAIN_BASE["perception"], MAIN_HIL["perception"])
    assert merged["CEILING_RELOCALIZATION_ENABLED"] == "true"
    conf = HIL_CONF.read_text(encoding="utf-8")
    assert re.search(r'^: "\$\{HIL_CEILING_RELOC:=false\}"$', conf, flags=re.MULTILINE)


def test_main_overlay_is_not_picked_up_by_deploy_or_audit():
    # Деплой и architecture_audit читают docker/*/docker-compose*.y*ml — оверлей HIL туда не попадает.
    assert not re.fullmatch(r"docker-compose.*\.ya?ml", "compose.hil.yaml")


def test_main_rtabmap_mapping_only_with_sim_time():
    env = _merged_env(MAIN_BASE["rtabmap"], MAIN_HIL["rtabmap"])
    assert env["RTABMAP_START_MODE"] == "${HIL_RTABMAP_MODE:-mapping}"
    assert env["USE_SIM_TIME"] == "true"


def test_camera_extra_tilt_defaults_to_zero_and_never_reaches_the_robot():
    """#5790: проставка 15° — в rob_box.xacro у всех; добавочный наклон для опытов — 0 в симе и на стенде, у боевого
    robot-state-publisher переменной нет."""
    sim_env = _load(SIM / "compose.yaml")["x-sim-env"]
    assert sim_env["CAMERA_TILT_UP_DEG"] == "${SIM_CAMERA_TILT_UP_DEG:-0}"
    assert _env(SIM_BASE["gazebo"])["CAMERA_TILT_UP_DEG"] == "${SIM_CAMERA_TILT_UP_DEG:-0}"
    # В HIL тоже 0: hil.sh до #5790 угол не передаёт, робот тогда без добавки - сим должен быть тоже.
    hil_env = _merged_env(SIM_BASE["gazebo"], SIM_HIL["gazebo"])
    assert hil_env["CAMERA_TILT_UP_DEG"] == "${SIM_CAMERA_TILT_UP_DEG:-0}"
    assert "CAMERA_TILT_UP_DEG" not in _env(MAIN_BASE["robot-state-publisher"])
    assert "CAMERA_TILT_UP_DEG" not in (MAIN / "docker-compose.yaml").read_text(encoding="utf-8")
    conf = HIL_CONF.read_text(encoding="utf-8")
    assert re.search(r'^: "\$\{HIL_CAMERA_TILT_UP_DEG:=0\}"$', conf, flags=re.MULTILINE)
