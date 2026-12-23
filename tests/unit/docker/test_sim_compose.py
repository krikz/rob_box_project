"""Guard: docker/sim — профиль Gazebo поднимает БОЕВЫЕ узлы навигации Main Pi.

План docs/research/2026-11-04-gazebo-sim-navigation.md §6, шаг 2. Смысл сима —
крутить те же скрипты и конфиги, что на роботе, поэтому:

* robot-state-publisher, twist-mux, rtabmap, nav2, zenoh-router наследуются
  (``extends``) из docker/main/docker-compose.yaml и команду не переопределяют;
* сим отличается переменными USE_SIM_TIME / URDF_SIM, образом и сетью;
* сеть изолирована: ни host-сети, ни подключения роутера к облаку;
* боевая карта ``docker/main/maps`` в сим не монтируется.

Проверяется поведение compose-файлов (что запустит docker compose), а не тексты.
Docker не нужен.
"""

from __future__ import annotations

import re
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
SIM = REPO_ROOT / "docker" / "sim"
MAIN = REPO_ROOT / "docker" / "main"

NAV_SERVICES = ("robot-state-publisher", "twist-mux", "rtabmap", "imu-filter", "nav2")
EXTENDED = ("zenoh-router", *NAV_SERVICES)
# Железо робота, которое в симе заменяет сервис gazebo.
REPLACED_BY_GAZEBO = {"ros2-control", "lslidar"}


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


SIM_COMPOSE = _load(SIM / "compose.yaml")["services"]
MAIN_COMPOSE = _load(MAIN / "docker-compose.yaml")["services"]


def _env(service: dict) -> dict[str, str]:
    env = service.get("environment") or {}
    if isinstance(env, list):
        return dict(item.partition("=")[::2] for item in env)
    return {k: str(v) for k, v in env.items()}


def _depends(service: dict) -> set[str]:
    dep = service.get("depends_on") or []
    return set(dep if isinstance(dep, list) else dep.keys())


def test_nav_services_extend_robot_compose_without_own_command():
    for name in EXTENDED:
        svc = SIM_COMPOSE[name]
        assert svc["extends"] == {"file": "../main/docker-compose.yaml", "service": name}, name
        assert name in MAIN_COMPOSE, name
        # Своя команда = вторая реализация запуска: запрещено.
        assert "command" not in svc and "entrypoint" not in svc, name


def test_sim_time_switch_on_every_nav_node():
    for name in NAV_SERVICES:
        assert _env(SIM_COMPOSE[name]).get("USE_SIM_TIME") == "true", name
    assert _env(SIM_COMPOSE["gazebo"]).get("USE_SIM_TIME") == "true"
    assert _env(SIM_COMPOSE["robot-state-publisher"]).get("URDF_SIM") == "true"


def test_robot_compose_has_no_sim_switches():
    for name in NAV_SERVICES:
        env = _env(MAIN_COMPOSE[name])
        assert "USE_SIM_TIME" not in env and "URDF_SIM" not in env, name


def test_network_is_isolated_from_host_and_cloud():
    router = SIM_COMPOSE["zenoh-router"]
    assert router["network_mode"] == "none"
    endpoints = _env(router)["ZENOH_CONNECT_ENDPOINTS"]
    assert endpoints.startswith("tcp/127.0.0.1:"), endpoints
    assert _env(router)["ZENOH_LISTEN_IP"] == "127.0.0.1"
    for name, svc in SIM_COMPOSE.items():
        if name == "zenoh-router":
            continue
        assert svc["network_mode"] == "service:zenoh-router", name
        assert _env(svc)["ZENOH_LISTEN_IP"] == "127.0.0.1", name


def test_robot_map_is_not_mounted():
    for name in ("rtabmap", "nav2"):
        maps = [v for v in SIM_COMPOSE[name]["volumes"] if v.split(":")[1] == "/maps"]
        assert maps and all(v.startswith("sim-maps:") for v in maps), (name, maps)


def test_depends_on_only_sim_services_and_tracks_robot():
    for name, svc in SIM_COMPOSE.items():
        assert _depends(svc) <= set(SIM_COMPOSE), name
    robot_nav2 = _depends(MAIN_COMPOSE["nav2"])
    # Новая зависимость nav2 на роботе должна появиться и в симе (или быть заменена gazebo).
    assert robot_nav2 - REPLACED_BY_GAZEBO <= _depends(SIM_COMPOSE["nav2"])
    assert "gazebo" in _depends(SIM_COMPOSE["nav2"])


def test_gazebo_reads_robot_controller_config():
    vols = SIM_COMPOSE["gazebo"]["volumes"]
    assert "../main/config:/config:ro" in vols
    assert (MAIN / "config" / "controllers" / "controller_manager.yaml").is_file()


def _interpolate(value: str, environ: dict[str, str]) -> str:
    """Подстановка ``${VAR}`` / ``${VAR-def}`` / ``${VAR:-def}`` как в docker compose."""

    def repl(m: re.Match) -> str:
        name, op, default = m.group(1), m.group(2), m.group(3) or ""
        if name in environ and not (op == ":-" and environ[name] == ""):
            return environ[name]
        return default if op else ""

    return re.sub(r"\$\{(\w+)(?:(:-|-)([^}]*))?\}", repl, value)


def test_robot_compose_imu_is_off_by_default():
    """Решение Шифу 04.11: «заливаем, но пока не включаем» — без переменной IMU выключен."""
    for name in ("rtabmap", "imu-filter"):
        raw = _env(MAIN_COMPOSE[name])["RTABMAP_IMU_TOPIC"]
        assert _interpolate(raw, {}) == "", (name, raw)
        assert _interpolate(raw, {"RTABMAP_IMU_TOPIC": ""}) == "", (name, raw)
        # Явное включение в .env доходит до контейнеров.
        assert _interpolate(raw, {"RTABMAP_IMU_TOPIC": "/imu/data"}) == "/imu/data", name


def test_sim_compose_imu_is_off_like_robot():
    """#6314: сим по умолчанию как робот — без IMU (с IMU курс стартовал +90° к Gazebo)."""
    for name in ("rtabmap", "imu-filter"):
        raw = _env(SIM_COMPOSE[name])["RTABMAP_IMU_TOPIC"]
        assert _interpolate(raw, {}) == "", (name, raw)
        assert _interpolate(raw, {"RTABMAP_IMU_TOPIC": ""}) == "", (name, raw)
        # Прогон с IMU: RTABMAP_IMU_TOPIC=/imu/data в окружении compose.
        assert _interpolate(raw, {"RTABMAP_IMU_TOPIC": "/imu/data"}) == "/imu/data", (name, raw)


def test_video_overlay_changes_only_world_and_scenario():
    """compose.video.yaml (видео из Gazebo): навигация, сеть, железо — как у стенда."""
    video = _load(SIM / "compose.video.yaml")["services"]
    assert set(video) == {"gazebo", "bench"}
    for name, svc in video.items():
        assert set(svc) <= {"volumes", "command"}, name
    gz_cmd = " ".join(video["gazebo"]["command"])
    assert "rob_box_sim.video_overlay" in gz_cmd and "world:=/sim_video/world.sdf" in gz_cmd
    assert (REPO_ROOT / "src" / "rob_box_sim" / "scenarios" / "video.yaml").is_file()
    assert "/ws/install/rob_box_sim/share/rob_box_sim/scenarios/video.yaml" in video["bench"]["command"]


# ── Шаг 6: оверлеи Nav2 для сравнения контроллеров ───────────────────────────

SIM_NAV2 = REPO_ROOT / "src" / "rob_box_sim" / "config" / "nav2"
# Оверлей сима трогает только то, что сравнивается; остальное — боевой nav2_params.yaml.
OVERLAY_SECTIONS = {"controller_server", "planner_server", "global_costmap", "local_costmap"}
# Скорость (#6080) - ещё и сглаживатель: он режет команду контроллера, как в docker/main/config/nav2/speed_025.yaml.
SPEED_SECTIONS = {"controller_server", "velocity_smoother"}


def _overlay_paths(
    controller: str, planner: str, footprint: str, global_map: str = "static", tof: str = ""
) -> list[Path]:
    raw = _env(SIM_COMPOSE["nav2"])["NAV2_PARAMS_OVERLAYS"]
    raw = raw.replace("${SIM_GLOBAL_MAP:-static}", global_map)
    raw = raw.replace("${SIM_CONTROLLER:-dwb}", controller).replace("${SIM_PLANNER:-navfn}", planner)
    raw = raw.replace("${SIM_FOOTPRINT:-urdf}", footprint)
    raw = raw.replace("${SIM_TOF:+/sim_nav2/tof.yaml}", "/sim_nav2/tof.yaml" if tof else "")
    assert "$" not in raw, raw
    out = []
    for p in raw.split():
        assert p.startswith("/sim_nav2/"), p
        out.append(SIM_NAV2 / p[len("/sim_nav2/"):])
    return out


def test_nav2_overlays_mounted_and_exist_for_every_choice():
    assert "../../src/rob_box_sim/config/nav2:/sim_nav2:ro" in SIM_COMPOSE["nav2"]["volumes"]
    for controller in ("dwb", "rpp", "mppi"):
        for planner in ("navfn", "smac"):
            for footprint in ("radius", "urdf"):
                for global_map in ("static", "none"):
                    paths = _overlay_paths(controller, planner, footprint, global_map)
                    assert paths[0].name == f"global_{global_map}.yaml" and len(paths) == 4
                    for p in paths:
                        assert p.is_file(), p


def test_tof_overlay_is_last_and_only_with_the_flag():
    # Список слоёв глобальной карты в нём полный: положи его раньше global_static.yaml - дальномеры молча выпадут.
    choice = ("dwb", "navfn", "urdf", "static")
    assert _overlay_paths(*choice, tof="8") == [*_overlay_paths(*choice), SIM_NAV2 / "tof.yaml"]


def test_nav2_overlays_have_no_yaml_aliases():
    # Разбор параметров в rcl якоря и ссылки YAML не принимает, а PyYAML читает: без этой проверки файл прошёл бы
    # остальные тесты и уронил бы nav2 на старте.
    for path in sorted(SIM_NAV2.glob("*.yaml")):
        events = yaml.parse(path.read_text(encoding="utf-8"))
        anchors = [event.anchor for event in events if getattr(event, "anchor", None)]
        assert anchors == [], path.name


def test_mppi_checks_footprint_only_with_polygon_footprint():
    # С кругом robot_radius MPPI с consider_footprint=true не конфигурируется (замер шага 6). В Nav2 1.5 критик
    # препятствий — CostCritic (#6302): при несовпадении с габаритом costmap он пишет «Inconsistent configuration».
    def mppi_flag(*names):
        flag = None
        for n in names:
            doc = yaml.safe_load((SIM_NAV2 / n).read_text(encoding="utf-8"))
            fp = doc.get("controller_server", {}).get("ros__parameters", {}).get("FollowPath", {})
            flag = fp.get("CostCritic", {}).get("consider_footprint", flag)
        return flag

    assert mppi_flag("controller_mppi.yaml", "footprint_radius.yaml") is False
    assert mppi_flag("controller_mppi.yaml", "footprint_urdf.yaml") is True


def test_footprint_urdf_overlay_is_robot_value_and_default():
    """SIM_FOOTPRINT по умолчанию — габарит робота (замер 04.11), а не опытный."""
    assert "/sim_nav2/footprint_${SIM_FOOTPRINT:-urdf}.yaml" in _env(SIM_COMPOSE["nav2"])["NAV2_PARAMS_OVERLAYS"]
    robot = yaml.safe_load((MAIN / "config" / "nav2" / "nav2_params.yaml").read_text(encoding="utf-8"))
    doc = yaml.safe_load((SIM_NAV2 / "footprint_urdf.yaml").read_text(encoding="utf-8"))
    for cm in ("local_costmap", "global_costmap"):
        sim, real = doc[cm][cm]["ros__parameters"], robot[cm][cm]["ros__parameters"]
        assert sim["footprint"] == real["footprint"]
        assert sim["footprint_padding"] == real["footprint_padding"]


def test_footprint_radius_overlay_resets_polygon():
    # Непустой footprint в Nav2 главнее robot_radius: без "[]" оверлей «было» — no-op.
    doc = yaml.safe_load((SIM_NAV2 / "footprint_radius.yaml").read_text(encoding="utf-8"))
    for cm in ("local_costmap", "global_costmap"):
        p = doc[cm][cm]["ros__parameters"]
        assert p["footprint"] == "[]" and p["robot_radius"] == 0.45


def test_nav2_overlays_touch_only_compared_sections_and_name_plugin():
    plugins = {}
    for p in sorted(SIM_NAV2.glob("*.yaml")):
        doc = yaml.safe_load(p.read_text(encoding="utf-8"))
        allowed = SPEED_SECTIONS if p.name.startswith("speed_") else OVERLAY_SECTIONS
        assert set(doc) <= allowed, (p.name, set(doc))
        if p.name.startswith("controller_"):
            plugins[p.stem] = doc["controller_server"]["ros__parameters"]["FollowPath"]["plugin"]
        if p.name.startswith("planner_"):
            plugins[p.stem] = doc["planner_server"]["ros__parameters"]["GridBased"]["plugin"]
    assert plugins == {
        "controller_dwb": "dwb_core::DWBLocalPlanner",
        "controller_mppi": "nav2_mppi_controller::MPPIController",
        "controller_rpp": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
        # Nav2 1.5 (#6302): имена плагинов через «::».
        "planner_navfn": "nav2_navfn_planner::NavfnPlanner",
        "planner_smac": "nav2_smac_planner::SmacPlanner2D",
    }


def test_sim_and_robot_global_costmap_take_rtabmap_map():
    # С #4468 слой карты стоит и на роботе: сим по умолчанию повторяет боевые слои, а не опережает их.
    doc = yaml.safe_load((SIM_NAV2 / "global_static.yaml").read_text(encoding="utf-8"))
    gc = doc["global_costmap"]["global_costmap"]["ros__parameters"]
    assert gc["plugins"][0] == "static_layer"
    assert gc["static_layer"]["map_topic"] == "/rtabmap/map"
    robot = yaml.safe_load((MAIN / "config" / "nav2" / "nav2_params.yaml").read_text(encoding="utf-8"))
    robot_gc = robot["global_costmap"]["global_costmap"]["ros__parameters"]
    assert gc["plugins"] == robot_gc["plugins"]
    assert gc["static_layer"] == robot_gc["static_layer"]
    # «none» — контроль «как было на роботе до #4468»: те же слои без карты
    none = yaml.safe_load((SIM_NAV2 / "global_none.yaml").read_text(encoding="utf-8"))
    none_plugins = none["global_costmap"]["global_costmap"]["ros__parameters"]["plugins"]
    assert none_plugins == [name for name in robot_gc["plugins"] if name != "static_layer"]


def test_smoother_chain_is_on_by_default_in_sim_and_on_the_robot():
    # #5455, решение владельца 11.12.2026: сглаживатель в цепочке и на роботе. Оверлеи параметров — только сим.
    assert _env(SIM_COMPOSE["nav2"])["NAV2_SMOOTH_CMD_VEL"] == "${SIM_SMOOTH_CMD_VEL:-true}"
    env = _env(MAIN_COMPOSE["nav2"])
    assert env["NAV2_SMOOTH_CMD_VEL"] == "${NAV2_SMOOTH_CMD_VEL:-true}"
    assert "NAV2_PARAMS_OVERLAYS" not in env


def test_bare_behavior_footprint_is_on_by_default_in_sim_and_on_the_robot():
    # #6302, опыт «тупик» 20.12.2026: поведения на контуре корпуса без footprint_padding — и на роботе, и в симе;
    # в симе тот же выключатель под своим именем, как у сглаживателя.
    assert _env(SIM_COMPOSE["nav2"])["NAV2_BEHAVIOR_BARE_FOOTPRINT"] == "${SIM_BEHAVIOR_BARE_FOOTPRINT:-true}"
    assert _env(MAIN_COMPOSE["nav2"])["NAV2_BEHAVIOR_BARE_FOOTPRINT"] == "${NAV2_BEHAVIOR_BARE_FOOTPRINT:-true}"


def test_speed_overlay_is_off_by_default_in_sim_and_on_the_robot():
    # Вопрос владельца 20.12.2026 о скорости (#6302): оверлей 0.25 м/с включают на полу строкой в .env — сам набор
    # быстрее не едет. Сим — тот же файл под своим выключателем.
    assert _env(SIM_COMPOSE["nav2"])["NAV2_SPEED_OVERLAY"] == "${SIM_SPEED_OVERLAY:-}"
    assert _env(MAIN_COMPOSE["nav2"])["NAV2_SPEED_OVERLAY"] == "${NAV2_SPEED_OVERLAY:-}"


# ── Видео картографии: rtabmap в mapping только в симе ───────────────────────


def test_rtabmap_start_mode_is_localization_by_default_and_absent_on_robot():
    assert _env(SIM_COMPOSE["rtabmap"])["RTABMAP_START_MODE"] == "${SIM_RTABMAP_MODE:-localization}"
    assert _env(SIM_COMPOSE["rtabmap"])["USE_SIM_TIME"] == "true"  # mapping скрипт пускает только с ним
    assert "RTABMAP_START_MODE" not in _env(MAIN_COMPOSE["rtabmap"])
    # Команда та же, что у робота: режим добавляет start_rtabmap.sh, а не compose.
    assert "command" not in SIM_COMPOSE["rtabmap"]


def test_mapping_overlay_changes_only_bench_route_and_adds_recorder():
    mapping = _load(SIM / "compose.mapping.yaml")["services"]
    assert set(mapping) == {"bench", "maprec"}
    assert set(mapping["bench"]) == {"command"}
    assert "/ws/install/rob_box_sim/share/rob_box_sim/scenarios/mapping.yaml" in mapping["bench"]["command"]
    assert (REPO_ROOT / "src" / "rob_box_sim" / "scenarios" / "mapping.yaml").is_file()
    rec = mapping["maprec"]
    # Сеть, образ, тома и sim time — от стенда; рекордер не стартует с `up` без профиля.
    assert rec["extends"] == {"file": "compose.yaml", "service": "bench"}
    assert rec["profiles"] == ["bench"]
    assert "rob_box_sim.map_recorder" in rec["command"]
    script = (SIM / "record_mapping.sh").read_text(encoding="utf-8")
    assert "SIM_RTABMAP_MODE=mapping" in script and "compose.mapping.yaml" in script


# ── Сторож сирот FollowPath и финальный подъезд (#6302) ─────────────────────────

WATCHDOG = "followpath-watchdog"
WATCHDOG_START = MAIN / "scripts" / "teleop" / "start_followpath_watchdog.sh"


def _ros_parameters(command: list) -> dict:
    """Параметры узла из команды: пары ``-p имя:=значение``."""
    values = [command[index + 1] for index, item in enumerate(command[:-1]) if item == "-p"]
    return dict(value.split(":=", 1) for value in values)


def test_sim_runs_the_followpath_watchdog_of_the_robot():
    """Узел — тот же, что запускает боевой скрипт; стартует штатным ``up``, без профиля."""
    assert WATCHDOG in MAIN_COMPOSE, "на роботе контейнера больше нет — в симе он тоже не нужен"
    svc = SIM_COMPOSE[WATCHDOG]
    assert "profiles" not in svc
    command = svc["command"]
    assert command[0] == "/ros_scripts/ros_with_namespace.sh"
    module = command[command.index("-m") + 1]
    start = WATCHDOG_START.read_text(encoding="utf-8")
    assert f"exec python3 -m {module} --ros-args" in start
    # Проба здоровья — та же, что у контейнера робота.
    assert svc["healthcheck"]["test"] == MAIN_COMPOSE[WATCHDOG]["healthcheck"]["test"]


def test_sim_watchdog_gets_the_parameters_of_the_robot_start_script():
    start = WATCHDOG_START.read_text(encoding="utf-8")
    parameters = _ros_parameters(SIM_COMPOSE[WATCHDOG]["command"])
    assert parameters["use_sim_time"] == "true"
    # Срок сироты — умолчание боевого скрипта.
    default = re.search(r"orphan_timeout_s:=\"\$\{ORPHAN_TIMEOUT_S:-([0-9.]+)\}\"", start)
    assert default, "боевой скрипт больше не задаёт orphan_timeout_s"
    assert _interpolate(parameters["orphan_timeout_s"], {}) == default.group(1)
    # Проход у стены (#4607) — FollowPath без родительской цели: на его время срок поднимают переменной сима.
    assert _interpolate(parameters["orphan_timeout_s"], {"SIM_ORPHAN_TIMEOUT_S": "600"}) == "600"
    # Сторож локализации включён, как на роботе (LOCALIZATION_GUARD:-on), и выключается переменной сима.
    assert 'case "${LOCALIZATION_GUARD:-on}"' in start
    assert parameters["localization_guard_enabled"] == "${SIM_LOCALIZATION_GUARD:-true}"
    # Все параметры, что передаёт боевой скрипт, переданы и здесь.
    passed_by_robot = set(re.findall(r"-p ([a-z_]+):=", start))
    assert passed_by_robot <= set(parameters), passed_by_robot - set(parameters)


def test_sim_watchdog_reads_robot_sources_and_robot_nav2_params():
    """Пакеты узла идут из чекаута (в образе сима их нет), допуски цели — из боевого nav2_params.yaml."""
    svc = SIM_COMPOSE[WATCHDOG]
    volumes = {volume.split(":")[1]: volume.split(":")[0] for volume in svc["volumes"]}
    search_path = _env(svc)["PYTHONPATH"].split(":")
    for package in ("rob_box_teleop", "rob_box_nav_common"):
        mounted = [target for target, source in volumes.items() if source == f"../../src/{package}/{package}"]
        assert len(mounted) == 1, package
        parent, _, leaf = mounted[0].rpartition("/")
        assert leaf == package and parent in search_path, (package, mounted[0], search_path)
        assert (REPO_ROOT / "src" / package / package / "__init__.py").is_file(), package
    assert volumes["/config"] == "../main/config"
    assert (MAIN / "config" / "nav2" / "nav2_params.yaml").is_file()
    assert all(volume.endswith(":ro") for volume in svc["volumes"])


def test_sim_watchdog_starts_after_nav2_and_the_mux():
    """Подъезд шлёт команду в twist_mux, сторож отменяет цели controller_server: оба должны быть подняты."""
    assert {"nav2", "twist-mux"} <= _depends(SIM_COMPOSE[WATCHDOG])


# ── Сторож корпуса (#6629 п. 3) ─────────────────────────────────────────────────

GUARD = "proximity-guard"
GUARD_START = MAIN / "scripts" / "teleop" / "start_proximity_guard.sh"


def test_sim_runs_the_proximity_guard_of_the_robot():
    """Тот же узел, что запускает боевой скрипт; стартует штатным ``up``, без профиля (как на роботе — всегда)."""
    assert GUARD in MAIN_COMPOSE, "на роботе сторожа больше нет — в симе он тоже не нужен"
    svc = SIM_COMPOSE[GUARD]
    assert "profiles" not in svc
    command = svc["command"]
    assert command[0] == "/ros_scripts/ros_with_namespace.sh"
    module = command[command.index("-m") + 1]
    assert f"exec python3 -m {module} --ros-args" in GUARD_START.read_text(encoding="utf-8")
    assert svc["healthcheck"]["test"] == MAIN_COMPOSE[GUARD]["healthcheck"]["test"]


def test_sim_guard_keeps_the_stop_and_drops_only_the_alarm_outputs():
    """Мигалка и голос — сообщения диалога, в образе сима их нет; стоп и пороги — умолчания узла, как на роботе."""
    start = GUARD_START.read_text(encoding="utf-8")
    parameters = _ros_parameters(SIM_COMPOSE[GUARD]["command"])
    assert parameters == {"use_sim_time": "true", "alarm_outputs": "false"}
    # Пороги боевой скрипт не передаёт — умолчания узла; если начнёт, сим должен получить их же.
    assert set(re.findall(r"-p ([a-z_]+):=", start)) <= set(parameters)


def test_sim_guard_reads_robot_sources_and_robot_config():
    """Пакеты узла — из чекаута (в образе сима их нет); корпус и входы mux — из боевых nav2_params и twist_mux."""
    svc = SIM_COMPOSE[GUARD]
    volumes = {volume.split(":")[1]: volume.split(":")[0] for volume in svc["volumes"]}
    search_path = _env(svc)["PYTHONPATH"].split(":")
    for package in ("rob_box_teleop", "rob_box_nav_common"):
        mounted = [target for target, source in volumes.items() if source == f"../../src/{package}/{package}"]
        assert len(mounted) == 1, package
        parent, _, leaf = mounted[0].rpartition("/")
        assert leaf == package and parent in search_path, (package, mounted[0], search_path)
        assert (REPO_ROOT / "src" / package / package / "__init__.py").is_file(), package
    # Ядро диалога — пакет по пину (#4932), копию src/rob_box_core CI убирает: сторожу без тревоги оно не нужно.
    assert not any("rob_box_core" in source for source in volumes.values())
    assert volumes["/config"] == "../main/config"
    node = (REPO_ROOT / "src" / "rob_box_teleop" / "rob_box_teleop" / "proximity_guard_node.py").read_text(
        encoding="utf-8"
    )
    for key, path in (("footprint_file", "nav2/nav2_params.yaml"), ("twist_mux_file", "twist_mux/twist_mux.yaml")):
        assert f'"{key}": "/config/{path}"' in node, key
        assert (MAIN / "config" / path).is_file(), path
    assert all(volume.endswith(":ro") for volume in svc["volumes"])


def test_sim_guard_starts_with_the_mux_and_the_scan():
    """Стоп идёт в twist_mux (cmd_vel_emergency), скан и одометрию даёт Gazebo — вместо lslidar и ros2-control робота."""
    assert {"twist-mux", "gazebo"} <= _depends(SIM_COMPOSE[GUARD])
    assert "lslidar" in _depends(MAIN_COMPOSE[GUARD])
