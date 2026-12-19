"""Сторож ``docker/common/scripts/ros_tool.sh`` — короткоживущая команда ROS в работающем контейнере (#5242).

Что защищает. 11.12.2026 на роботе 50 короткоживущих узлов подряд, запущенных как служба (режим peer), оставили
в процессах ROS Main Pi +44 МиБ. Те же 50 узлов с ``ZENOH_CONFIG_OVERRIDE`` этого скрипта — от +1,7 до +4,9 МиБ
(три серии). Значение переменной в тесте — то самое, с которым шёл замер. Кто меняет строку, тот повторяет замер.

Тесты исполняют настоящий скрипт в bash. Docker и ROS не нужны.
"""

from __future__ import annotations

import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
COMMON = REPO_ROOT / "docker" / "common"
TOOL_SCRIPT = COMMON / "scripts" / "ros_tool.sh"
SESSION_TEMPLATE = COMMON / "config" / "zenoh_session_config.json5"
DEPLOY_WORKFLOW = REPO_ROOT / ".github" / "workflows" / "L-Deploy and Verify.yml"
ROLES = ("main", "vision", "sound")

# С этой строкой шёл замер на роботе 11.12.2026 (#5242): три серии по 50 узлов, частоты тем прежние.
MEASURED_OVERRIDE = (
    'mode="client";'
    'access_control={enabled:true,default_permission:"allow",'
    'rules:[{id:"no_parameter_events",messages:["put"],flows:["egress"],permission:"deny",'
    'key_exprs:["**/parameter_events/**"]}],'
    'subjects:[{id:"any"}],policies:[{rules:["no_parameter_events"],subjects:["any"]}]}'
)

BASH = shutil.which("bash")
needs_bash = pytest.mark.skipif(BASH is None, reason="нет bash в PATH")
linux_only = pytest.mark.skipif(sys.platform != "linux", reason="сигналы и timeout — на Linux, как в контейнере")


def _run(tmp_path: Path, *arguments: str, session: str | None = "ready", **extra: str) -> subprocess.CompletedProcess:
    """Запускает скрипт. session='ready' — конфиг сессии уже создан службой; None — переменная не задана."""
    env = {
        "PATH": os.environ.get("PATH", ""),
        "ROS_TOOL_RMW_LIBRARY": (tmp_path / "нет-такой-библиотеки.so").as_posix(),
        # Запас памяти (#5743) скрипт читает из cgroup. Каталога нет — проверки нет: тесты не зависят от лимита
        # памяти машины, на которой идут. Тесты проверки запаса подставляют свой каталог.
        "ROS_TOOL_CGROUP_ROOT": (tmp_path / "нет-cgroup").as_posix(),
        # Окружение ROS скрипт подключает из /opt/ros и /ws/install. Каталога нет — подключать нечего: тесты не
        # зависят от того, стоит ли ROS на машине, на которой идут. Тесты окружения подставляют свой каталог.
        "ROS_TOOL_SETUP_ROOT": (tmp_path / "нет-ros").as_posix(),
    }
    if session == "ready":
        config = tmp_path / "session.json5"
        config.write_text("СЛУЖЕБНЫЙ КОНФИГ\n", encoding="utf-8")
        env["ZENOH_SESSION_CONFIG_URI"] = config.as_posix()
    elif session is not None:
        env["ZENOH_SESSION_CONFIG_URI"] = session
    env.update(extra)
    return subprocess.run(
        [BASH, TOOL_SCRIPT.as_posix(), *arguments],
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        check=False,
    )


def _print_variable(name: str) -> tuple[str, ...]:
    return ("bash", "-c", f'printf %s "${name}"')


@needs_bash
def test_command_gets_the_override_measured_on_the_robot(tmp_path: Path) -> None:
    res = _run(tmp_path, *_print_variable("ZENOH_CONFIG_OVERRIDE"))
    assert res.returncode == 0, res.stderr
    assert res.stdout == MEASURED_OVERRIDE
    assert res.stderr == ""


def _pairs(override: str) -> dict[str, str]:
    """Пары ключ=значение так, как их делит rmw_zenoh: по точке с запятой, затем по первому знаку равенства."""
    pairs = {}
    for item in override.split(";"):
        key, _, value = item.partition("=")
        pairs[key] = value
    return pairs


def _relaxed_json(value: str) -> dict:
    return json.loads(re.sub(r"([{,])([a-z_]+):", r'\1"\2":', value))


def test_override_is_client_mode_with_one_deny_rule_for_own_parameter_events() -> None:
    pairs = _pairs(MEASURED_OVERRIDE)
    assert sorted(pairs) == ["access_control", "mode"], "в значении появилась точка с запятой — rmw_zenoh разрежет пару"
    assert pairs["mode"] == '"client"'
    access = _relaxed_json(pairs["access_control"])
    assert access["enabled"] is True
    assert access["default_permission"] == "allow", "запрет по умолчанию отрезал бы команде весь обмен"
    assert access["rules"] == [
        {
            "id": "no_parameter_events",
            "messages": ["put"],
            "flows": ["egress"],
            "permission": "deny",
            "key_exprs": ["**/parameter_events/**"],
        }
    ]
    assert access["subjects"] == [{"id": "any"}]
    assert access["policies"] == [{"rules": ["no_parameter_events"], "subjects": ["any"]}]


@needs_bash
def test_peer_mode_only_stops_own_parameter_events(tmp_path: Path) -> None:
    """Команда на песочнице стенда: режим сессии прежний, путь данных от сима прямой; в /parameter_events она молчит."""
    res = _run(tmp_path, "-m", "peer", *_print_variable("ZENOH_CONFIG_OVERRIDE"))
    assert res.returncode == 0, res.stderr
    assert res.stdout == MEASURED_OVERRIDE.removeprefix('mode="client";')
    assert sorted(_pairs(res.stdout)) == ["access_control"]


@needs_bash
def test_mode_and_time_limit_keys_combine_in_any_order(tmp_path: Path) -> None:
    for keys in (("-m", "peer", "-t", "5"), ("-t", "5", "-m", "peer")):
        res = _run(tmp_path, *keys, *_print_variable("ZENOH_CONFIG_OVERRIDE"))
        assert res.returncode == 0, res.stderr
        assert "mode=" not in res.stdout
    res = _run(tmp_path, "-m", "client", *_print_variable("ZENOH_CONFIG_OVERRIDE"))
    assert res.stdout == MEASURED_OVERRIDE


@needs_bash
def test_callers_override_is_kept_and_the_tool_pairs_come_last(tmp_path: Path) -> None:
    res = _run(
        tmp_path,
        *_print_variable("ZENOH_CONFIG_OVERRIDE"),
        ZENOH_CONFIG_OVERRIDE='mode="peer";transport/link/tx/lease=10000',
    )
    assert res.returncode == 0, res.stderr
    assert res.stdout == 'mode="peer";transport/link/tx/lease=10000;' + MEASURED_OVERRIDE
    # При совпадении ключа действует последняя пара: режим остаётся client.
    assert _pairs(res.stdout)["mode"] == '"client"'


@needs_bash
def test_command_logs_only_zenoh_errors_unless_asked(tmp_path: Path) -> None:
    """Службы работают с RUST_LOG=zenoh=info, а zenoh пишет журнал в stdout: пробе это пять лишних строк."""
    res = _run(tmp_path, *_print_variable("RUST_LOG"), RUST_LOG="zenoh=info")
    assert res.stdout == "zenoh=error"
    res = _run(tmp_path, *_print_variable("RUST_LOG"), RUST_LOG="zenoh=info", ROS_TOOL_RUST_LOG="zenoh=debug")
    assert res.stdout == "zenoh=debug"


@needs_bash
def test_existing_session_config_is_used_as_is(tmp_path: Path) -> None:
    """Файл конфига читают узлы служб в режиме peer. Команда его не трогает (и гонки #5354 при этом нет)."""
    res = _run(tmp_path, *_print_variable("ZENOH_SESSION_CONFIG_URI"))
    assert res.returncode == 0, res.stderr
    config = tmp_path / "session.json5"
    assert res.stdout == config.as_posix()
    assert config.read_text(encoding="utf-8") == "СЛУЖЕБНЫЙ КОНФИГ\n"
    assert sorted(item.name for item in tmp_path.iterdir()) == ["session.json5"]


@needs_bash
def test_missing_session_config_is_rendered_silently_in_peer_mode(tmp_path: Path) -> None:
    """Новый контейнер (`docker compose run`): файла ещё нет. Вывод команды остаётся чистым."""
    config = tmp_path / "fresh.json5"
    res = _run(
        tmp_path,
        "echo",
        "ВЫВОД-КОМАНДЫ",
        session=config.as_posix(),
        ROBOT_ID="RBXU100001",
        ZENOH_LISTEN_IP="10.1.1.10",
        ZENOH_SESSION_TEMPLATE=SESSION_TEMPLATE.as_posix(),
    )
    assert res.returncode == 0, res.stdout + res.stderr
    assert res.stdout == "ВЫВОД-КОМАНДЫ\n"
    text = config.read_text(encoding="utf-8")
    assert re.search(r'^\s*mode: "peer",', text, re.M), "файл общий со службами: режим в нём остаётся peer"
    assert re.search(r'^\s*namespace: "robots/RBXU100001",', text, re.M)
    assert "tcp/10.1.1.10:7447" in text


@needs_bash
def test_failed_render_stops_the_tool_and_shows_the_reason(tmp_path: Path) -> None:
    res = _run(
        tmp_path,
        "echo",
        "КОМАНДА-ЗАПУЩЕНА",
        session=(tmp_path / "fresh.json5").as_posix(),
        ROBOT_ID="RBXU100001",
        ZENOH_SESSION_TEMPLATE=SESSION_TEMPLATE.as_posix(),
    )
    assert res.returncode == 1
    assert "КОМАНДА-ЗАПУЩЕНА" not in res.stdout
    assert "конфиг сессии" in res.stderr and "ZENOH_LISTEN_IP" in res.stderr


@needs_bash
def test_default_session_config_path_is_the_service_one(tmp_path: Path) -> None:
    """Переменная не задана (health-agent): берётся путь, по которому конфиг пишет ros_with_namespace.sh."""
    text = TOOL_SCRIPT.read_text(encoding="utf-8")
    assert 'SESSION_CONFIG="${ZENOH_SESSION_CONFIG_URI:-/tmp/zenoh_session_config.json5}"' in text
    wrapper = (COMMON / "scripts" / "ros_with_namespace.sh").read_text(encoding="utf-8")
    assert 'GENERATED_CONFIG="${ZENOH_SESSION_CONFIG_OUT:-/tmp/zenoh_session_config.json5}"' in wrapper


@needs_bash
def test_command_exit_code_and_arguments_pass_through(tmp_path: Path) -> None:
    res = _run(tmp_path, "bash", "-c", 'printf "%s|" "$@"; exit 7', "имя", "первый аргумент", "--ключ", "-t")
    assert res.returncode == 7
    assert res.stdout == "первый аргумент|--ключ|-t|"


@needs_bash
@pytest.mark.parametrize(
    "arguments,reason",
    [
        ((), "нужна команда"),
        (("-t", "9"), "нужна команда"),
        (("-t",), "нужно число секунд"),
        (("-t", "9s", "echo"), "нужно целое число секунд"),
        (("-t", "", "echo"), "нужно целое число секунд"),
        (("--timeout", "9", "echo"), "неизвестный ключ"),
        (("-m",), "нужен режим"),
        (("-m", "router", "echo"), "нужен режим peer или client"),
        (("-m", "peer"), "нужна команда"),
    ],
)
def test_bad_usage_is_refused_before_the_command_runs(arguments: tuple[str, ...], reason: str, tmp_path: Path) -> None:
    res = _run(tmp_path, *arguments)
    assert res.returncode == 2
    assert reason in res.stderr
    assert res.stdout == ""


@needs_bash
def test_old_rmw_zenoh_is_reported_and_the_command_still_runs(tmp_path: Path) -> None:
    """rmw_zenoh без переменной запустил бы команду в режиме peer молча. Скрипт говорит об этом в stderr."""
    library = tmp_path / "librmw_zenoh_cpp.so"
    library.write_bytes(b"\x7fELF ZENOH_SESSION_CONFIG_URI ZENOH_ROUTER_CONFIG_URI")
    res = _run(tmp_path, "echo", "ok", ROS_TOOL_RMW_LIBRARY=library.as_posix())
    assert res.returncode == 0
    assert res.stdout == "ok\n"
    assert "не читает ZENOH_CONFIG_OVERRIDE" in res.stderr

    library.write_bytes(b"\x7fELF ZENOH_SESSION_CONFIG_URI ZENOH_CONFIG_OVERRIDE")
    res = _run(tmp_path, "echo", "ok", ROS_TOOL_RMW_LIBRARY=library.as_posix())
    assert res.returncode == 0
    assert res.stderr == ""


def _ros_image(tmp_path: Path, distro: str) -> tuple[dict[str, str], Path]:
    """Подставные setup.bash образа: как настоящие, дописывают свой префикс в AMENT_PREFIX_PATH. След — в журнале."""
    root = tmp_path / "образ"
    journal = tmp_path / "подключено.log"
    files = ((f"opt/ros/{distro}/setup.bash", f"/opt/ros/{distro}"), ("ws/install/setup.bash", "/ws/install"))
    for relative, prefix in files:
        setup = root / relative
        setup.parent.mkdir(parents=True)
        setup.write_text(
            f'echo "{prefix}" >> "{journal.as_posix()}"\n'
            f'export AMENT_PREFIX_PATH="{prefix}${{AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}}"\n',
            encoding="utf-8",
        )
    return {"ROS_TOOL_SETUP_ROOT": root.as_posix()}, journal


def _cli_wrapper_in_path(tmp_path: Path) -> str:
    """PATH образа Lyrical: обёртка ros2 в нём есть всегда (#6392), а без окружения ROS она не находит ros2cli."""
    directory = tmp_path / "robbox-venv" / "bin"
    directory.mkdir(parents=True)
    wrapper = directory / "ros2"
    wrapper.write_text(
        "#!/bin/bash\n"
        'case ":${AMENT_PREFIX_PATH:-}:" in\n'
        '    *:/opt/ros/*) echo "ros2 $*"; exit 0 ;;\n'
        "esac\n"
        "echo \"ModuleNotFoundError: No module named 'ros2cli'\" >&2\n"
        "exit 1\n",
        encoding="utf-8",
    )
    wrapper.chmod(0o755)
    return f"{directory.as_posix()}{os.pathsep}{os.environ.get('PATH', '')}"


@needs_bash
@linux_only
def test_ros_environment_is_sourced_when_the_cli_wrapper_is_already_in_path(tmp_path: Path) -> None:
    """Образ Lyrical, `docker exec <контейнер> /ros_scripts/ros_tool.sh ros2 topic list`: окружение подключает скрипт.

    Признаком «окружение есть» раньше служил `ros2` в PATH. В образах на базах с #6392 он там всегда, окружение
    не подключалось, и проба деплоя получала `ModuleNotFoundError: No module named 'ros2cli'` (19.12.2026).
    """
    image, journal = _ros_image(tmp_path, "lyrical")
    res = _run(tmp_path, "ros2", "topic", "list", "--no-daemon", PATH=_cli_wrapper_in_path(tmp_path), **image)
    assert res.returncode == 0, res.stderr
    assert res.stdout == "ros2 topic list --no-daemon\n"
    assert res.stderr == ""
    assert journal.read_text(encoding="utf-8").split() == ["/opt/ros/lyrical", "/ws/install"]


@needs_bash
@pytest.mark.parametrize("distro,variables", [("lyrical", {}), ("humble", {"ROS_DISTRO": "humble"})])
def test_ros_environment_is_sourced_for_the_distro_of_the_image(distro: str, variables: dict, tmp_path: Path) -> None:
    """Дистрибутив — из ROS_DISTRO образа; переменной нет — lyrical. Рабочее пространство подключается вторым."""
    image, journal = _ros_image(tmp_path, distro)
    res = _run(tmp_path, *_print_variable("AMENT_PREFIX_PATH"), **image, **variables)
    assert res.returncode == 0, res.stderr
    assert res.stdout == f"/ws/install:/opt/ros/{distro}"
    assert journal.read_text(encoding="utf-8").split() == [f"/opt/ros/{distro}", "/ws/install"]


@needs_bash
def test_ros_environment_of_the_caller_is_left_as_is(tmp_path: Path) -> None:
    """Вызывающий уже подключил окружение (скрипт службы, `bash -c 'source …; ros_tool.sh …'`): второй раз не надо."""
    image, journal = _ros_image(tmp_path, "lyrical")
    sourced = "/ws/install:/opt/ros/lyrical"
    res = _run(tmp_path, *_print_variable("AMENT_PREFIX_PATH"), AMENT_PREFIX_PATH=sourced, **image)
    assert res.returncode == 0, res.stderr
    assert res.stdout == sourced
    assert not journal.exists()


@needs_bash
def test_image_without_ros_setup_files_still_runs_the_command(tmp_path: Path) -> None:
    res = _run(tmp_path, *_print_variable("AMENT_PREFIX_PATH"))
    assert res.returncode == 0, res.stderr
    assert res.stdout == ""
    assert res.stderr == ""


MIB = 1024 * 1024
# Робот, 14.12.2026, чтение изнутри контейнеров Sound Pi в 11:05Z (#5743): memory.max, memory.current, file, shmem.
SENSOR_BRIDGE_CGROUP = (134217728, 63901696, 20480, 0)
TELEGRAM_BOT_CGROUP = (536870912, 118693888, 7462912, 0)


def _cgroup(tmp_path: Path, limit: int | str, current: int, file: int = 0, shmem: int = 0) -> dict[str, str]:
    """Каталог с файлами cgroup v2, как их видит процесс в контейнере; возвращает переменную для скрипта."""
    root = tmp_path / "cgroup"
    root.mkdir(exist_ok=True)
    (root / "memory.max").write_text(f"{limit}\n", encoding="utf-8")
    (root / "memory.current").write_text(f"{current}\n", encoding="utf-8")
    stat = f"anon {current - file}\nfile {file}\nkernel 0\nshmem {shmem}\n"
    (root / "memory.stat").write_text(stat, encoding="utf-8")
    return {"ROS_TOOL_CGROUP_ROOT": root.as_posix()}


def _marker_command(tmp_path: Path) -> tuple[Path, tuple[str, ...]]:
    """Команда, запуск которой оставляет след: файл и строку в stdout."""
    marker = tmp_path / "команда-запущена"
    return marker, ("bash", "-c", f'touch "{marker.as_posix()}"; echo КОМАНДА-ЗАПУЩЕНА')


@needs_bash
def test_command_is_refused_in_a_container_without_memory_headroom(tmp_path: Path) -> None:
    """Робот, 14.12.2026: команда в `sensor-bridge` (лимит 128 МиБ) — 7 OOM-kill, мост платы датчиков убит трижды."""
    marker, command = _marker_command(tmp_path)
    res = _run(tmp_path, *command, **_cgroup(tmp_path, *SENSOR_BRIDGE_CGROUP))
    assert res.returncode == 3
    assert res.stdout == "", "stdout — только вывод команды, а команда не запускалась"
    assert not marker.exists(), "команда запущена, хотя до лимита памяти 68 МиБ"
    first = res.stderr.splitlines()[0]
    assert first == (
        "ros_tool.sh: команда не запущена: до лимита памяти контейнера 68 МиБ (лимит 128, занято 60), "
        "нужно не меньше 96."
    )
    assert "#5743" in res.stderr and "docker stats --no-stream" in res.stderr and "ROS_TOOL_MIN_FREE_MB" in res.stderr


@needs_bash
def test_command_runs_in_a_container_with_memory_headroom(tmp_path: Path) -> None:
    marker, command = _marker_command(tmp_path)
    res = _run(tmp_path, *command, **_cgroup(tmp_path, *TELEGRAM_BOT_CGROUP))
    assert res.returncode == 0, res.stderr
    assert res.stdout == "КОМАНДА-ЗАПУЩЕНА\n"
    assert res.stderr == ""
    assert marker.exists()


@needs_bash
@pytest.mark.parametrize(
    ("used_mib", "code"),
    [
        (32, 0),  # запас ровно 96 МиБ — порог включён
        (33, 3),  # запас 95 МиБ
    ],
)
def test_headroom_threshold_is_96_mib_inclusive(used_mib: int, code: int, tmp_path: Path) -> None:
    """Порог: процесс `ros2` 37–39 МиБ, демон ros2 около 40 МиБ, таймер ключа -t — ещё несколько."""
    res = _run(tmp_path, "true", **_cgroup(tmp_path, 128 * MIB, used_mib * MIB))
    assert res.returncode == code, res.stderr


@needs_bash
def test_page_cache_of_files_is_not_counted_as_used_memory(tmp_path: Path) -> None:
    """Кэш файлов ядро отдаёт само: контейнер, который читал большие файлы, держит memory.current у лимита."""
    res = _run(tmp_path, "true", **_cgroup(tmp_path, 128 * MIB, 120 * MIB, file=100 * MIB))
    assert res.returncode == 0, res.stderr


@needs_bash
def test_tmpfs_pages_are_counted_as_used_memory(tmp_path: Path) -> None:
    """shmem входит в file, но без swap не освобождается: занято 120 − (100 − 60) = 80 МиБ, запас 48."""
    res = _run(tmp_path, "true", **_cgroup(tmp_path, 128 * MIB, 120 * MIB, file=100 * MIB, shmem=60 * MIB))
    assert res.returncode == 3
    assert "до лимита памяти контейнера 48 МиБ (лимит 128, занято 80)" in res.stderr


@needs_bash
def test_container_without_a_memory_limit_is_not_checked(tmp_path: Path) -> None:
    """Main Pi: лимитов нет, в memory.max стоит слово max."""
    res = _run(tmp_path, "echo", "ВЫВОД", **_cgroup(tmp_path, "max", 900 * MIB))
    assert res.returncode == 0, res.stderr
    assert res.stdout == "ВЫВОД\n" and res.stderr == ""


@needs_bash
@pytest.mark.parametrize("missing", ["memory.max", "memory.current"])
def test_unreadable_cgroup_is_not_checked(missing: str, tmp_path: Path) -> None:
    """cgroup v1 или машина без контейнера: проверять нечем, команда идёт как прежде."""
    env = _cgroup(tmp_path, *SENSOR_BRIDGE_CGROUP)
    (tmp_path / "cgroup" / missing).unlink()
    res = _run(tmp_path, "echo", "ВЫВОД", **env)
    assert res.returncode == 0, res.stderr
    assert res.stdout == "ВЫВОД\n" and res.stderr == ""


@needs_bash
def test_missing_memory_stat_counts_all_current_memory_as_used(tmp_path: Path) -> None:
    env = _cgroup(tmp_path, 128 * MIB, 120 * MIB, file=100 * MIB)
    (tmp_path / "cgroup" / "memory.stat").unlink()
    res = _run(tmp_path, "true", **env)
    assert res.returncode == 3
    assert "до лимита памяти контейнера 8 МиБ (лимит 128, занято 120)" in res.stderr


@needs_bash
def test_headroom_threshold_is_set_by_the_caller(tmp_path: Path) -> None:
    env = _cgroup(tmp_path, *SENSOR_BRIDGE_CGROUP)
    assert _run(tmp_path, "true", ROS_TOOL_MIN_FREE_MB="0", **env).returncode == 0, "0 отключает проверку"
    assert _run(tmp_path, "true", ROS_TOOL_MIN_FREE_MB="68", **env).returncode == 0
    res = _run(tmp_path, "true", ROS_TOOL_MIN_FREE_MB="69", **env)
    assert res.returncode == 3
    assert "нужно не меньше 69." in res.stderr


@needs_bash
@pytest.mark.parametrize("value", ["много", "96M", "-1", "9.5"])
def test_bad_headroom_threshold_is_a_usage_error(value: str, tmp_path: Path) -> None:
    marker, command = _marker_command(tmp_path)
    res = _run(tmp_path, *command, ROS_TOOL_MIN_FREE_MB=value, **_cgroup(tmp_path, *TELEGRAM_BOT_CGROUP))
    assert res.returncode == 2
    assert f"ROS_TOOL_MIN_FREE_MB='{value}'" in res.stderr
    assert not marker.exists()


@needs_bash
def test_empty_headroom_threshold_means_the_default_one(tmp_path: Path) -> None:
    """Пустая переменная читается как незаданная: порог 96 МиБ остаётся, проверка не отключается."""
    res = _run(tmp_path, "true", ROS_TOOL_MIN_FREE_MB="", **_cgroup(tmp_path, *SENSOR_BRIDGE_CGROUP))
    assert res.returncode == 3
    assert "нужно не меньше 96." in res.stderr


@needs_bash
def test_headroom_is_checked_before_the_session_config_is_rendered(tmp_path: Path) -> None:
    """Команда, которой нет места, не тратит память контейнера и на подготовку: файл конфига не создаётся."""
    config = tmp_path / "fresh.json5"
    res = _run(
        tmp_path,
        "true",
        session=config.as_posix(),
        ROBOT_ID="RBXU100001",
        ZENOH_LISTEN_IP="10.1.1.10",
        ZENOH_SESSION_TEMPLATE=SESSION_TEMPLATE.as_posix(),
        **_cgroup(tmp_path, *SENSOR_BRIDGE_CGROUP),
    )
    assert res.returncode == 3
    assert not config.exists()


_WAITER = """
import signal, sys, time
signal.signal(signal.SIGTERM, signal.SIG_IGN)
def on_int(*_):
    print("ПОЛУЧЕН-SIGINT", flush=True)
    sys.exit(0)
signal.signal(signal.SIGINT, {handler})
print("ГОТОВ", flush=True)
time.sleep(60)
"""


def _waiter(handler: str) -> tuple[str, ...]:
    return (sys.executable, "-c", _WAITER.format(handler=handler))


@needs_bash
@linux_only
def test_time_limit_stops_the_command_with_sigint(tmp_path: Path) -> None:
    """Узел CLI от SIGTERM не завершается (стенд ПК, 11.12.2026); от SIGINT выходит сам и закрывает сессию."""
    started = time.monotonic()
    res = _run(tmp_path, "-t", "1", *_waiter("on_int"))
    elapsed = time.monotonic() - started
    assert res.returncode == 124, res.stdout + res.stderr
    assert "ПОЛУЧЕН-SIGINT" in res.stdout
    assert elapsed < 4.0, f"команда вышла по SIGINT сама, ждать SIGKILL было не нужно: {elapsed:.1f} с"


@needs_bash
@linux_only
def test_command_deaf_to_sigint_is_killed_five_seconds_later(tmp_path: Path) -> None:
    started = time.monotonic()
    res = _run(tmp_path, "-t", "1", *_waiter("signal.SIG_IGN"))
    elapsed = time.monotonic() - started
    assert res.returncode == 137, res.stdout + res.stderr
    assert 5.5 < elapsed < 9.0, f"SIGKILL ждали через 5 с после SIGINT: {elapsed:.1f} с"


@needs_bash
@linux_only
def test_time_limit_reaches_the_node_behind_a_wrapper(tmp_path: Path) -> None:
    """`ros2 run` — обёртка, узел — её потомок, и сигнал она не передаёт. SIGINT получает вся группа команды."""
    wrapper = f"{sys.executable} -c '{_WAITER.format(handler='on_int')}' & wait"
    started = time.monotonic()
    res = _run(tmp_path, "-t", "1", "bash", "-c", wrapper)
    elapsed = time.monotonic() - started
    assert res.returncode == 124, res.stdout + res.stderr
    assert "ПОЛУЧЕН-SIGINT" in res.stdout, "потомок обёртки сигнала не получил и остался бы жить"
    assert elapsed < 4.0, f"{elapsed:.1f} с"


@needs_bash
@linux_only
def test_command_that_ends_in_time_keeps_its_exit_code(tmp_path: Path) -> None:
    assert _run(tmp_path, "-t", "5", "bash", "-c", "echo готово; exit 7").returncode == 7
    res = _run(tmp_path, "-t", "5", "bash", "-c", "kill -TERM $$")
    assert res.returncode == 143, "смерть команды от сигнала видна как 128 + номер сигнала"


@needs_bash
@linux_only
def test_time_limit_reports_a_missing_command(tmp_path: Path) -> None:
    res = _run(tmp_path, "-t", "5", "нет-такой-команды-ros")
    assert res.returncode == 127
    assert "нет-такой-команды-ros" in res.stderr


@needs_bash
@linux_only
def test_sigterm_to_the_tool_stops_the_command_with_sigint(tmp_path: Path) -> None:
    """`docker stop` или внешний `timeout` шлют SIGTERM скрипту. Команда получает SIGINT и выходит сама."""
    config = tmp_path / "session.json5"
    config.write_text("СЛУЖЕБНЫЙ КОНФИГ\n", encoding="utf-8")
    env = {
        "PATH": os.environ.get("PATH", ""),
        "ZENOH_SESSION_CONFIG_URI": config.as_posix(),
        "ROS_TOOL_RMW_LIBRARY": (tmp_path / "нет.so").as_posix(),
    }
    process = subprocess.Popen(
        [BASH, TOOL_SCRIPT.as_posix(), "-t", "30", *_waiter("on_int")],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        encoding="utf-8",
    )
    try:
        assert process.stdout.readline().strip() == "ГОТОВ"
        process.send_signal(signal.SIGTERM)
        stdout, stderr = process.communicate(timeout=10)
    finally:
        process.kill()
    assert process.returncode == 143, stdout + stderr
    assert "ПОЛУЧЕН-SIGINT" in stdout


@needs_bash
@linux_only
def test_time_limit_works_when_the_tool_starts_with_sigint_ignored(tmp_path: Path) -> None:
    """Скрипт в фоне (`ros_tool.sh -t 5 ... &`) наследует SIGINT как «игнорировать». Команде это не передаётся."""
    config = tmp_path / "session.json5"
    config.write_text("СЛУЖЕБНЫЙ КОНФИГ\n", encoding="utf-8")
    env = {
        "PATH": os.environ.get("PATH", ""),
        "ZENOH_SESSION_CONFIG_URI": config.as_posix(),
        "ROS_TOOL_RMW_LIBRARY": (tmp_path / "нет.so").as_posix(),
    }
    started = time.monotonic()
    res = subprocess.run(
        [BASH, TOOL_SCRIPT.as_posix(), "-t", "1", "sleep", "30"],
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        check=False,
        preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_IGN),
    )
    elapsed = time.monotonic() - started
    assert res.returncode == 124, f"команда на SIGINT не ответила: код {res.returncode} за {elapsed:.1f} с"
    assert elapsed < 4.0, f"{elapsed:.1f} с"


def test_time_limit_does_not_depend_on_coreutils_timeout() -> None:
    """`timeout -s INT -k 5` из uutils coreutils 0.10 (Ubuntu 26.04) убивает команду сразу, без SIGINT."""
    code = [line for line in TOOL_SCRIPT.read_text(encoding="utf-8").splitlines() if not line.lstrip().startswith("#")]
    assert not any(re.search(r"\btimeout\b", line) for line in code), "время считает сам скрипт"


def test_script_is_executable_in_git() -> None:
    """Скрипт зовут без интерпретатора: `docker exec <контейнер> /ros_scripts/ros_tool.sh ...`."""
    out = subprocess.run(
        ["git", "ls-files", "-s", "docker/common/scripts/ros_tool.sh"],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    assert out.split()[0] == "100755", f"режим в git: {out!r} — `git update-index --chmod=+x`"


# --- Пробы деплоя ---------------------------------------------------------------------------------------------------


def _deploy_probe_lines() -> list[str]:
    lines = DEPLOY_WORKFLOW.read_text(encoding="utf-8").splitlines()
    return [line.strip() for line in lines if "docker exec" in line and re.search(r"\bros2 ", line)]


def test_deploy_probes_run_ros_commands_through_the_tool_script() -> None:
    probes = _deploy_probe_lines()
    assert len(probes) >= 3, f"пробы тем трёх плат не найдены: {probes}"
    for line in probes:
        assert re.search(
            r"docker exec [\w-]+ /ros_scripts/ros_tool\.sh ros2 ", line
        ), f"проба деплоя запускает узел ROS мимо ros_tool.sh и оставляет память в узлах платы (#5242): {line}"


def _containers_with_ros_scripts() -> set[str]:
    found = set()
    for role in ROLES:
        compose = yaml.safe_load((REPO_ROOT / "docker" / role / "docker-compose.yaml").read_text(encoding="utf-8"))
        for name, service in (compose.get("services") or {}).items():
            if "../common/scripts:/ros_scripts:ro" in (service.get("volumes") or []):
                found.add(service.get("container_name", name))
    return found


def test_deploy_probes_target_containers_that_mount_the_script() -> None:
    mounted = _containers_with_ros_scripts()
    for line in _deploy_probe_lines():
        container = re.search(r"docker exec ([\w-]+) ", line).group(1)
        assert container in mounted, f"в контейнере {container} нет /ros_scripts: проба упадёт с «No such file»"


# Команды ros2, которые без ключа --no-daemon ходят через демон ros2 и запускают его, если он не работает.
DAEMON_VERBS = re.compile(
    r"\bros2 (?:topic (?:list|info|type|find)|node (?:list|info)|service (?:list|type|find)|action (?:list|info)"
    r"|param (?:list|get|set|dump|describe|delete|load)|lifecycle (?:nodes|list|get|set))\b"
)


def test_deploy_probes_do_not_start_the_ros2_daemon() -> None:
    """Проба без --no-daemon оставляет в контейнере демон ros2 до пересоздания контейнера (#5516).

    Демон, переживший сбой, отвечает пустым списком тем: проба красится при живых узлах. Стенд ПК, 12.12.2026:
    после SIGTERM демон остался и отдал 0 тем, та же команда с --no-daemon — полный список.
    """
    probes = [line for line in _deploy_probe_lines() if DAEMON_VERBS.search(line)]
    assert len(probes) >= 3, f"пробы тем трёх плат не найдены: {probes}"
    for line in probes:
        assert "--no-daemon" in line, f"проба деплоя запускает демон ros2 в контейнере службы: {line}"


def _script_in_repo(role: str, word: str, mounts: dict[str, str]) -> Path | None:
    """Файл репозитория за словом команды `<каталог тома>/<файл>.sh`; None — слово не про скрипт из тома."""
    for container_dir, host_dir in mounts.items():
        if word.endswith(".sh") and word.startswith(container_dir + "/"):
            script = (REPO_ROOT / "docker" / role / host_dir / word.removeprefix(container_dir + "/")).resolve()
            return script if script.is_file() else None
    return None


#: Путь скрипта в тексте другого скрипта: `/scripts/spawn_controllers.sh`.
SCRIPT_WORD = re.compile(r"(?<![\w.])(/[\w./-]+\.sh)\b")
#: Команды ros2, которые ходят через демон и ключа --no-daemon не имеют (ros2controlcli: все глаголы `ros2 control`).
DAEMON_ONLY_VERBS = re.compile(r"\bros2 control \w+")


def _with_called_scripts(role: str, script: Path, mounts: dict[str, str], found: set[Path]) -> None:
    """Скрипт и скрипты из томов службы, которые он зовёт, на любую глубину."""
    if script in found:
        return
    found.add(script)
    for word in SCRIPT_WORD.findall(script.read_text(encoding="utf-8")):
        called = _script_in_repo(role, word, mounts)
        if called:
            _with_called_scripts(role, called, mounts, found)


def _service_start_scripts() -> list[Path]:
    """Скрипты, которыми compose трёх плат запускает службы, и скрипты, которые они зовут."""
    found: set[Path] = set()
    for role in ROLES:
        compose = yaml.safe_load((REPO_ROOT / "docker" / role / "docker-compose.yaml").read_text(encoding="utf-8"))
        for service in (compose.get("services") or {}).values():
            command = service.get("command") or []
            words = command.split() if isinstance(command, str) else [str(word) for word in command]
            volumes = [volume for volume in service.get("volumes") or [] if isinstance(volume, str) and ":" in volume]
            mounts = {volume.split(":")[1].rstrip("/"): volume.split(":")[0] for volume in volumes}
            for script in (_script_in_repo(role, word, mounts) for word in words):
                if script:
                    _with_called_scripts(role, script, mounts, found)
    return sorted(found)


def _code_lines(script: Path) -> list[tuple[str, str]]:
    """Строки кода скрипта без комментариев и без `echo`: (место, код)."""
    lines = []
    for number, line in enumerate(script.read_text(encoding="utf-8").splitlines(), start=1):
        code = line.split("#", 1)[0]
        if code.strip() and not code.lstrip().startswith("echo "):
            lines.append((f"{script.relative_to(REPO_ROOT).as_posix()}:{number}", code))
    return lines


def test_service_start_scripts_do_not_start_the_ros2_daemon() -> None:
    """Скрипт запуска службы читает граф ROS командой-инструментом без демона (#5516).

    `ros2 topic list` в start_nav2_direct.sh запускал демон ros2 в контейнере nav2 при каждом старте: процесс жил
    до пересоздания контейнера. Команда-инструмент идёт через ros_tool.sh: режим client, без своих /parameter_events.
    Скрипты, которые зовёт скрипт запуска, проверяются так же: демон в ros2-control запускал spawn_controllers.sh.
    """
    scripts = _service_start_scripts()
    names = [script.name for script in scripts]
    assert "start_nav2_direct.sh" in names and "spawn_controllers.sh" in names, names
    for script in scripts:
        for place, code in _code_lines(script):
            assert not DAEMON_ONLY_VERBS.search(code), (
                f"{place}: у `ros2 control` нет ключа --no-daemon, команда запускает демон ros2 в контейнере службы. "
                f"Читай сервис controller_manager: /ros_scripts/ros_tool.sh -t <с> ros2 service call: {code.strip()}"
            )
            if not DAEMON_VERBS.search(code):
                continue
            assert "--no-daemon" in code, f"{place}: команда запускает демон ros2 в контейнере службы: {code.strip()}"
            assert "/ros_scripts/ros_tool.sh" in code, f"{place}: команда ROS идёт мимо ros_tool.sh: {code.strip()}"


def test_controller_status_is_read_without_the_ros2_daemon() -> None:
    """spawn_controllers.sh читает состояние контроллеров сервисом controller_manager, срок ограничен, сбой не роняет.

    Робот, 12.12.2026: после `ros2 control list_controllers` в контейнере ros2-control оставался демон ros2, 66 МиБ.
    Стенд ПК, опыт Э12: `ros2 service call` через ros_tool.sh получает ответ и демон не запускает; без сервиса
    команда снята по сроку с кодом 124.
    """
    script = REPO_ROOT / "docker" / "main" / "scripts" / "ros2_control" / "spawn_controllers.sh"
    text = " ".join(code.strip().rstrip("\\").strip() for _place, code in _code_lines(script))
    status = re.search(
        r"/ros_scripts/ros_tool\.sh -t (\d+) ros2 service call /controller_manager/list_controllers "
        r"controller_manager_msgs/srv/ListControllers\s*\|\|",
        text,
    )
    assert status, f"состояние контроллеров читается не сервисом через ros_tool.sh или сбой роняет скрипт: {text}"
    assert 5 <= int(status.group(1)) <= 30, "срок чтения состояния: секунды, а не минуты"
    main_compose = yaml.safe_load((REPO_ROOT / "docker" / "main" / "docker-compose.yaml").read_text(encoding="utf-8"))
    volumes = main_compose["services"]["ros2-control"]["volumes"]
    assert any(str(volume).endswith(":/ros_scripts:ro") for volume in volumes), volumes
