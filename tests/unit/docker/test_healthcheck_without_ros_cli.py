"""Healthcheck служб не зовёт команду ``ros2`` (#5516, #2703 п.1).

Команда ``ros2 <node|topic|...>`` в healthcheck - это запуск интерпретатора Python на каждую пробу и запрос
к демону ros2cli. Демон один на плату (``127.0.0.1:11511``, сеть хоста). От запросов он не выходит по сроку
простоя, а когда он сломан (``Fault 1: !rclpy.ok()``), проба краснеет при живом узле. До этой правки так
работал ``perception`` на Main Pi: ``ros2 node list | grep -q perception_bridge`` раз в 15 секунд.

Скрипты ``healthcheck*.sh`` держит ``src/rob_box_perception/test/unit/test_healthcheck_shell_lint.py``;
здесь - команды, записанные прямо в compose и в строках ``HEALTHCHECK`` Dockerfile.

Вторая половина файла (#5561): проверка ``pgrep -f <слово>`` не должна находить собственную оболочку. Docker
запускает проверку как ``sh -c "pgrep -f twist_mux || exit 1"``; слово есть в командной строке этой оболочки,
и ``pgrep -f`` находит её. Робот, 12.12.2026: в восьми контейнерах такая проверка «находила» и процесс,
которого нет.

Docker не нужен.
"""

from __future__ import annotations

import os
import re
import runpy
import shutil
import subprocess
import sys
import types
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
COMPOSE_FILES = sorted(
    path
    for pattern in ("docker/**/*compose*.yaml", "docker/**/*compose*.yml", "scripts/**/*compose*.yaml")
    for path in REPO_ROOT.glob(pattern)
)

# Вызов CLI, а не слово в шаблоне pgrep: ``pgrep -f 'ros2 run rob_box_quest'`` команду не запускает.
ROS_CLI_CALL = re.compile(
    r"(?<![\w./-])ros2\s+(topic|node|service|action|param|lifecycle|daemon|interface|doctor|control|bag)\b"
)


class _ComposeLoader(yaml.SafeLoader):
    """Файлы-наложения несут теги ``!override`` и ``!reset``: для чтения healthcheck они не важны."""


def _construct_tagged(loader: yaml.SafeLoader, _suffix: str, node: yaml.Node):
    if isinstance(node, yaml.MappingNode):
        return loader.construct_mapping(node, deep=True)
    if isinstance(node, yaml.SequenceNode):
        return loader.construct_sequence(node, deep=True)
    return loader.construct_scalar(node)


_ComposeLoader.add_multi_constructor("!", _construct_tagged)


def _healthchecks(path: Path) -> dict[str, str]:
    """Служба -> команда healthcheck одной строкой."""
    data = yaml.load(path.read_text(encoding="utf-8"), Loader=_ComposeLoader) or {}
    commands = {}
    for name, service in (data.get("services") or {}).items():
        test = ((service or {}).get("healthcheck") or {}).get("test")
        if test:
            commands[name] = " ".join(test) if isinstance(test, list) else str(test)
    return commands


def test_compose_files_are_found() -> None:
    names = {path.relative_to(REPO_ROOT).as_posix() for path in COMPOSE_FILES}
    assert {
        "docker/main/docker-compose.yaml",
        "docker/vision/docker-compose.yaml",
        "docker/sound/docker-compose.yaml",
    } <= names


@pytest.mark.parametrize("path", COMPOSE_FILES, ids=lambda path: path.relative_to(REPO_ROOT).as_posix())
def test_healthcheck_does_not_call_ros_cli(path: Path) -> None:
    offenders = {name: command for name, command in _healthchecks(path).items() if ROS_CLI_CALL.search(command)}
    assert not offenders, f"healthcheck зовёт команду ros2: {offenders}"


def test_pattern_sees_a_cli_call_and_skips_pgrep_pattern() -> None:
    assert ROS_CLI_CALL.search("bash -c 'source /ws/install/setup.bash && ros2 node list | grep -q x'")
    assert ROS_CLI_CALL.search("ros2 topic echo /scan --once")
    assert not ROS_CLI_CALL.search("pgrep -f 'ros2 run rob_box_quest' >/dev/null || exit 1")


#: Узлы ``perception`` на Main Pi; ``ceiling_tags_layout`` — раскладка меток потолка активной карты (#6760),
#: ``map_layer`` — неподвижные предметы на ней (ADR-0169, #4369).
PERCEPTION_NODES = (
    "context_aggregator",
    "battery_state_publisher",
    "health_monitor",
    "ceiling_tags_layout",
    "map_layer",
)


def test_perception_checks_each_of_its_nodes_and_the_bridge_lives_on_sound_pi() -> None:
    """Проба ``perception`` на Main Pi называет все свои узлы; мост платы датчиков проверяет ``sensor-bridge``.

    Узлы одного образа: на Main Pi launch поднимает ``PERCEPTION_NODES`` (#3869: моста там больше нет), на Sound Pi
    сервис ``sensor-bridge`` запускает один мост. Робот, 13.12.2026 05:00Z: каждый шаблон находит в контейнере
    ``perception`` ровно один процесс.
    """
    main = _healthchecks(REPO_ROOT / "docker" / "main" / "docker-compose.yaml")
    sound = _healthchecks(REPO_ROOT / "docker" / "sound" / "docker-compose.yaml")
    wanted = " && ".join(f"pgrep -f '[l]ib/rob_box_perception/{node}'" for node in PERCEPTION_NODES)
    assert main["perception"] == f"CMD-SHELL {wanted} || exit 1"
    assert "perception_bridge" not in main["perception"]
    assert sound["sensor-bridge"] == "CMD-SHELL pgrep -f '[p]erception_bridge' || exit 1"


PERCEPTION_LAUNCH = REPO_ROOT / "src" / "rob_box_perception" / "launch" / "internal_dialogue_docker.launch.py"
RELOC_FLAG = "CEILING_RELOCALIZATION_ENABLED"


def _perception_nodes(monkeypatch: pytest.MonkeyPatch, flag: str | None) -> list[dict]:
    """Узлы, которые launch поднимает при таком ``CEILING_RELOCALIZATION_ENABLED``: аргументы ``Node(...)``, без ROS."""
    launch, launch_ros, actions = (types.ModuleType(name) for name in ("launch", "launch_ros", "launch_ros.actions"))
    launch.LaunchDescription = list
    actions.Node = dict
    launch_ros.actions = actions
    for module in (launch, launch_ros, actions):
        monkeypatch.setitem(sys.modules, module.__name__, module)
    if flag is None:
        monkeypatch.delenv(RELOC_FLAG, raising=False)
    else:
        monkeypatch.setenv(RELOC_FLAG, flag)
    scope = runpy.run_path(str(PERCEPTION_LAUNCH))
    return scope["generate_launch_description"]()


@pytest.mark.parametrize("flag", [None, "", "false", "0"])
def test_main_pi_launch_starts_its_nodes_and_not_the_bridge(monkeypatch: pytest.MonkeyPatch, flag: str | None) -> None:
    """Проверка здоровья и launch называют одни и те же узлы: узел, которого launch не поднимает, красил бы пробу."""
    nodes = _perception_nodes(monkeypatch, flag)
    assert sorted(node["executable"] for node in nodes) == sorted(PERCEPTION_NODES)


def test_ceiling_relocalization_starts_only_by_its_flag(monkeypatch: pytest.MonkeyPatch) -> None:
    """#5896: флаг добавляет один узел и включает его параметром (сам по себе узел выключен).

    В пробе контейнера узла нет - с выключенным флагом она бы краснела; упавший узел поднимает launch.
    """
    nodes = _perception_nodes(monkeypatch, "true")
    extra = [node for node in nodes if node["executable"] not in PERCEPTION_NODES]
    assert len(nodes) == len(PERCEPTION_NODES) + 1
    assert [node["executable"] for node in extra] == ["ceiling_relocalization"]
    assert extra[0]["parameters"] == [{"enabled": True}] and extra[0]["respawn"] is True


def test_ceiling_relocalization_is_off_until_the_robot_has_a_layout() -> None:
    """Флаг доходит до контейнера из ``.env`` и по умолчанию выключен: неверная раскладка уводит верную позу."""
    main = REPO_ROOT / "docker" / "main"
    compose = yaml.load((main / "docker-compose.yaml").read_text(encoding="utf-8"), Loader=_ComposeLoader)
    assert f"{RELOC_FLAG}=${{{RELOC_FLAG}:-false}}" in compose["services"]["perception"]["environment"]
    assert re.findall(rf"^{RELOC_FLAG}=(\S*)$", (main / ".env").read_text(encoding="utf-8"), flags=re.M) == ["false"]


# --- pgrep -f в CMD-SHELL (#5561) -----------------------------------------------------------------------------------

#: Шаблон поиска у ``pgrep`` с ключом -f: слово после ключей, в кавычках или без.
PGREP_F_PATTERN = re.compile(
    r"pgrep\s+(?:-[a-zA-Z]+\s+)*?-[a-zA-Z]*f[a-zA-Z]*\s+(?:-[a-zA-Z]+\s+)*(?:'([^']*)'|\"([^\"]*)\"|(\S+))"
)
#: Скобка с одним знаком: ``[t]wist_mux`` подходит процессу ``twist_mux`` и не подходит тексту ``[t]wist_mux``.
BRACKET = re.compile(r"\[[^\]]\]")
POSIX_WITH_PGREP = os.name == "posix" and shutil.which("pgrep") is not None and shutil.which("sh") is not None


def _pgrep_f_patterns(command: str) -> list[str]:
    return [single or double or bare for single, double, bare in PGREP_F_PATTERN.findall(command)]


def _is_process_only(shell: str) -> bool:
    """Проверка состоит только из вызовов pgrep, склеенных ``&&`` и ``||``, и ``exit N``."""
    parts = [part.strip() for part in re.split(r"&&|\|\|", shell)]
    known = all(re.fullmatch(r"pgrep\s[^;|&`$()]*|exit \d+", part) for part in parts)
    return known and any(part.startswith("pgrep") for part in parts)


def test_pgrep_pattern_reader_sees_quoted_bare_and_combined_keys() -> None:
    assert _pgrep_f_patterns("pgrep -f twist_mux || exit 1") == ["twist_mux"]
    assert _pgrep_f_patterns("pgrep -f 'caddy run' >/dev/null && pgrep -af \"ros2 run x\" || exit 1") == [
        "caddy run",
        "ros2 run x",
    ]
    assert _pgrep_f_patterns("pgrep -x icp_odometry >/dev/null && pgrep scsynth") == [], "без -f ищется имя процесса"
    assert _is_process_only("pgrep -f '[l]ib/twist_mux/twist_mux' || exit 1")
    assert _is_process_only("pgrep -x icp_odometry >/dev/null && pgrep -x rtabmap >/dev/null")
    assert not _is_process_only("pgrep -f '[d]river' && python3 /scripts/oak_frame_watchdog.py")
    assert not _is_process_only("curl -fsk https://127.0.0.1:8443/healthz")


@pytest.mark.parametrize("path", COMPOSE_FILES, ids=lambda path: path.relative_to(REPO_ROOT).as_posix())
def test_pgrep_f_in_a_healthcheck_cannot_match_its_own_shell(path: Path) -> None:
    """У каждого шаблона ``pgrep -f`` есть скобка: командная строка оболочки проверки ему не подходит."""
    offenders = {}
    for name, command in _healthchecks(path).items():
        plain = [pattern for pattern in _pgrep_f_patterns(command) if not BRACKET.search(pattern)]
        if plain:
            offenders[name] = plain
    assert not offenders, (
        f"pgrep -f со словом без скобки находит оболочку самой проверки, проверка не может отказать: {offenders}. "
        "Пиши шаблон со скобкой и с путём исполняемого файла узла: pgrep -f '[l]ib/<пакет>/<узел>'"
    )


@pytest.mark.skipif(not POSIX_WITH_PGREP, reason="нужны sh и pgrep")
@pytest.mark.parametrize("path", COMPOSE_FILES, ids=lambda path: path.relative_to(REPO_ROOT).as_posix())
def test_process_only_healthcheck_fails_where_the_process_does_not_run(path: Path) -> None:
    """Строка проверки, запущенная как в Docker (``sh -c``) там, где узла нет, возвращает не ноль."""
    for name, command in _healthchecks(path).items():
        shell = command.removeprefix("CMD-SHELL ")
        if shell == command or not _is_process_only(shell):
            continue
        done = subprocess.run(["sh", "-c", shell], capture_output=True, timeout=20, check=False)
        found = done.stdout.decode(errors="replace").split()
        assert done.returncode != 0, (
            f"{name}: проверка зелёная там, где узла нет: {shell}. pgrep нашёл PID {found}: это оболочка самой "
            "проверки либо посторонний процесс, в командной строке которого стоит текст шаблона"
        )


@pytest.mark.skipif(not POSIX_WITH_PGREP, reason="нужны sh и pgrep")
def test_shell_of_the_check_is_what_a_plain_word_finds() -> None:
    """Сам изъян, чтобы тест выше не оказался зелёным по другой причине: слово без скобки находит свою оболочку."""
    plain_check = "pgrep -f v2_no_such_process_marker_5561 || exit 1"
    bracket_check = "pgrep -f '[v]2_no_such_process_marker_5561' || exit 1"
    plain = subprocess.run(["sh", "-c", plain_check], capture_output=True, timeout=20, check=False)
    bracket = subprocess.run(["sh", "-c", bracket_check], capture_output=True, timeout=20, check=False)
    assert plain.returncode == 0, "sh -c с || держит оболочку живой, и pgrep -f находит её по слову"
    assert bracket.returncode == 1


def test_node_checks_name_the_node_executable() -> None:
    """Шаблон называет исполняемый файл узла: слово вроде ``twist_mux`` подходит ещё PID 1 и обёртке ``ros2 run``.

    Робот, 12.12.2026 13:25Z: каждый из этих шаблонов находит в своём контейнере ровно один процесс — узел.
    """
    main = _healthchecks(REPO_ROOT / "docker" / "main" / "docker-compose.yaml")
    sound = _healthchecks(REPO_ROOT / "docker" / "sound" / "docker-compose.yaml")
    # Lyrical (#6302): в twist-mux два узла — mux и twist_stamper (штамп времени для diff_drive_controller), оба нужны.
    assert main["twist-mux"] == (
        "CMD-SHELL pgrep -f '[l]ib/twist_mux/twist_mux' && pgrep -f '[l]ib/twist_stamper/twist_stamper' || exit 1"
    )
    expected = {
        "ros2-control": "[l]ib/controller_manager/ros2_control_node",
        "teleop": "[l]ib/rob_box_teleop/joystick_control_node",
        "proximity-guard": "[r]ob_box_teleop.proximity_guard_node",
        "followpath-watchdog": "[r]ob_box_teleop.followpath_watchdog_node",
    }
    for service, pattern in expected.items():
        assert main[service] == f"CMD-SHELL pgrep -f '{pattern}' || exit 1", service
    expected_sound = {
        "supervisor": "[l]ib/rob_box_supervisor/supervisor_node",
        "avatar-arbiter": "[l]ib/rob_box_supervisor/avatar_arbiter",
        "telegram-bot": "[l]ib/rob_box_telegram/telegram_node",
    }
    for service, pattern in expected_sound.items():
        assert sound[service] == f"CMD-SHELL pgrep -f '{pattern}' || exit 1", service


# --- HEALTHCHECK в Dockerfile (#5516) -------------------------------------------------------------------------------
#
# Три образа (twist-mux, ros2-control, voice-assistant) несли строку HEALTHCHECK с командой ros2. Compose
# перекрывал её своей проверкой, строка спала. Запусти кто-нибудь образ без compose - проба раз в 10-30 секунд
# поднимала бы интерпретатор Python и демон ros2cli. Проверка здоровья службы живёт в compose.

DOCKERFILES = sorted(path for path in (REPO_ROOT / "docker").rglob("Dockerfile*") if path.is_file())


def _dockerfile_healthchecks(text: str) -> list[str]:
    """Команды ``HEALTHCHECK`` из текста Dockerfile: продолжения строк склеены, комментарии пропущены."""
    commands, current = [], None
    for raw in text.splitlines():
        line = raw.strip()
        if current is None:
            if not re.match(r"HEALTHCHECK\b", line, flags=re.IGNORECASE):
                continue
            current = ""
        elif line.startswith("#"):
            continue
        current += " " + line.rstrip("\\").strip()
        if not line.endswith("\\"):
            commands.append(current.strip())
            current = None
    return commands


def test_dockerfile_healthcheck_reader_joins_lines_and_skips_comments() -> None:
    text = (
        "FROM ros:humble\n"
        "# HEALTHCHECK CMD ros2 node list\n"
        "HEALTHCHECK --interval=10s --retries=3 \\\n"
        "    # пояснение между строками\n"
        "    CMD ros2 node list | grep -q x || exit 1\n"
        "healthcheck none\n"
    )
    assert _dockerfile_healthchecks(text) == [
        "HEALTHCHECK --interval=10s --retries=3 CMD ros2 node list | grep -q x || exit 1",
        "healthcheck none",
    ]
    assert ROS_CLI_CALL.search(_dockerfile_healthchecks(text)[0])


def test_dockerfiles_are_found() -> None:
    names = {path.relative_to(REPO_ROOT).as_posix() for path in DOCKERFILES}
    assert {
        "docker/main/twist_mux/Dockerfile",
        "docker/main/ros2_control/Dockerfile",
        "docker/sound/voice_assistant/Dockerfile",
        "docker/main/nav2/Dockerfile",
    } <= names
    with_check = [path for path in DOCKERFILES if _dockerfile_healthchecks(path.read_text(encoding="utf-8"))]
    assert with_check, "читатель HEALTHCHECK не нашёл ни одной строки: nav2 и led-matrix их несут"


def test_dockerfile_healthcheck_does_not_call_ros_cli() -> None:
    offenders = {}
    for path in DOCKERFILES:
        calls = [cmd for cmd in _dockerfile_healthchecks(path.read_text(encoding="utf-8")) if ROS_CLI_CALL.search(cmd)]
        if calls:
            offenders[path.relative_to(REPO_ROOT).as_posix()] = calls
    assert not offenders, (
        f"HEALTHCHECK образа зовёт команду ros2: {offenders}. Проверка здоровья службы живёт в compose; "
        "в образе - процесс узла (pgrep со скобкой) либо ничего"
    )


def test_dockerfile_healthcheck_with_pgrep_f_cannot_match_its_own_shell() -> None:
    """Строка ``HEALTHCHECK CMD <команда>`` тоже идёт через ``sh -c``: шаблону ``pgrep -f`` нужна скобка."""
    offenders = {}
    for path in DOCKERFILES:
        for command in _dockerfile_healthchecks(path.read_text(encoding="utf-8")):
            plain = [pattern for pattern in _pgrep_f_patterns(command) if not BRACKET.search(pattern)]
            if plain:
                offenders[path.relative_to(REPO_ROOT).as_posix()] = plain
    assert not offenders, f"pgrep -f со словом без скобки находит оболочку самой проверки: {offenders}"


def test_images_of_three_services_carry_no_healthcheck() -> None:
    """Проверка этих служб - одна, в compose. У образа voice-assistant её нет ещё и ради supervisor (FROM него)."""
    for relative in (
        "docker/main/twist_mux/Dockerfile",
        "docker/main/ros2_control/Dockerfile",
        "docker/sound/voice_assistant/Dockerfile",
    ):
        assert _dockerfile_healthchecks((REPO_ROOT / relative).read_text(encoding="utf-8")) == [], relative
    main = _healthchecks(REPO_ROOT / "docker" / "main" / "docker-compose.yaml")
    sound = _healthchecks(REPO_ROOT / "docker" / "sound" / "docker-compose.yaml")
    assert {"twist-mux", "ros2-control"} <= set(main)
    assert {"voice-assistant", "supervisor", "avatar-arbiter"} <= set(sound)
