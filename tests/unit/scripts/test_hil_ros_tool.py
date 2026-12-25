"""Команды ROS стенда HIL идут через ``ros_tool.sh`` (#5242).

Узел пробы живёт секунды. Запущенный как служба, он публикует сообщение в ``/parameter_events``; у процессов робота
со слушателем TF оно остаётся в очереди: 64 КиБ на сообщение, до 1000 сообщений (ADR-0179 §4, опыт Э7). Сеанс стенда
запускает сотни таких узлов.

Что команда уходит на песочницу и на плату именно в этом виде, проверяет ``scripts/hil/tests/test_hil.sh`` фейковыми
ssh и docker. Здесь — текст скриптов: ни одна команда ROS в них не идёт мимо ``ros_tool.sh``, а срок команды
в контейнере считает его ключ ``-t``.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
HIL_DIR = ROOT / "scripts" / "hil"
HIL = HIL_DIR / "hil.sh"
CHECKS = HIL_DIR / "checks" / "run_checks.sh"
M1_REPEAT = HIL_DIR / "repeat" / "run_m1_repeat.sh"
SPEED_SCENE = HIL_DIR / "speed" / "run_scene.sh"
BUILDING = HIL_DIR / "building" / "run_building.sh"
# Скрипт -> сколько команд ROS сторож в нём обязан распознать (не меньше).
CONVERTED = {
    HIL: 8,
    CHECKS: 4,
    HIL_DIR / "lib" / "isolation.sh": 2,
    HIL_DIR / "goal_behind_wall" / "goal_behind_wall.sh": 0,
    HIL_DIR / "blind" / "run_blind_step.sh": 1,
    HIL_DIR / "ladder" / "run_nav_steps.sh": 1,
    HIL_DIR / "turns" / "run_turn.sh": 4,
    SPEED_SCENE: 6,
    HIL_DIR / "video" / "runvideo.sh": 3,
    HIL_DIR / "video" / "runcoverage.sh": 2,
    HIL_DIR / "building" / "building_remote.sh": 2,
    BUILDING: 0,
    M1_REPEAT: 9,
}
SCRIPTS = list(CONVERTED)

# Контейнер сима на песочнице: режим сессии прежний (peer), окружение образа подключает его /entrypoint.sh.
# В скриптах, которые идут на песочнице без ssh, приставка — массив bash.
SIM_TOOL_FORMS = (
    'SIM_TOOL="/ros_scripts/ros_tool.sh -m peer /entrypoint.sh"',
    "SIM_TOOL=(/ros_scripts/ros_tool.sh -m peer /entrypoint.sh)",
)
SIM_TOOL_USES = ("$SIM_TOOL", "${SIM_TOOL[@]}")
# Команда сима со сроком: ключ -t идёт до /entrypoint.sh, поэтому путь к нему стоит после приставки.
SIM_TOOL_TIMED = re.compile(r"\$SIM_TOOL_T \S+ /entrypoint\.sh")
ROS_COMMAND = re.compile(
    r"\bros2 (topic|node|service|param|lifecycle|action|control|run|bag)\b"
    r"|rob_box_sim\.(hil|map_recorder)\b"
    r"|python3 -u /\S+\.py"
)
# Строка, которая только печатает текст: в ней имя команды — слова для человека.
MESSAGE = re.compile(r"^\s*(printf|log|die|skip|echo)\b")
# Поиск и остановка процесса по имени: узла ROS такая строка не запускает.
PROCESS_LOOKUP = re.compile(r"\b(pkill|pgrep)\b")
# Через скрипт: прямо, приставкой сима или функцией run_m1_repeat.sh, которая сама зовёт ros_tool.sh.
THROUGH_TOOL = ("ros_tool.sh", *SIM_TOOL_USES, "ros2_in_nav2 ")
# Службы, а не команды: публикаторы маски скорости живут до пересоздания контейнера nav2 и работают в режиме peer.
SERVICES = ("ros2 run nav2_map_server map_server",)
# Граница команды в строке: следующий `docker exec` или `docker compose` — уже другая команда.
DOCKER_COMMAND = re.compile(r"(?=\bdocker (?:exec|compose)\b)")
# `timeout 15 ros2 …` и `timeout $СРОК ros2 …`. `timeout -s KILL 20 ros2 …` сюда не попадает: SIGKILL убивает.
SIGTERM_TIME_LIMIT = re.compile(r"\btimeout\s+\"?(\$\{?\w+\}?|\d+)\"?\s+ros2\b")


def _commands(path: Path) -> list[tuple[int, str]]:
    """Команды скрипта без комментариев; продолжение через обратную косую склеено с первой строкой."""
    commands: list[tuple[int, str]] = []
    joined, first = "", 0
    for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        if not joined:
            if line.lstrip().startswith("#"):
                continue
            first = number
        joined += line[:-1] if line.endswith("\\") else line
        if line.endswith("\\"):
            continue
        commands.append((first, joined))
        joined = ""
    return commands


def _ros_commands(path: Path) -> list[tuple[int, str]]:
    """Команды ROS скрипта. Строка с несколькими `docker exec` даёт по записи на каждый: приставка первого
    не оправдывает второй."""
    found: list[tuple[int, str]] = []
    for number, line in _commands(path):
        if MESSAGE.match(line):
            continue
        for part in DOCKER_COMMAND.split(line):
            if ROS_COMMAND.search(part) and not PROCESS_LOOKUP.search(part):
                found.append((number, part))
    return found


def _name(path: Path) -> str:
    return path.relative_to(HIL_DIR).as_posix()


@pytest.mark.parametrize("path", SCRIPTS, ids=_name)
def test_sim_container_commands_share_one_prefix(path: Path) -> None:
    text = path.read_text(encoding="utf-8")
    defined = sum(text.count(form) for form in SIM_TOOL_FORMS)
    in_sim = [(number, line) for number, line in _commands(path) if "/entrypoint.sh" in line]
    if not in_sim:
        assert defined == 0, f"{_name(path)}: приставка команд сима определена, а команд в контейнере сима нет"
        return
    assert defined == 1, f"{_name(path)}: приставка команд сима определяется один раз и именно так: {SIM_TOOL_FORMS}"
    bare = []
    for number, line in in_sim:
        rest = SIM_TOOL_TIMED.sub("", line)
        for form in SIM_TOOL_FORMS:
            rest = rest.replace(form, "")
        # `gz topic` — транспорт Gazebo, узла ROS нет.
        if "/entrypoint.sh" in rest and "gz topic" not in rest:
            bare.append((number, line.strip()[:120]))
    assert (
        bare == []
    ), f"{_name(path)}: команда в контейнере сима пишет /entrypoint.sh сама, мимо приставки SIM_TOOL: {bare}"


@pytest.mark.parametrize("path", SCRIPTS, ids=_name)
def test_every_ros_command_goes_through_the_tool_script(path: Path) -> None:
    missed = [
        (number, line.strip()[:140])
        for number, line in _ros_commands(path)
        if not any(marker in line for marker in THROUGH_TOOL) and not any(service in line for service in SERVICES)
    ]
    assert missed == [], (
        f"{_name(path)}: команда ROS запускается как служба и оставляет память в узлах робота (#5242). "
        f"В контейнере сима — через приставку SIM_TOOL, в контейнере платы — через /ros_scripts/ros_tool.sh: {missed}"
    )


@pytest.mark.parametrize("path", SCRIPTS, ids=_name)
def test_guard_sees_the_commands_it_guards(path: Path) -> None:
    """Сторож выше не должен молча пройти по файлу, в котором команд ROS уже не распознаёт."""
    found = len(_ros_commands(path))
    assert (
        found >= CONVERTED[path]
    ), f"{_name(path)}: распознано команд ROS {found}, ожидалось не меньше {CONVERTED[path]}"


@pytest.mark.parametrize("path", SCRIPTS, ids=_name)
def test_service_wrapper_does_not_start_stand_commands(path: Path) -> None:
    """Обёртка службы — для узла, который живёт часами: режим peer и свои сообщения в /parameter_events."""
    wrapped = [(number, line.strip()[:120]) for number, line in _commands(path) if "ros_with_namespace.sh" in line]
    assert wrapped == [], f"{_name(path)}: команда стенда запущена обёрткой службы: {wrapped}"


@pytest.mark.parametrize("path", SCRIPTS, ids=_name)
def test_time_limit_in_a_container_is_the_tool_key_not_timeout(path: Path) -> None:
    """`timeout N ros2 …` срока не даёт (стенд ПК, опыт Э8, rmw_zenoh 0.1.11).

    Команда ros2 на Python от SIGTERM не выходит: `timeout` ждёт её без срока, `docker exec` не возвращается, CLI
    остаётся в контейнере. Демон ros2, запущенный такой командой, получает SIGTERM вместе с её группой процессов и
    дальше отвечает `Fault 1: !rclpy.ok()` каждой команде платы. Ключ -t шлёт SIGINT: код 124, процессов не остаётся.
    """
    limited = [(number, line.strip()[:140]) for number, line in _commands(path) if SIGTERM_TIME_LIMIT.search(line)]
    assert limited == [], f"{_name(path)}: срок команды ROS в контейнере — ключ -t скрипта ros_tool.sh: {limited}"


def test_board_side_capture_is_stopped_by_the_tool_time_limit() -> None:
    text = CHECKS.read_text(encoding="utf-8")
    body = text[text.index("expr_capture() {") : text.index("zone_run() {")]
    assert "proximity-guard /ros_scripts/ros_tool.sh -t $2 bash -c" in body
    assert "exec ros2 topic echo /voice/expression/request" in body


def test_link_probe_starts_a_fresh_container_through_the_tool_script() -> None:
    text = HIL.read_text(encoding="utf-8")
    assert "run --rm --no-deps -T gazebo /ros_scripts/ros_tool.sh -m peer python3 -m rob_box_sim.hil count" in text


def test_preflight_refuses_checkouts_without_the_tool_script_before_the_robot_is_touched() -> None:
    text = HIL.read_text(encoding="utf-8")
    preflight = text[text.index("\npreflight() {") : text.index("\ncheck_sandbox_link() {")]
    sandbox = preflight.index('test -x $(q "$HIL_SANDBOX_REPO/docker/common/scripts/ros_tool.sh")')
    boards = preflight.index('test -x $(q "${board_dir#*:}/../common/scripts/ros_tool.sh")')
    assert sandbox < boards < preflight.index("check_sandbox_link")
    assert '"$HIL_MAIN_HOST:$HIL_MAIN_DIR" "$HIL_SOUND_HOST:$HIL_SOUND_DIR"' in preflight
    on = text[text.index("\ncmd_on() {") :]
    assert on.index("preflight") < on.index("lock-take"), "отказ — до замка, робот не тронут"


def test_m1_repeat_commands_carry_their_time_limit_to_the_tool_script() -> None:
    text = M1_REPEAT.read_text(encoding="utf-8")
    # Команды CLI в контейнере nav2: срок — тот же, что у внешнего timeout на ssh.
    assert "/ros_scripts/ros_tool.sh -t $ROS2_CLI_TIMEOUT bash -c 'source /opt/ros/$HIL_ROS_DISTRO/setup.bash; $inner'" in text
    assert 'timeout "$ROS2_CLI_TIMEOUT" ssh' in text, "внешний срок отпускает скрипт, если не отвечает ssh"
    assert (
        "/ros_scripts/ros_tool.sh -t 15 bash -c 'source /opt/ros/$HIL_ROS_DISTRO/setup.bash; ros2 run tf2_ros tf2_echo" in text
    )
    assert "ros_tool.sh -t 20 bash -c 'source /opt/ros/$HIL_ROS_DISTRO/setup.bash; ros2 topic info /cmd_vel_yaw" in text
    assert "ros_tool.sh -t 20 bash -c 'source /opt/ros/$HIL_ROS_DISTRO/setup.bash; ros2 node list --no-daemon'" in text
    # Команда со сроком в контейнере сима: ключ -t идёт до /entrypoint.sh.
    assert 'SIM_TOOL_T="/ros_scripts/ros_tool.sh -m peer -t"' in text
    assert "$SIM_TOOL_T 15 /entrypoint.sh ros2 topic echo /sim/ground_truth/odom --once" in text


def test_speed_mask_probe_is_stopped_by_the_tool_time_limit() -> None:
    text = SPEED_SCENE.read_text(encoding="utf-8")
    assert "docker exec nav2 /ros_scripts/ros_tool.sh -t 15 bash -lc" in text
    assert "ros2 topic echo --once /speed_filter_mask >/dev/null 2>&1 && echo OK" in text


def test_building_tool_call_on_sound_goes_through_the_tool_script() -> None:
    text = BUILDING.read_text(encoding="utf-8")
    assert "docker exec -i voice-assistant /ros_scripts/ros_tool.sh bash -lc" in text
    assert "docker exec -i voice-assistant bash -lc" not in text
