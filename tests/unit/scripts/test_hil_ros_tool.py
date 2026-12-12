"""Команды ROS стенда HIL идут через ``ros_tool.sh`` (#5242).

Узел пробы живёт секунды. Запущенный как служба, он публикует сообщение в ``/parameter_events``; у процессов робота
со слушателем TF оно остаётся в очереди: 64 КиБ на сообщение, до 1000 сообщений (ADR-0179 §4, опыт Э7). Сеанс стенда
запускает сотни таких узлов.

Что команда уходит на песочницу и на плату именно в этом виде, проверяет ``scripts/hil/tests/test_hil.sh`` фейковыми
ssh и docker. Здесь — текст скриптов: ни одна команда ROS в них не идёт мимо ``ros_tool.sh``.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
HIL = ROOT / "scripts" / "hil" / "hil.sh"
CHECKS = ROOT / "scripts" / "hil" / "checks" / "run_checks.sh"
CONVERTED = [HIL, CHECKS]

# Контейнер сима на песочнице: режим сессии прежний (peer), окружение образа подключает его /entrypoint.sh.
SIM_TOOL = 'SIM_TOOL="/ros_scripts/ros_tool.sh -m peer /entrypoint.sh"'
ROS_COMMAND = re.compile(
    r"\bros2 (topic|node|service|param|lifecycle|action|control|run|bag)\b|rob_box_sim\.hil\b|python3 -u /hil_probe\.py"
)
# Строка, которая только печатает текст: в ней имя команды — слова для человека.
MESSAGE = re.compile(r"^\s*(printf|log|die|skip|echo)\b")


def _commands(path: Path) -> list[tuple[int, str]]:
    lines = path.read_text(encoding="utf-8").splitlines()
    return [(number, line) for number, line in enumerate(lines, start=1) if not line.lstrip().startswith("#")]


@pytest.mark.parametrize("path", CONVERTED, ids=lambda path: path.name)
def test_sim_container_commands_share_one_prefix(path: Path) -> None:
    text = path.read_text(encoding="utf-8")
    assert text.count(SIM_TOOL) == 1, f"{path.name}: приставка команд сима определяется один раз и именно так"
    bare = [
        (number, line.strip()[:120])
        for number, line in _commands(path)
        if "/entrypoint.sh" in line and SIM_TOOL not in line
    ]
    assert bare == [], f"{path.name}: команда в контейнере сима мимо $SIM_TOOL: {bare}"


@pytest.mark.parametrize("path", CONVERTED, ids=lambda path: path.name)
def test_every_ros_command_goes_through_the_tool_script(path: Path) -> None:
    missed = [
        (number, line.strip()[:140])
        for number, line in _commands(path)
        if ROS_COMMAND.search(line)
        and not MESSAGE.match(line)
        and "ros_tool.sh" not in line
        and "$SIM_TOOL" not in line
    ]
    assert missed == [], (
        f"{path.name}: команда ROS запускается как служба и оставляет память в узлах робота (#5242). "
        f"В контейнере сима — через $SIM_TOOL, в контейнере платы — через /ros_scripts/ros_tool.sh: {missed}"
    )


def test_guard_sees_the_commands_it_guards() -> None:
    """Сторож выше не должен молча пройти по файлу, в котором команд ROS уже не распознаёт."""
    for path, at_least in ((HIL, 6), (CHECKS, 4)):
        found = [line for _number, line in _commands(path) if ROS_COMMAND.search(line) and not MESSAGE.match(line)]
        assert (
            len(found) >= at_least
        ), f"{path.name}: распознано команд ROS {len(found)}, ожидалось не меньше {at_least}"


def test_board_side_capture_is_stopped_by_the_tool_time_limit() -> None:
    """`timeout N ros2 topic echo` шлёт SIGTERM: узел CLI остаётся в контейнере платы. Ключ -t шлёт SIGINT."""
    text = CHECKS.read_text(encoding="utf-8")
    body = text[text.index("expr_capture() {") : text.index("zone_run() {")]
    assert "proximity-guard /ros_scripts/ros_tool.sh -t $2 bash -c" in body
    assert "exec ros2 topic echo /voice/expression/request" in body
    assert not re.search(r"\btimeout \$2\b", body)


def test_link_probe_starts_a_fresh_container_through_the_tool_script() -> None:
    text = HIL.read_text(encoding="utf-8")
    assert "run --rm --no-deps -T gazebo /ros_scripts/ros_tool.sh -m peer python3 -m rob_box_sim.hil count" in text
    assert "gazebo /ros_scripts/ros_with_namespace.sh python3" not in text, "обёртка службы — не для пробы"


def test_preflight_refuses_checkouts_without_the_tool_script_before_the_robot_is_touched() -> None:
    text = HIL.read_text(encoding="utf-8")
    preflight = text[text.index("\npreflight() {") : text.index("\ncheck_sandbox_link() {")]
    sandbox = preflight.index('test -x $(q "$HIL_SANDBOX_REPO/docker/common/scripts/ros_tool.sh")')
    boards = preflight.index('test -x $(q "${board_dir#*:}/../common/scripts/ros_tool.sh")')
    assert sandbox < boards < preflight.index("check_sandbox_link")
    assert '"$HIL_MAIN_HOST:$HIL_MAIN_DIR" "$HIL_SOUND_HOST:$HIL_SOUND_DIR"' in preflight
    on = text[text.index("\ncmd_on() {") :]
    assert on.index("preflight") < on.index("lock-take"), "отказ — до замка, робот не тронут"
