"""Срок команды ``ros2`` в скриптах репозитория считает не ``timeout N`` (#5516).

Команда ``ros2`` на Python под rmw_zenoh от SIGTERM не выходит (стенд ПК, опыт Э8, rmw_zenoh 0.1.11). Отсюда два
вида одной ошибки:

* ``timeout N ros2 …`` — срока нет: ``timeout`` шлёт SIGTERM и ждёт команду без срока; в контейнере платы она
  остаётся после выхода ``docker exec``, а демон ros2, запущенный ею, дальше отвечает ``Fault 1: !rclpy.ok()``;
* ``timeout N docker exec <контейнер> … ros2 …`` на хосте — по сроку останавливается только ``docker exec``;
  команда ``ros2`` остаётся в контейнере при любом сигнале.

Правильные виды: в контейнере — ``/ros_scripts/ros_tool.sh -t N`` (SIGINT всей группе, через 5 с SIGKILL); там, где
контейнера нет, — ``timeout -s KILL N`` или ``timeout -s INT N``.

Скрипты стенда HIL проверяет ещё и ``test_hil_ros_tool.py``. Здесь — каждый сценарий оболочки, workflow, compose и
Dockerfile репозитория: ошибка возвращалась в ручных инструментах, в инъекции реплик и в харнессе e2e.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
# Каталоги с тем, что исполняется на роботе, раннере и машине оператора. Тесты и документы — тексты про команды.
SCANNED_DIRS = (".github", "docker", "host", "packaging", "scripts", "src", "tools")
SKIPPED_PARTS = {"tests", "test", "node_modules", ".git", "__pycache__", "fixtures"}
SHELL_SUFFIXES = {".sh", ".bash", ".yml", ".yaml"}

TIMEOUT_CALL = re.compile(r"(?<![\w$.-])timeout\s+")
OPTIONS_WITH_VALUE = {"-s", "--signal", "-k", "--kill-after"}
QUOTES = "\\\"'("
# Срок считает ros_tool.sh: ключ -t сам или после -m <режим>; у стенда — приставка SIM_TOOL_T.
TOOL_TIME_LIMIT = re.compile(r"ros_tool\.sh(?:\s+-m\s+\w+)?\s+-t\b|SIM_TOOL_T\b")
ROS_CLI = re.compile(r"(?<![\w/.-])ros2\s")
STOPPING_SIGNALS = {"INT", "KILL", "2", "9"}


def _scanned_files() -> list[Path]:
    files: list[Path] = []
    for top in SCANNED_DIRS:
        base = ROOT / top
        if not base.is_dir():
            continue
        for path in base.rglob("*"):
            if not path.is_file() or SKIPPED_PARTS.intersection(path.relative_to(ROOT).parts):
                continue
            if path.suffix in SHELL_SUFFIXES or path.name.startswith("Dockerfile"):
                files.append(path)
    return sorted(files)


def _commands(text: str) -> list[tuple[int, str]]:
    """Строки без комментариев; продолжение через обратную косую склеено с первой строкой."""
    commands: list[tuple[int, str]] = []
    joined, first = "", 0
    for number, line in enumerate(text.splitlines(), start=1):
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


def _timeout_calls(line: str) -> list[tuple[str, str]]:
    """Вызовы ``timeout`` в строке: (сигнал, команда после срока)."""
    calls: list[tuple[str, str]] = []
    for match in TIMEOUT_CALL.finditer(line):
        tokens = line[match.end() :].split()
        signal, index = "TERM", 0
        while index < len(tokens) and tokens[index].lstrip(QUOTES).startswith("-"):
            option = tokens[index].lstrip(QUOTES)
            if option in ("-s", "--signal") and index + 1 < len(tokens):
                signal = tokens[index + 1]
            elif option.startswith("--signal="):
                signal = option.split("=", 1)[1]
            index += 2 if option in OPTIONS_WITH_VALUE else 1
        # tokens[index] — срок; дальше команда.
        if index + 1 >= len(tokens):
            continue
        signal = signal.strip(QUOTES + ")").upper()
        calls.append((signal[3:] if signal.startswith("SIG") else signal, " ".join(tokens[index + 1 :])))
    return calls


def sigterm_limits(line: str) -> list[str]:
    """Почему срок команды ``ros2`` в этой строке не сработает; пусто — строка в порядке."""
    reasons: list[str] = []
    for signal, command in _timeout_calls(line):
        bare = command.lstrip(QUOTES)
        if bare.startswith("ros2 "):
            if signal not in STOPPING_SIGNALS:
                reasons.append("timeout шлёт SIGTERM, команда ros2 от него не выходит")
            continue
        exec_at = command.find("docker exec")
        if exec_at < 0 or not ROS_CLI.search(command[exec_at:]):
            continue
        if not TOOL_TIME_LIMIT.search(command[exec_at:]):
            reasons.append("timeout останавливает только docker exec, команда ros2 остаётся в контейнере")
    return reasons


def test_no_script_limits_a_ros_command_with_sigterm() -> None:
    found = []
    for path in _scanned_files():
        for number, line in _commands(path.read_text(encoding="utf-8", errors="replace")):
            for reason in sigterm_limits(line):
                found.append(f"{path.relative_to(ROOT).as_posix()}:{number}: {reason}: {line.strip()[:120]}")
    assert found == [], (
        "Срок команды ros2: в контейнере — /ros_scripts/ros_tool.sh -t N, без контейнера — timeout -s KILL N "
        "(#5516):\n" + "\n".join(found)
    )


def test_guard_reads_the_files_it_guards() -> None:
    """Сторож не должен молча пройти, прочитав пустой список файлов."""
    scanned = {path.relative_to(ROOT).as_posix() for path in _scanned_files()}
    assert len(scanned) > 300, f"прочитано файлов: {len(scanned)}"
    for expected in (
        ".github/workflows/L-Deploy and Verify.yml",
        "docker/main/docker-compose.yaml",
        "docker/vision/scripts/diagnose.sh",
        "scripts/ci/e2e/e2e_voice_test.sh",
        "scripts/hil/checks/run_checks.sh",
        "scripts/robot_dev/inject.sh",
    ):
        assert expected in scanned, f"сторож не читает {expected}"
    assert not [name for name in scanned if "/tests/" in name or name.startswith("tests/")]


@pytest.mark.parametrize(
    "line",
    [
        "timeout 5 ros2 topic list",
        'RGB_HZ=$(timeout 3 ros2 topic hz /oak/rgb/image_raw/compressed 2>/dev/null | grep "average rate")',
        'timeout "$ROS2_CLI_TIMEOUT" ros2 param get /node name',
        '"timeout ${HZ_WINDOW}s ros2 topic hz ${TOPIC} 2>/dev/null || true" \\',
        "timeout -k 5 10 ros2 node list",
        "timeout --preserve-status 10 ros2 node list",
        "timeout -s TERM 10 ros2 node list",
        'docker exec voice-assistant bash -c "timeout 5 ros2 topic info /voice/tts/request --verbose"',
        "out=\"$(robot_ros \"timeout 30 ros2 service call /dialog/control Srv '{action: 2}'\" 2>&1)\"",
        "timeout 15 docker exec -e T=\\\"\\$T\\\" $CONTAINER bash -lc 'source /ws/install/setup.bash; ros2 topic pub --once /x'",
        "timeout 5 docker exec oak-d bash -c 'source /opt/ros/humble/setup.bash && ros2 topic hz /x' 2>&1 || echo no",
        "timeout -s KILL 5 docker exec oak-d ros2 topic hz /x",
        'main "timeout 60 docker exec nav2 /ros_scripts/ros_tool.sh bash -c \\"ros2 service call /x Srv\\""',
        '      run: timeout 20 docker exec nav2 bash -c "ros2 topic list"',
    ],
)
def test_guard_recognises_a_time_limit_that_does_not_work(line: str) -> None:
    assert sigterm_limits(line) != [], line


@pytest.mark.parametrize(
    "line",
    [
        "timeout -s KILL 20 ros2 service call /navigate_to_pose/_action/cancel_goal Srv '{}'",
        "PYTHONUNBUFFERED=1 timeout -s KILL 3 ros2 topic hz /x",
        "timeout -s INT -k 5 9 ros2 topic hz /scan",
        "timeout --signal=KILL 3 ros2 topic hz /x",
        "timeout --signal SIGINT 3 ros2 topic hz /x",
        "docker exec nav2 /ros_scripts/ros_tool.sh -t 15 ros2 topic hz /scan",
        "docker exec -e T=\\\"\\$T\\\" $CONTAINER /ros_scripts/ros_tool.sh -t 15 bash -lc 'ros2 topic pub --once /x'",
        "timeout 70 docker exec nav2 /ros_scripts/ros_tool.sh -t 60 bash -c 'ros2 topic list'",
        "timeout 40 docker exec gz /ros_scripts/ros_tool.sh -m peer -t 30 /entrypoint.sh ros2 topic echo /clock --once",
        'sb "timeout $HIL_PROBE_TIMEOUT_S docker exec $G $SIM_TOOL python3 -m rob_box_sim.hil count --settle 3"',
        "timeout \"$ROS2_CLI_TIMEOUT\" ssh host \"docker exec nav2 /ros_scripts/ros_tool.sh -t 15 bash -c 'ros2 node list'\"",
        'timeout "$wait_s" ${ROBOT_SSH} "docker exec voice-assistant sh -c $(printf \'%q\' "$remote")" > "$tarf"',
        "timeout 5 curl -s http://127.0.0.1:8080/healthz",
        "ros2 service call /x Srv '{}' --timeout 30",
        "ssh -o ConnectTimeout=5 host ros2 topic list",
        "    timeout-minutes: 15",
        "      timeout: 5s",
        'wait_timeout 30 "ros2 topic list"',
    ],
)
def test_guard_accepts_a_time_limit_that_works(line: str) -> None:
    assert sigterm_limits(line) == [], line


def test_comment_lines_are_not_commands() -> None:
    text = "# раньше было: timeout 15 ros2 topic pub\necho ok \\\n    && timeout 5 ros2 topic list\n"
    assert _commands(text) == [(2, "echo ok     && timeout 5 ros2 topic list")]


def test_phrase_injection_time_limit_is_counted_inside_the_container() -> None:
    """Реплика стенда и e2e: команда ``ros2 topic pub`` в ``voice-assistant`` не остаётся после срока."""
    text = (ROOT / "scripts" / "robot_dev" / "inject.sh").read_text(encoding="utf-8")
    assert "$CONTAINER /ros_scripts/ros_tool.sh -t 15 bash -lc '" in text
    assert "ros2 topic pub --once /voice/stt/utterance rob_box_dialog_msgs/msg/Utterance" in text


def test_dialog_reset_of_the_e2e_harness_goes_through_the_tool_script() -> None:
    text = (ROOT / "scripts" / "ci" / "e2e" / "e2e_voice_test.sh").read_text(encoding="utf-8")
    assert 'robot_ros "/ros_scripts/ros_tool.sh -t 30 ros2 service call /dialog/control ' in text


def test_costmap_request_of_the_depot_diagnostics_carries_its_time_limit_to_the_tool_script() -> None:
    text = (ROOT / "scripts" / "hil" / "diagnostics" / "run_depot_pathcalc.sh").read_text(encoding="utf-8")
    assert 'main "docker exec nav2 /ros_scripts/ros_tool.sh -t 60 bash -c ' in text
