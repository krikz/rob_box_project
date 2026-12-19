"""check_ros2_topics читает список тем командой-инструментом без демона ros2 (#4935, #5516).

Что проверяется на настоящем docker:
  * вызов идёт через ``/ros_scripts/ros_tool.sh`` — настоящий скрипт из ``docker/common/scripts``;
  * ros2 находится и там, где он появляется в PATH только после ``source /opt/ros/<дистрибутив>/setup.bash``
    (прямой ``docker exec ros2`` падал с "executable file not found", #4935);
  * CLI получает ``--no-daemon``: без ключа ``ros2 topic list`` запускает в контейнере роли демон ros2,
    а демон со сломанным узлом отвечает пустым списком и кодом 0 (#5516);
  * пустой список — отказ, а не «все темы на месте»;
  * команда, которая не отвечает, останавливается по сроку и не остаётся в контейнере.

Контракт прежний: None = порядок, строка = деталь сбоя, без исключений.
"""

from __future__ import annotations

import re
import subprocess
import textwrap
import time
from pathlib import Path

import pytest

from chuangong import stage
from chuangong.stage import DockerCli

CONTAINER = "zhuravl-ros2setup-4375"
ROS_SCRIPTS = Path(__file__).resolve().parents[3] / "docker" / "common" / "scripts"
# Каталог ROS, чей setup.bash читает ros_tool.sh, когда ROS_DISTRO в контейнере не задан. Дистрибутив по
# умолчанию берётся из самого скрипта, а не зашит здесь: с зашитым humble заглушка лежала мимо, и на Lyrical все
# тесты с контейнером падали «ros_tool.sh: ros2: No such file or directory» (#6302).
ROS_SETUP_DIR = "/opt/ros/" + re.search(
    r"/opt/ros/\$\{ROS_DISTRO:-([a-z]+)\}/setup\.bash", (ROS_SCRIPTS / "ros_tool.sh").read_text(encoding="utf-8")
).group(1)
# ros2-заглушка. Список тем отдаёт только на тот вызов, который делает агент; что отдавать — говорит файл режима.
STUB_ROS2 = textwrap.dedent(
    """\
    #!/bin/sh
    if [ "$*" != "topic list --no-daemon" ]; then
        echo "ros2-заглушка: неожиданные аргументы: $*" >&2
        exit 64
    fi
    case "$(cat /opt/ros-bin/mode)" in
        empty) ;;
        noise) echo 'WARNING: graph is not ready' ;;
        hang) exec sleep 300 ;;
        *) printf '/odom\\n/parameter_events\\n/rosout\\n' ;;
    esac
    """
)


def _docker(*args: str, stdin: str | None = None) -> subprocess.CompletedProcess:
    return subprocess.run(["docker", *args], capture_output=True, text=True, timeout=120, input=stdin)


def _set_mode(container: str, mode: str) -> None:
    done = _docker("exec", container, "sh", "-c", f"echo {mode} > /opt/ros-bin/mode")
    assert done.returncode == 0, done.stderr


@pytest.fixture()
def container_with_sourced_ros2():
    """Контейнер роли в миниатюре: ros2 нет в PATH, но есть после source <ROS_SETUP_DIR>/setup.bash.

    ``/ros_scripts`` — настоящие скрипты репозитория. Конфиг сессии zenoh уже лежит на месте, как в работающем
    контейнере службы: ros_tool.sh берёт готовый. python3 нужен самому ros_tool.sh (ключ -t).
    """
    _docker("rm", "-f", CONTAINER)
    started = _docker("run", "-d", "--name", CONTAINER, "python:3.10-slim", "sleep", "infinity")
    if started.returncode != 0:
        pytest.skip(f"не поднять контейнер: {started.stderr.strip()}")
    try:
        copied = _docker("cp", f"{ROS_SCRIPTS}/.", f"{CONTAINER}:/ros_scripts")
        assert copied.returncode == 0, copied.stderr
        prepared = _docker(
            "exec", "-i", CONTAINER, "sh", "-c",
            f"mkdir -p {ROS_SETUP_DIR} /opt/ros-bin"
            f" && printf 'export PATH=/opt/ros-bin:$PATH\\n' > {ROS_SETUP_DIR}/setup.bash"
            " && cat > /opt/ros-bin/ros2 && chmod +x /opt/ros-bin/ros2 /ros_scripts/ros_tool.sh"
            " && echo topics > /opt/ros-bin/mode"
            " && echo '{}' > /tmp/zenoh_session_config.json5",
            stdin=STUB_ROS2,
        )
        assert prepared.returncode == 0, prepared.stderr
        yield CONTAINER
    finally:
        _docker("rm", "-f", CONTAINER)


def test_topics_found_when_ros2_only_after_setup(container_with_sourced_ros2):
    err = DockerCli().check_ros2_topics(["/odom"], container=container_with_sourced_ros2)
    assert err is None, err


def test_missing_topic_reported_when_ros2_sourced(container_with_sourced_ros2):
    err = DockerCli().check_ros2_topics(["/odom", "/scan"], container=container_with_sourced_ros2)
    assert err is not None and "/scan" in err
    assert "/odom" not in err


def test_role_without_named_topics_passes_when_the_graph_is_read(container_with_sourced_ros2):
    """У роли main имён тем нет (ROLE_EXPECTED_TOPICS): проверка — «граф читается»."""
    err = DockerCli().check_ros2_topics([], container=container_with_sourced_ros2)
    assert err is None, err


@pytest.mark.parametrize("mode", ["empty", "noise"])
@pytest.mark.parametrize("expected", [["/odom"], []], ids=["named-topics", "no-named-topics"])
def test_empty_topic_list_is_a_failure_and_not_all_topics_present(container_with_sourced_ros2, expected, mode):
    """Пустой список — «граф не прочитан». До #5516 роль без имён тем проходила с пустым списком.

    Строка вывода, которая не имя темы (имя начинается с «/»), темой не считается.
    """
    _set_mode(container_with_sourced_ros2, mode)

    err = DockerCli().check_ros2_topics(expected, container=container_with_sourced_ros2)

    assert err is not None and "граф ROS в контейнере роли не прочитан" in err
    assert "missing topics" not in err, "«тем нет» и «граф не прочитан» — разные отказы"


def test_command_that_does_not_answer_is_stopped_and_does_not_stay_in_the_container(
    container_with_sourced_ros2, monkeypatch
):
    """CLI под rmw_zenoh от SIGTERM не выходит: срок держит ros_tool.sh и снимает всю группу процессов."""
    _set_mode(container_with_sourced_ros2, "hang")
    monkeypatch.setattr(stage, "TOPIC_LIST_TIMEOUT_S", 2)
    started = time.monotonic()

    err = DockerCli().check_ros2_topics(["/odom"], container=container_with_sourced_ros2)

    assert err is not None and "не ответил за 2 с" in err and "код 124" in err
    assert time.monotonic() - started < 20.0
    left = _docker("exec", container_with_sourced_ros2, "sh", "-c", "cat /proc/[0-9]*/cmdline | tr '\\0' ' '")
    assert "sleep 300" not in left.stdout, "команда осталась в контейнере после проверки"


def test_no_ros2_at_all_returns_detail_not_exception():
    """Контейнер без ros2 и без /ros_scripts: деталь сбоя, не исключение."""
    name = "zhuravl-ros2setup-noros"
    _docker("rm", "-f", name)
    started = _docker("run", "-d", "--name", name, "ubuntu:22.04", "sleep", "infinity")
    if started.returncode != 0:
        pytest.skip(started.stderr.strip())
    try:
        err = DockerCli().check_ros2_topics(["/odom"], container=name)
        assert isinstance(err, str) and err
    finally:
        _docker("rm", "-f", name)
