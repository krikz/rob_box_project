"""Сторож процессов rtabmap и закреплённая база (#5255).

28.11.2026 ``icp_odometry`` на роботе упал на утверждении апстрима rtabmap_ros, а контейнер ``rtabmap`` девять
суток оставался ``Up`` без одометрии: ``ros2 launch`` смерть узла пережил, healthcheck у сервиса не было.

Здесь проверяется вся цепочка восстановления без робота и без Docker:

* логика сторожа ``docker/common/scripts/process_guard.py`` — на подставных снимках процессов;
* сам сторож на настоящих процессах: убили обязательный — сторож вышел с кодом 1 и назвал его;
* ``start_rtabmap.sh`` целиком на подставном launch: убили ``icp_odometry`` — скрипт вышел не нулём
  (дальше контейнер поднимает ``restart: unless-stopped``);
* healthcheck сервиса в compose называет те же процессы, что и стартовый скрипт;
* база ``Dockerfile.rtabmap`` закреплена по digest, а не по плавающему тегу.
"""

from __future__ import annotations

import importlib.util
import os
import re
import shlex
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
GUARD_PATH = ROOT / "docker" / "common" / "scripts" / "process_guard.py"
START_SCRIPT = ROOT / "docker" / "main" / "scripts" / "rtabmap" / "start_rtabmap.sh"
COMMON = ROOT / "docker" / "common"

_spec = importlib.util.spec_from_file_location("process_guard", GUARD_PATH)
process_guard = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(process_guard)

BASH = shutil.which("bash")
linux_only = pytest.mark.skipif(sys.platform != "linux" or BASH is None, reason="нужны Linux /proc и bash")

#: Подставной узел: процесс с заданным именем ``comm``. Имя ставит сам процесс записью в /proc/self/comm —
#: копия ``sleep`` под чужим именем не годится там, где coreutils собраны одним многоимённым бинарём.
DUMMY_NODE = "import sys, time; open('/proc/self/comm', 'w').write(sys.argv[1]); time.sleep(300)"


# ── Логика сторожа на подставных снимках ─────────────────────────────────────


def test_missing_compares_kernel_comm_names() -> None:
    # Ядро хранит не больше 15 символов имени: led_matrix_driver виден как led_matrix_driv.
    assert process_guard.missing(["led_matrix_driver", "rtabmap"], {"led_matrix_driv", "rtabmap"}) == []
    assert process_guard.missing(["rtabmap", "icp_odometry"], {"rtabmap", "ros2"}) == ["icp_odometry"]


def test_running_names_reads_comm_and_survives_a_vanished_process(tmp_path: Path) -> None:
    for pid, name in ((1, "ros2"), (19, "icp_odometry"), (21, "rtabmap")):
        (tmp_path / str(pid)).mkdir()
        (tmp_path / str(pid) / "comm").write_text(name + "\n", encoding="utf-8")
    (tmp_path / "404").mkdir()  # процесс завершился: каталог ещё виден, comm уже нет
    (tmp_path / "self").mkdir()  # не PID
    assert process_guard.running_names(tmp_path) == {"ros2", "icp_odometry", "rtabmap"}


class FakeTime:
    """Часы и сон для ``watch``: каждая сверка сдвигает время на ``interval_s``."""

    def __init__(self) -> None:
        self.now = 0.0

    def clock(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds


def run_watch(snapshots: list, grace_s: float = 10.0, misses_to_fail: int = 2) -> tuple:
    """Прогнать ``watch`` по списку снимков; вернуть (пропавшие, сколько снимков прочитано)."""
    fake = FakeTime()
    feed = iter(snapshots)
    read = []

    def snapshot() -> set:
        current = next(feed)
        read.append(current)
        return current

    absent = process_guard.watch(
        ["rtabmap", "icp_odometry"],
        interval_s=1.0,
        grace_s=grace_s,
        misses_to_fail=misses_to_fail,
        snapshot=snapshot,
        clock=fake.clock,
        sleep=fake.sleep,
    )
    return absent, len(read)


BOTH = {"ros2", "rtabmap", "icp_odometry"}
NO_ODOMETRY = {"ros2", "rtabmap"}


def test_watch_reports_the_process_that_died() -> None:
    # Случай 28.11: оба узла работали, icp_odometry умер, rtabmap и launch живы.
    absent, read = run_watch([BOTH, BOTH, NO_ODOMETRY, NO_ODOMETRY, NO_ODOMETRY])
    assert absent == ["icp_odometry"]
    assert read == 4  # две сверки подряд без процесса, третья уже не нужна


def test_watch_forgives_a_single_missed_reading() -> None:
    absent, read = run_watch([BOTH, NO_ODOMETRY, BOTH, BOTH, NO_ODOMETRY, NO_ODOMETRY])
    assert absent == ["icp_odometry"]
    assert read == 6  # одиночный пропуск на втором снимке отказом не стал


def test_watch_waits_for_startup_within_grace() -> None:
    starting = {"ros2"}
    absent, read = run_watch([starting, starting, starting, BOTH, BOTH, NO_ODOMETRY, NO_ODOMETRY], grace_s=10.0)
    assert absent == ["icp_odometry"]
    assert read == 7  # три снимка старта без узлов прощены


def test_watch_fails_when_a_node_never_starts() -> None:
    # Узел не поднялся вовсе: после срока на старт это такой же отказ.
    snapshots = [NO_ODOMETRY] * 12
    absent, read = run_watch(snapshots, grace_s=5.0)
    assert absent == ["icp_odometry"]
    assert read == 7  # сверки на 0..4 с прощены, на 5-й и 6-й секунде — два пропуска подряд


def test_check_command_exit_code(monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture) -> None:
    monkeypatch.setattr(process_guard, "running_names", lambda: {"rtabmap", "ros2"})
    assert process_guard.main(["check", "rtabmap"]) == 0
    assert process_guard.main(["check", "rtabmap", "icp_odometry"]) == 1
    assert "icp_odometry" in capsys.readouterr().err


# ── Настоящие процессы ───────────────────────────────────────────────────────


def named_sleeper(name: str) -> subprocess.Popen:
    """Процесс, у которого ``comm`` равен ``name``."""
    return subprocess.Popen([sys.executable, "-c", DUMMY_NODE, name])


def wait_for_names(names: set, timeout_s: float = 10.0) -> None:
    """Дождаться, пока все процессы с этими именами видны в /proc."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if names <= process_guard.running_names():
            return
        time.sleep(0.05)
    raise AssertionError(f"процессы не появились: {sorted(names - process_guard.running_names())}")


def stop(*processes: subprocess.Popen) -> None:
    for process in processes:
        if process.poll() is None:
            process.kill()
        process.wait(timeout=10)


@linux_only
def test_guard_exits_when_a_required_process_is_killed() -> None:
    # Имена свои, не rtabmap: тест не должен зависеть от чужих процессов на хосте.
    first = named_sleeper("rbxguard_one")
    second = named_sleeper("rbxguard_two")
    guard = subprocess.Popen(
        [sys.executable, str(GUARD_PATH), "run", "--interval", "0.2", "--grace", "10", "rbxguard_one", "rbxguard_two"],
        stderr=subprocess.PIPE,
        encoding="utf-8",
    )
    try:
        wait_for_names({"rbxguard_one", "rbxguard_two"})
        time.sleep(1.0)  # несколько сверок при живых процессах
        assert guard.poll() is None, "сторож вышел при живых процессах"
        second.send_signal(signal.SIGKILL)
        second.wait(timeout=10)
        assert guard.wait(timeout=10) == 1
        stderr = guard.stderr.read()
        assert "rbxguard_two" in stderr
        assert "rbxguard_one" not in stderr.splitlines()[-1]
    finally:
        stop(first, second, guard)


LIVE_PRELUDE = r"""
source() {
    case "$1" in
        /opt/ros/*) return 0 ;;
        /ros_scripts/*) builtin source "$REPO_COMMON/scripts/${1#/ros_scripts/}" ;;
        *) builtin source "$@" ;;
    esac
}
python3() {
    if [[ "$1" == /ros_scripts/process_guard.py ]]; then
        local command="$2"
        shift 2
        "$REAL_PYTHON" "$REPO_COMMON/scripts/process_guard.py" "$command" --interval 0.2 --grace 10 "$@"
    else
        echo "RUN: python3 $*"
    fi
}
# Подставной launch: поднимает два «узла» и живёт, пока жив хоть один, как ros2 launch.
# Вывод «узлов» — в /dev/null: осиротев, они не должны держать открытым stdout теста.
ros2() {
    "$REAL_PYTHON" -c "$DUMMY_NODE" rtabmap >/dev/null 2>&1 &
    echo $! > "$DUMMY_DIR/rtabmap.pid"
    "$REAL_PYTHON" -c "$DUMMY_NODE" icp_odometry >/dev/null 2>&1 &
    echo $! > "$DUMMY_DIR/icp_odometry.pid"
    wait
}
. "$SCRIPT" "$@"
"""


def pid_from(path: Path, timeout_s: float = 10.0) -> int:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if path.exists() and path.read_text(encoding="utf-8").strip():
            return int(path.read_text(encoding="utf-8").strip())
        time.sleep(0.05)
    raise AssertionError(f"нет файла с PID: {path}")


def kill_quietly(pid: int) -> None:
    try:
        os.kill(pid, signal.SIGKILL)
    except ProcessLookupError:
        pass


@linux_only
def test_start_script_exits_when_icp_odometry_dies(tmp_path: Path) -> None:
    foreign = process_guard.running_names() & {"rtabmap", "icp_odometry"}
    if foreign:
        pytest.skip(f"на хосте уже есть процессы {sorted(foreign)} — тест не отличит их от своих")
    env = {
        **os.environ,
        "SCRIPT": START_SCRIPT.as_posix(),
        "REPO_COMMON": COMMON.as_posix(),
        "REAL_PYTHON": sys.executable,
        "DUMMY_NODE": DUMMY_NODE,
        "DUMMY_DIR": tmp_path.as_posix(),
        "ROS_DISTRO": "humble",
    }
    for switch in ("USE_SIM_TIME", "RTABMAP_START_MODE", "RTABMAP_SIM_TAG_LINEAR_VARIANCE", "RTABMAP_IMU_TOPIC"):
        env.pop(switch, None)
    args = ["ros2", "launch", "rtabmap_launch", "rtabmap.launch.py", "icp_odometry:=true", "use_sim_time:=false"]
    script = subprocess.Popen(
        [BASH, "-c", LIVE_PRELUDE, "bash", *args],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        encoding="utf-8",
    )
    pids = []
    try:
        pids = [pid_from(tmp_path / "rtabmap.pid"), pid_from(tmp_path / "icp_odometry.pid")]
        wait_for_names({"rtabmap", "icp_odometry"})
        time.sleep(1.0)  # несколько сверок сторожа при живых узлах
        if script.poll() is not None:
            for pid in pids:
                kill_quietly(pid)
            pytest.fail(f"скрипт вышел при живых узлах (код {script.returncode}):\n{script.stdout.read()}")
        os.kill(pids[1], signal.SIGKILL)  # icp_odometry умер, rtabmap и launch живы
        assert script.wait(timeout=20) != 0
        # Подставной rtabmap осиротел (настоящий launch погасил бы узел сам) — убираем до чтения вывода.
        for pid in pids:
            kill_quietly(pid)
        output = script.stdout.read()
        assert "нет обязательных процессов: icp_odometry" in output
        assert "перезапуск контейнера" in output
    finally:
        for pid in pids:
            kill_quietly(pid)
        if script.poll() is None:
            script.kill()
            script.wait(timeout=10)


# ── Compose и база ───────────────────────────────────────────────────────────


def rtabmap_service() -> dict:
    compose = yaml.safe_load((ROOT / "docker/main/docker-compose.yaml").read_text(encoding="utf-8"))
    return compose["services"]["rtabmap"]


def test_healthcheck_names_the_same_processes_as_the_start_script() -> None:
    service = rtabmap_service()
    assert service["restart"] == "unless-stopped"

    kind, command = service["healthcheck"]["test"]
    assert kind == "CMD-SHELL"
    checks = [shlex.split(check.split(">", 1)[0]) for check in command.split("&&")]
    assert all(check[:2] == ["pgrep", "-x"] and len(check) == 3 for check in checks), checks
    in_healthcheck = {check[2] for check in checks}

    # Стартовый скрипт требует rtabmap всегда и icp_odometry — при icp_odometry:=true в команде сервиса.
    in_start_script = {"rtabmap"}
    if "icp_odometry:=true" in service["command"]:
        in_start_script.add("icp_odometry")
    assert in_healthcheck == in_start_script == {"rtabmap", "icp_odometry"}

    # Имена должны помещаться в comm, иначе pgrep -x их не найдёт.
    assert all(len(name) <= process_guard.COMM_LIMIT for name in in_healthcheck)


def test_start_script_runs_launch_under_the_guard() -> None:
    script = START_SCRIPT.read_text(encoding="utf-8")
    assert "python3 /ros_scripts/process_guard.py run" in script
    assert "wait -n" in script
    # exec заменил бы оболочку на launch, и следить за узлами стало бы некому.
    assert not re.search(r'^exec "\$@"', script, flags=re.MULTILINE)
    # Сторож лежит в общем каталоге скриптов, а сервис rtabmap этот каталог монтирует.
    assert "../common/scripts:/ros_scripts:ro" in rtabmap_service()["volumes"]


def test_rtabmap_base_image_is_pinned_by_digest() -> None:
    dockerfile = (ROOT / "docker/base/Dockerfile.rtabmap").read_text(encoding="utf-8")
    from_lines = [line for line in dockerfile.splitlines() if line.startswith("FROM ")]
    assert len(from_lines) == 1
    assert re.fullmatch(r"FROM introlab3it/rtabmap_ros:[\w.-]+@sha256:[0-9a-f]{64}", from_lines[0]), from_lines[0]
