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

Штатная остановка (#5312). Узел ``rtabmap`` пишет в базу хвост карты и последнюю позу только при своём закрытии,
а ``ros2 launch`` гасит узлы только по SIGINT. До правки ``docker stop`` до узла не доходил вовсе: последняя поза
в базу не попадала, после перезапуска rtabmap ставил робота туда, где закончили съёмку. Проверяется:

* ``start_rtabmap.sh`` на подставном launch: SIGTERM скрипту (``docker stop``) — «узел» получил SIGINT, дописал
  «базу», и только потом скрипт вышел;
* сроки launch, ``stop_grace_period`` сервиса и сроки стендов согласованы.

Сторож позы (#5323) — третий фоновый процесс того же скрипта. Проверяется на настоящей обвязке
``pose_keeper.py supervise``: её узел не может работать (ROS на стенде нет) — «rtabmap» работает и останавливается
как раньше, а обвязка уходит вместе со скриптом.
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
POSE_KEEPER = ROOT / "docker" / "main" / "scripts" / "rtabmap" / "pose_keeper.py"
COMMON = ROOT / "docker" / "common"

_spec = importlib.util.spec_from_file_location("process_guard", GUARD_PATH)
process_guard = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(process_guard)

TF_AHEAD = ROOT / "docker" / "main" / "scripts" / "rtabmap" / "odom_tf_ahead.py"
_tf_spec = importlib.util.spec_from_file_location("odom_tf_ahead", TF_AHEAD)
odom_tf_ahead = importlib.util.module_from_spec(_tf_spec)
sys.modules.setdefault("odom_tf_ahead", odom_tf_ahead)  # dataclass ищет свой модуль в sys.modules
_tf_spec.loader.exec_module(odom_tf_ahead)
#: Имя узла поправки для сторожа и healthcheck — то, что узел сам пишет в свой ``comm``.
TF_AHEAD_NAME = odom_tf_ahead.PROCESS_NAME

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
    elif [[ "$1" == /scripts/odom_tf_ahead.py ]]; then
        # Узел поправки icp_odom → odom (#6302): подставной процесс с тем же comm, как узлы launch. Аргументы и PID —
        # в файлы, их проверяет тест. exec: $! в скрипте — PID самого узла, как на роботе.
        shift
        printf '%s\n' "$@" > "$DUMMY_DIR/odom_tf_ahead.argv"
        echo "$BASHPID" > "$DUMMY_DIR/odom_tf_ahead.pid"
        exec "$REAL_PYTHON" -c "$FAKE_NODE" odom_tf_ahead
    elif [[ "$1" == /scripts/pose_keeper.py && -n "${REPO_POSE_KEEPER:-}" ]]; then
        # Настоящий сторож позы (#5323). supervise — через exec: $! в скрипте обязан быть PID самой обвязки,
        # как на роботе, где python3 — исполняемый файл, а не функция оболочки.
        shift
        if [[ "$1" == supervise ]]; then exec "$REAL_PYTHON" "$REPO_POSE_KEEPER" "$@"; fi
        "$REAL_PYTHON" "$REPO_POSE_KEEPER" "$@"
    else
        echo "RUN: python3 $*"
    fi
}
# start_rtabmap.sh (#5323) запускает сторожа позы через общий wrapper сессии zenoh. Файла /ros_scripts на стенде
# нет: подставная функция с тем же именем просто зовёт команду (bash ищет функцию и для имени с косой чертой).
/ros_scripts/ros_with_namespace.sh() { "$@"; }
# ros2 — подставной исполняемый файл в $DUMMY_DIR/bin (FAKE_LAUNCH), не функция: скрипт зовёт launch через
# настоящий env --default-signal=INT, как на роботе.
export PATH="$DUMMY_DIR/bin:$PATH"
. "$SCRIPT" "$@"
"""

#: Подставной узел стартового скрипта. По SIGINT выходит; «rtabmap» перед выходом DUMMY_SAVE_S секунд
#: «пишет базу» и ставит метку — как настоящий узел в деструкторе.
FAKE_NODE = r"""
import os, signal, sys, time
name = sys.argv[1]
open("/proc/self/comm", "w").write(name)
stopped = []
signal.signal(signal.SIGINT, lambda *_: stopped.append(1))
while not stopped:
    time.sleep(0.02)
if name == "rtabmap":
    time.sleep(float(os.environ.get("DUMMY_SAVE_S", "0")))
    with open(os.path.join(os.environ["DUMMY_DIR"], "rtabmap.saved"), "w") as handle:
        handle.write("saved\n")
"""

#: Подставной ``ros2 launch``: поднимает два «узла» и живёт, пока жив хоть один. Как настоящий launch (Humble),
#: гасит узлы только по SIGINT; если SIGINT при старте стоял в «игнорировать» (фоновая задача bash без
#: ``env --default-signal``), не слышит его вовсе — так проба ловит именно отказ #5312.
FAKE_LAUNCH = r"""#!/usr/bin/env python3
import os, signal, subprocess, sys, time
directory = os.environ["DUMMY_DIR"]
with open(os.path.join(directory, "launch.argv"), "w") as handle:
    handle.write("\n".join(sys.argv[1:]))
nodes = {}
for name in ("rtabmap", "icp_odometry"):
    nodes[name] = subprocess.Popen(
        [sys.executable, "-c", os.environ["FAKE_NODE"], name], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    with open(os.path.join(directory, name + ".pid"), "w") as handle:
        handle.write(str(nodes[name].pid))
def forward(*_):
    for node in nodes.values():
        if node.poll() is None:
            node.send_signal(signal.SIGINT)
if signal.getsignal(signal.SIGINT) is not signal.SIG_IGN:
    signal.signal(signal.SIGINT, forward)
# Список, а не генератор: poll() должен дойти до каждого узла — убитый иначе остался бы зомби,
# и сторож процессов видел бы его имя в /proc.
while any([node.poll() is None for node in nodes.values()]):
    time.sleep(0.02)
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


def start_live_script(
    tmp_path: Path, save_s: float = 0.0, pose_keeper: bool = False, extra_args: tuple = ()
) -> subprocess.Popen:
    """``start_rtabmap.sh`` с командой сервиса на подставном launch; узлы и их PID — в ``tmp_path``.

    ``pose_keeper`` — запустить настоящую обвязку сторожа позы. Её узлу подсунут ``rclpy``, который не
    импортируется: так на любой машине узел падает сразу, а файл состояния лежит в ``tmp_path``.
    ``extra_args`` — ещё аргументы команды сервиса (``publish_tf_odom:=false`` — с узлом поправки, #6302).
    """
    foreign = process_guard.running_names() & {"rtabmap", "icp_odometry", "odom_tf_ahead"}
    if foreign:
        pytest.skip(f"на хосте уже есть процессы {sorted(foreign)} — тест не отличит их от своих")
    fake_ros2 = tmp_path / "bin" / "ros2"
    fake_ros2.parent.mkdir()
    fake_ros2.write_text(FAKE_LAUNCH, encoding="utf-8")
    fake_ros2.chmod(0o755)
    env = {
        **os.environ,
        "SCRIPT": START_SCRIPT.as_posix(),
        "REPO_COMMON": COMMON.as_posix(),
        "REAL_PYTHON": sys.executable,
        "FAKE_NODE": FAKE_NODE,
        "DUMMY_DIR": tmp_path.as_posix(),
        "DUMMY_SAVE_S": str(save_s),
        "ROS_DISTRO": "humble",
    }
    for switch in (
        "USE_SIM_TIME",
        "RTABMAP_START_MODE",
        "RTABMAP_SIM_TAG_LINEAR_VARIANCE",
        "RTABMAP_TAG_ANGULAR_VARIANCE",
        "RTABMAP_IMU_TOPIC",
    ):
        env.pop(switch, None)
    if pose_keeper:
        no_ros = tmp_path / "no_ros"
        no_ros.mkdir()
        (no_ros / "rclpy.py").write_text('raise ImportError("на стенде нет ROS")\n', encoding="utf-8")
        env.update(
            {
                "REPO_POSE_KEEPER": POSE_KEEPER.as_posix(),
                "RTABMAP_POSE_STATE": (tmp_path / ".last_pose.json").as_posix(),
                "PYTHONPATH": no_ros.as_posix(),
            }
        )
    args = [
        "ros2",
        "launch",
        "rtabmap_launch",
        "rtabmap.launch.py",
        "icp_odometry:=true",
        "use_sim_time:=false",
        *extra_args,
    ]
    return subprocess.Popen(
        [BASH, "-c", LIVE_PRELUDE, "bash", *args],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        encoding="utf-8",
    )


def wait_live_nodes(tmp_path: Path, script: subprocess.Popen) -> list:
    """Дождаться обоих «узлов» и убедиться, что скрипт при них живёт. Вернуть PID: rtabmap, icp_odometry."""
    pids = [pid_from(tmp_path / "rtabmap.pid"), pid_from(tmp_path / "icp_odometry.pid")]
    wait_for_names({"rtabmap", "icp_odometry"})
    time.sleep(1.0)  # несколько сверок сторожа при живых узлах
    if script.poll() is not None:
        for pid in pids:
            kill_quietly(pid)
        pytest.fail(f"скрипт вышел при живых узлах (код {script.returncode}):\n{script.stdout.read()}")
    return pids


def finish_live_script(tmp_path: Path, script: subprocess.Popen) -> None:
    for name in ("rtabmap", "icp_odometry", "odom_tf_ahead"):
        pid_file = tmp_path / f"{name}.pid"
        if pid_file.exists() and pid_file.read_text(encoding="utf-8").strip():
            kill_quietly(int(pid_file.read_text(encoding="utf-8").strip()))
    if script.poll() is None:
        script.kill()
        script.wait(timeout=10)


@linux_only
def test_start_script_exits_when_icp_odometry_dies(tmp_path: Path) -> None:
    script = start_live_script(tmp_path)
    try:
        pids = wait_live_nodes(tmp_path, script)
        os.kill(pids[1], signal.SIGKILL)  # icp_odometry умер, rtabmap и launch живы
        assert script.wait(timeout=20) != 0
        saved = (tmp_path / "rtabmap.saved").exists()
        # Узлы, если остались, убрать до чтения вывода: осиротевший сторож держал бы stdout теста открытым.
        finish_live_script(tmp_path, script)
        output = script.stdout.read()
        assert "нет обязательных процессов: icp_odometry" in output
        assert "перезапуск контейнера" in output
        # Оставшийся узел не убит, а остановлен штатно: rtabmap дописал «базу» и вышел сам.
        assert saved, output
    finally:
        finish_live_script(tmp_path, script)


@linux_only
def test_start_script_exits_at_once_when_launch_goes_away_on_its_own(tmp_path: Path) -> None:
    # Робот, 10.12.2026 (#5355): оба узла упали на старте, launch вышел сам, основной wait забрал его статус —
    # а остановка launch ждала уже не существующий процесс весь срок записи базы. Контейнер 140 с стоял без
    # узлов и не перезапускался.
    script = start_live_script(tmp_path)
    try:
        pids = wait_live_nodes(tmp_path, script)
        asked = time.monotonic()
        for pid in pids:
            os.kill(pid, signal.SIGKILL)  # узлов нет — подставной launch, как настоящий, выходит сам
        script.wait(timeout=20)
        took = time.monotonic() - asked
        finish_live_script(tmp_path, script)
        output = script.stdout.read()
        assert "перезапуск контейнера" in output
        assert "launch не вышел" not in output, output
        save, kill = stop_timeouts()
        assert took < 10 < save + kill, f"скрипт вышел за {took:.1f} с:\n{output}"
    finally:
        finish_live_script(tmp_path, script)


@linux_only
def test_docker_stop_lets_rtabmap_finish_writing_the_database(tmp_path: Path) -> None:
    save_s = 1.5
    script = start_live_script(tmp_path, save_s=save_s)
    try:
        wait_live_nodes(tmp_path, script)
        asked = time.monotonic()
        script.send_signal(signal.SIGTERM)  # docker stop: SIGTERM процессу PID 1 контейнера
        code = script.wait(timeout=30)
        took = time.monotonic() - asked
        saved = (tmp_path / "rtabmap.saved").exists()
        # Узлы, если остались, убрать до чтения вывода: осиротевший сторож держал бы stdout теста открытым.
        finish_live_script(tmp_path, script)
        output = script.stdout.read()
        assert code == 143, output
        # Узел получил SIGINT и дописал «базу» раньше, чем скрипт (а с ним контейнер) вышел.
        assert saved, f"скрипт вышел за {took:.2f} с, «база» не дописана:\n{output}"
        assert took >= save_s, f"скрипт вышел за {took:.2f} с — не дождался записи {save_s} с"
        # Сроки эскалации launch и уровень журнала одометрии (#5361) переданы ему последними аргументами.
        argv = (tmp_path / "launch.argv").read_text(encoding="utf-8").splitlines()
        save, kill = stop_timeouts()
        assert argv[-3:] == [f"sigterm_timeout:={save}", f"sigkill_timeout:={kill}", "odom_log_level:=warn"]
    finally:
        finish_live_script(tmp_path, script)


def pose_keeper_supervisors(tmp_path: Path) -> list:
    """PID обвязок сторожа позы этого теста: в их команде — путь файла состояния из ``tmp_path``."""
    state = (tmp_path / ".last_pose.json").as_posix()
    found = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            words = (entry / "cmdline").read_bytes().decode("utf-8", "replace").split("\0")
        except OSError:
            continue
        if "supervise" in words and state in words:
            found.append(int(entry.name))
    return found


def wait_until_gone(pids: list, timeout_s: float = 10.0) -> list:
    """Дождаться выхода процессов; вернуть тех, кто остался."""
    deadline = time.monotonic() + timeout_s
    alive = list(pids)
    while alive and time.monotonic() < deadline:
        alive = [pid for pid in alive if Path(f"/proc/{pid}").exists()]
        time.sleep(0.05)
    return alive


def wait_for_the_crash_report(supervisor: int, timeout_s: float = 10.0) -> None:
    """Дождаться, пока обвязка заметит падение своего узла и скажет о нём в журнале.

    Узел падает на импорте за доли секунды, обвязка сверяет его раз в ``SUPERVISE_POLL_S`` (0.5 с): вместе —
    около секунды, столько же ждёт ``wait_live_nodes``. На занятой машине остановка приходила раньше строки
    обвязки, и тест падал (песочница, 11.12.2026: 1 раз из 7). Здесь ждём сам факт: у обвязки был потомок и
    его не стало, — и ещё шаг её сверки.
    """
    children = Path(f"/proc/{supervisor}/task/{supervisor}/children")
    started = time.monotonic()
    had_child = False
    while time.monotonic() - started < timeout_s:
        try:
            alive = bool(children.read_text(encoding="utf-8").strip())
        except OSError:
            return
        had_child = had_child or alive
        if had_child and not alive:
            break
        # Потомка не видно две секунды — он упал раньше первой сверки здесь.
        if not had_child and time.monotonic() - started > 2.0:
            break
        time.sleep(0.02)
    time.sleep(1.0)  # два шага сверки обвязки


@linux_only
def test_pose_keeper_that_cannot_run_leaves_rtabmap_alone_and_goes_with_it(tmp_path: Path) -> None:
    script = start_live_script(tmp_path, save_s=0.5, pose_keeper=True)
    supervisors: list = []
    try:
        wait_live_nodes(tmp_path, script)  # узел сторожа падает на импорте — скрипт и «узлы» живы
        supervisors = pose_keeper_supervisors(tmp_path)
        assert len(supervisors) == 1, supervisors
        wait_for_the_crash_report(supervisors[0])
        script.send_signal(signal.SIGTERM)
        code = script.wait(timeout=30)
        saved = (tmp_path / "rtabmap.saved").exists()
        # Обвязка обязана уйти сама по SIGTERM от скрипта. Осталась — убрать до чтения вывода: иначе чтение
        # ждало бы её вечно, а тест висел бы вместо того, чтобы упасть.
        orphans = wait_until_gone(supervisors)
        for pid in orphans:
            kill_quietly(pid)
        finish_live_script(tmp_path, script)
        output = script.stdout.read()
        assert not orphans, f"обвязка сторожа позы пережила скрипт:\n{output}"
        assert code == 143, output
        assert saved, output
        # Узел сторожа упал, обвязка сказала об этом и ждала паузу. На launch и сторожа процессов это не
        # повлияло: скрипт дожил до SIGTERM (wait_live_nodes) и остановил «rtabmap» штатно.
        assert "на стенде нет ROS" in output
        assert "узел сторожа вышел с кодом 1" in output
        assert not (tmp_path / ".last_pose.json").exists()
    finally:
        for pid in supervisors:
            kill_quietly(pid)
        finish_live_script(tmp_path, script)


# ── Узел поправки icp_odom → odom (#6302) ───────────────────────────────────

#: Команда сервиса с узлом поправки: звено шлёт он, а не icp_odometry.
TF_AHEAD_ARGS = ("odom_topic:=/odom", "odom_guess_frame_id:=odom", "publish_tf_odom:=false")


def wait_tf_ahead(tmp_path: Path, script: subprocess.Popen) -> int:
    """Дождаться подставного узла поправки и вернуть его PID."""
    pid = pid_from(tmp_path / "odom_tf_ahead.pid")
    wait_for_names({TF_AHEAD_NAME})
    time.sleep(1.0)  # несколько сверок сторожа при живом узле
    assert script.poll() is None, f"скрипт вышел при живом узле поправки (код {script.returncode})"
    return pid


@linux_only
def test_start_script_runs_the_correction_node_as_a_required_process(tmp_path: Path) -> None:
    script = start_live_script(tmp_path, save_s=0.3, extra_args=TF_AHEAD_ARGS)
    try:
        wait_live_nodes(tmp_path, script)
        tf_ahead = wait_tf_ahead(tmp_path, script)
        # Узлу переданы тема одометрии и кадр колёс из команды сервиса и тема колёсной одометрии (поза колёс без
        # разбора всего /tf, #6552; RTABMAP_WHEEL_ODOM_TOPIC, по умолчанию /diff_drive_controller/odom).
        argv = (tmp_path / "odom_tf_ahead.argv").read_text(encoding="utf-8").splitlines()
        assert argv == [
            "run", "--odom-topic", "/odom", "--guess-frame", "odom", "--wheel-odom-topic", "/diff_drive_controller/odom",
        ], argv
        os.kill(tf_ahead, signal.SIGKILL)  # узел поправки умер: звена нет — навигация стоит
        assert script.wait(timeout=20) != 0
        saved = (tmp_path / "rtabmap.saved").exists()
        finish_live_script(tmp_path, script)
        output = script.stdout.read()
        assert f"нет обязательных процессов: {TF_AHEAD_NAME}" in output, output
        assert "перезапуск контейнера" in output
        assert saved, output  # rtabmap остановлен штатно, база дописана
    finally:
        finish_live_script(tmp_path, script)


@linux_only
def test_docker_stop_takes_the_correction_node_along(tmp_path: Path) -> None:
    script = start_live_script(tmp_path, save_s=0.3, extra_args=TF_AHEAD_ARGS)
    try:
        wait_live_nodes(tmp_path, script)
        tf_ahead = wait_tf_ahead(tmp_path, script)
        script.send_signal(signal.SIGTERM)  # docker stop
        code = script.wait(timeout=30)
        saved = (tmp_path / "rtabmap.saved").exists()
        orphans = wait_until_gone([tf_ahead])
        finish_live_script(tmp_path, script)
        output = script.stdout.read()
        assert code == 143, output
        assert saved, output
        assert not orphans, f"узел поправки пережил скрипт:\n{output}"
    finally:
        finish_live_script(tmp_path, script)


@linux_only
def test_without_the_switch_icp_odometry_keeps_its_own_link(tmp_path: Path) -> None:
    # Без publish_tf_odom:=false звено шлёт icp_odometry, как на Humble: второго издателя не появляется.
    script = start_live_script(tmp_path)
    try:
        wait_live_nodes(tmp_path, script)
        assert not (tmp_path / "odom_tf_ahead.argv").exists()
        assert TF_AHEAD_NAME not in process_guard.running_names()
    finally:
        finish_live_script(tmp_path, script)


def test_start_script_wires_the_correction_node_to_the_switch() -> None:
    script = START_SCRIPT.read_text(encoding="utf-8")
    assert "publish_tf_odom:=false) TF_AHEAD=1 ;;" in script
    assert f"REQUIRED_PROCESSES+=({TF_AHEAD_NAME})" in script
    # Узел стартует до сторожа процессов (иначе $! сторожа был бы не тем) и гасится вместе с ним.
    assert script.index("/scripts/odom_tf_ahead.py run") < script.index("python3 /ros_scripts/process_guard.py run")
    assert 'kill -TERM "$TF_AHEAD_PID"' in script
    # Своя сессия zenoh: конфиг launch wrapper не перезаписывает.
    assert "ZENOH_SESSION_CONFIG_OUT=/tmp/zenoh_session_config_odom_tf_ahead.json5" in script
    # Имя помещается в comm — иначе pgrep -x и сторож его не найдут.
    assert len(TF_AHEAD_NAME) <= process_guard.COMM_LIMIT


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

    # Стартовый скрипт требует rtabmap всегда, icp_odometry — при icp_odometry:=true в команде сервиса, узел поправки
    # icp_odom → odom (#6302) — при publish_tf_odom:=false: тогда звено шлёт только он.
    in_start_script = {"rtabmap"}
    if "icp_odometry:=true" in service["command"]:
        in_start_script.add("icp_odometry")
    if "publish_tf_odom:=false" in service["command"]:
        in_start_script.add(TF_AHEAD_NAME)
    assert in_healthcheck == in_start_script == {"rtabmap", "icp_odometry", TF_AHEAD_NAME}

    # Имена должны помещаться в comm, иначе pgrep -x их не найдёт.
    assert all(len(name) <= process_guard.COMM_LIMIT for name in in_healthcheck)


def test_icp_odometry_logs_from_warn_and_rtabmap_stays_on_info() -> None:
    # #5361: на INFO узел одометрии пишет «Odom: ratio=…» на каждый скан — 10 строк в секунду, 104 из 116 КБ журнала
    # контейнера в минуту (робот, 10.12.2026), 150 МБ в сутки на карту памяти Main Pi.
    service = rtabmap_service()
    # Уровень — из окружения сервиса, по умолчанию warn; в launch его передаёт start_rtabmap.sh. В самой команде
    # сервиса аргумента нет: один источник, и стенд меняет уровень окружением, не переписывая команду.
    assert "RTABMAP_ODOM_LOG_LEVEL=${RTABMAP_ODOM_LOG_LEVEL:-warn}" in service["environment"]
    command = service["command"]
    assert not [argument for argument in command if argument.startswith("odom_log_level:=")]
    script = START_SCRIPT.read_text(encoding="utf-8")
    assert 'ODOM_LOG_LEVEL="${RTABMAP_ODOM_LOG_LEVEL:-warn}"' in script
    assert 'ODOM_LOG_ARGS=("odom_log_level:=$ODOM_LOG_LEVEL")' in script
    # Узел rtabmap остаётся на INFO: по строкам «rtabmap (N): Rate=…» меряют цену обновления — все строки на плате
    # (docker logs rtabmap), каждая сотая — в Loki (ADR-0180).
    assert not [argument for argument in command if argument.startswith("log_level:=")]
    # Аргумент имеет смысл, только пока одометрию поднимает тот же launch.
    assert "icp_odometry:=true" in command


def test_start_script_runs_launch_under_the_guard() -> None:
    script = START_SCRIPT.read_text(encoding="utf-8")
    assert "python3 /ros_scripts/process_guard.py run" in script
    assert "wait -n" in script
    # exec заменил бы оболочку на launch, и следить за узлами стало бы некому.
    assert not re.search(r'^exec "\$@"', script, flags=re.MULTILINE)
    # Сторож лежит в общем каталоге скриптов, а сервис rtabmap этот каталог монтирует.
    assert "../common/scripts:/ros_scripts:ro" in rtabmap_service()["volumes"]


# ── Штатная остановка: сроки и сигнал (#5312) ────────────────────────────────


def stop_timeouts() -> tuple:
    """Сроки launch из стартового скрипта: (до SIGTERM узлу, ещё до SIGKILL), секунды."""
    script = START_SCRIPT.read_text(encoding="utf-8")
    save = re.search(r"^RTABMAP_STOP_SAVE_S=(\d+)$", script, flags=re.MULTILINE)
    kill = re.search(r"^RTABMAP_STOP_KILL_S=(\d+)$", script, flags=re.MULTILINE)
    assert save and kill, "в start_rtabmap.sh нет RTABMAP_STOP_SAVE_S / RTABMAP_STOP_KILL_S"
    return int(save.group(1)), int(kill.group(1))


def grace_seconds(value) -> int:
    match = re.fullmatch(r"(\d+)s", str(value))
    assert match, f"срок остановки должен быть в секундах, например 150s: {value!r}"
    return int(match.group(1))


def test_start_script_stops_launch_with_sigint() -> None:
    script = START_SCRIPT.read_text(encoding="utf-8")
    # launch (Humble) гасит узлы только по SIGINT; SIGTERM убил бы его, а узлы погибли бы с контейнером.
    assert 'kill -INT "$LAUNCH_PID"' in script
    assert 'kill -TERM "$LAUNCH_PID"' not in script
    # Фоновой задаче bash ставит SIGINT в «игнорировать» — launch должен стартовать с действием по умолчанию.
    assert re.search(r"^\s+env --default-signal=INT$", script, flags=re.MULTILINE)
    assert '"sigterm_timeout:=$RTABMAP_STOP_SAVE_S" "sigkill_timeout:=$RTABMAP_STOP_KILL_S"' in script
    # Срок launch до SIGTERM узлу — запас на запись большой карты: умолчание launch (5 с) её обрывало бы.
    save, _kill = stop_timeouts()
    assert save >= 60


def test_stop_grace_period_outlasts_launch_timeouts() -> None:
    save, kill = stop_timeouts()
    grace = grace_seconds(rtabmap_service()["stop_grace_period"])
    # Страж срока в stop_launch убивает launch через save + kill + 10 с: Docker обязан ждать дольше.
    assert grace > save + kill + 10
    # Стенды останавливают rtabmap своими сроками — они не должны быть короче срока сервиса.
    hil_conf = (ROOT / "scripts/hil/hil.conf").read_text(encoding="utf-8")
    hil_stop = re.search(r'^: "\$\{HIL_RESTART_STOP_S:=(\d+)\}"$', hil_conf, flags=re.MULTILINE)
    assert hil_stop and int(hil_stop.group(1)) >= grace
    # compose.loc.yaml несёт теги compose (!reset) — yaml.safe_load его не читает, срок берём из текста сервиса.
    sim_loc = (ROOT / "docker/sim/compose.loc.yaml").read_text(encoding="utf-8")
    sim_grace = re.search(
        r"^  rtabmap:\n(?:    .*\n|\n)*?    stop_grace_period: (\d+s)$", sim_loc, flags=re.MULTILINE
    )
    assert sim_grace and grace_seconds(sim_grace.group(1)) >= grace
    loc_bench = (ROOT / "docker/sim/run_loc_bench.sh").read_text(encoding="utf-8")
    bench_stop = re.search(r'docker stop -t (\d+) "\$SIM_PREFIX-rtabmap"', loc_bench)
    assert bench_stop and int(bench_stop.group(1)) >= grace


def test_rtabmap_base_image_is_pinned_by_digest() -> None:
    dockerfile = (ROOT / "docker/base/Dockerfile.rtabmap").read_text(encoding="utf-8")
    from_lines = [line for line in dockerfile.splitlines() if line.startswith("FROM ")]
    assert len(from_lines) == 1
    assert re.fullmatch(r"FROM introlab3it/rtabmap_ros:[\w.-]+@sha256:[0-9a-f]{64}", from_lines[0]), from_lines[0]
