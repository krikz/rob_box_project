"""Профиль py-spy питоновского узла на плате только чтением: scripts/diagnostics/pyspy_profile.sh (#6925).

Плата подставная: ``ssh`` выполняет скрипт платы здесь же, ``docker`` отвечает из каталога теста (контейнер, его
процессы, запись py-spy), PyPI — файл ``file://`` с колесом, ``/proc`` — каталог с ``NSpid``. Тесты держат то, ради
чего скрипт: узел не останавливается (``--nonblocking``), в его контейнер ничего не кладётся (одноразовый контейнер
в пространстве PID узла, без сети), временный каталог на плате убирается при любом исходе, процесс выбирается
однозначно, колесо сверяется с sha256 из PyPI.
"""

from __future__ import annotations

import hashlib
import io
import json
import os
import platform
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
DIAG = REPO / "scripts" / "diagnostics"
PROFILE = DIAG / "pyspy_profile.sh"
SUMMARY = DIAG / "pyspy_summary.py"

needs_bash = pytest.mark.skipif(shutil.which("bash") is None or os.name == "nt", reason="нужен bash Linux")

FAKE_SSH = r"""#!/bin/bash
# Плата — здесь же: последний аргумент — команда на плате, stdin — её скрипт.
printf '%s\n' "$*" >> "$FAKE_DIR/ssh_calls"
for last; do :; done
exec bash -c "$last"
"""

FAKE_DOCKER = r"""#!/usr/bin/env python3
import json, os, sys
from pathlib import Path

data = Path(os.environ["FAKE_DIR"])
args = sys.argv[1:]
with open(data / "docker_calls", "a", encoding="utf-8") as log:
    log.write(json.dumps(args, ensure_ascii=False) + "\n")
if args[0] == "inspect":
    state = data / f"state_{args[-1]}"
    if not state.exists():
        sys.exit(1)
    print(state.read_text(encoding="utf-8").strip())
elif args[0] == "top":
    sys.stdout.write(data.joinpath(f"top_{args[1]}").read_text(encoding="utf-8"))
elif args[0] == "run":
    mount = args[args.index("-v") + 1].split(":", 1)[0]
    if (data / "record_fails").exists():
        Path(mount, "record.log").write_text("Error: Failed to suspend process\n", encoding="utf-8")
        sys.exit(1)
    Path(mount, "out.txt").write_text(data.joinpath("profile.txt").read_text(encoding="utf-8"), encoding="utf-8")
else:
    sys.exit(f"неожиданная команда docker {args}")
"""

PROFILE_RAW = (
    "thread (1): MainThread;main (node.py:10);spin (rclpy/__init__.py:325);"
    "Executor._wait_for_ready_callbacks (rclpy/executors.py:712) 30\n"
    "thread (1): MainThread;main (node.py:10);spin (rclpy/__init__.py:325);_on_scan (node.py:40) 15\n"
    "thread (1): MainThread;main (node.py:10);spin (rclpy/__init__.py:325);_on_scan (node.py:41) 5\n"
    "thread (2): TransformListener;spin (rclpy/__init__.py:330);_tf_callback (tf2_ros/buffer.py:80) 50\n"
)

PYTHON_NODE = "python3 -m rob_box_teleop.proximity_guard_node --ros-args --log-level info"


@pytest.fixture()
def board(tmp_path: Path):
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    (fake_bin / "ssh").write_text(FAKE_SSH, encoding="utf-8")
    (fake_bin / "docker").write_text(FAKE_DOCKER, encoding="utf-8")
    for tool in fake_bin.iterdir():
        tool.chmod(0o755)
    data = tmp_path / "board"
    data.mkdir()
    board_tmp = tmp_path / "board_tmp"
    board_tmp.mkdir()
    proc = tmp_path / "proc"
    out = tmp_path / "out"
    (data / "profile.txt").write_text(PROFILE_RAW, encoding="utf-8")

    # PyPI: колесо этой машины (на плате — aarch64) с бинарём py-spy внутри.
    arch = platform.machine()
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, "w") as wheel:
        wheel.writestr("py_spy-0.4.4.data/scripts/py-spy", "#!/bin/sh\n")
        wheel.writestr("py_spy-0.4.4.dist-info/METADATA", "Name: py-spy\n")
    wheel_path = tmp_path / f"py_spy-0.4.4-py2.py3-none-manylinux2014_{arch}.whl"
    wheel_path.write_bytes(buffer.getvalue())
    index = tmp_path / "index"

    def pypi(sha256: str | None = None) -> None:
        meta = {"urls": [{
            "packagetype": "bdist_wheel",
            "filename": wheel_path.name,
            "url": wheel_path.as_uri(),
            "digests": {"sha256": sha256 or hashlib.sha256(wheel_path.read_bytes()).hexdigest()},
        }]}
        (index / "py-spy" / "0.4.4").mkdir(parents=True, exist_ok=True)
        (index / "py-spy" / "0.4.4" / "json").write_text(json.dumps(meta), encoding="utf-8")

    def container(name: str, processes: list[tuple[int, int, str]], state: str = "running") -> None:
        """Контейнер: (PID хоста, PID в контейнере, командная строка) каждого процесса."""
        (data / f"state_{name}").write_text(f"{state}|registry/rob_box:{name}-lyrical\n", encoding="utf-8")
        listing = "PID COMMAND\n" + "".join(f"{pid} {args}\n" for pid, _, args in processes)
        (data / f"top_{name}").write_text(listing, encoding="utf-8")
        for pid, inner, _ in processes:
            (proc / str(pid)).mkdir(parents=True, exist_ok=True)
            (proc / str(pid) / "status").write_text(f"Name:\tx\nNSpid:\t{pid}\t{inner}\n", encoding="utf-8")

    def run(*args: str) -> subprocess.CompletedProcess:
        env = dict(
            os.environ,
            PATH=f"{fake_bin}:{os.environ['PATH']}",
            FAKE_DIR=str(data),
            TMPDIR=str(board_tmp),
            PYSPY_INDEX=index.as_uri(),
            PYSPY_PROC_ROOT=str(proc),
        )
        return subprocess.run(
            ["bash", str(PROFILE), *args, "--out", str(out)], capture_output=True, text=True, env=env, timeout=60
        )

    def docker_calls() -> list[list[str]]:
        path = data / "docker_calls"
        return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()] if path.exists() else []

    pypi()
    container("proximity-guard", [(2547920, 1, PYTHON_NODE)])
    run.data, run.out, run.board_tmp = data, out, board_tmp
    run.pypi, run.container, run.docker_calls = pypi, container, docker_calls
    return run


def _record(board) -> list[str]:
    (call,) = [args for args in board.docker_calls() if args[0] == "run"]
    return call


@needs_bash
def test_profile_lands_on_the_pc_and_the_board_keeps_nothing(board) -> None:
    result = board("main", "proximity-guard", "--seconds", "2", "--rate", "50")
    assert result.returncode == 0, result.stderr
    (raw,) = board.out.glob("pyspy_main_proximity-guard_*.txt")
    assert raw.read_text(encoding="utf-8") == PROFILE_RAW
    assert "всего активных 100.0 % ядра" in result.stdout, "сводка: 100 снимков за 2 с × 50 Гц"
    record = _record(board)
    # Одноразовый контейнер в пространстве PID узла, без сети, на образе самого узла.
    assert record[:2] == ["run", "--rm"] and "--pid=container:proximity-guard" in record
    assert record[record.index("--cap-add") + 1] == "SYS_PTRACE" and record[record.index("--network") + 1] == "none"
    assert record[record.index("--entrypoint") + 1] == "/bin/sh" and "registry/rob_box:proximity-guard-lyrical" in record
    command = record[record.index("-c") + 1]
    assert "--nonblocking" in command and "--threads" in command and "--format raw" in command
    assert "chown -R" in command, "файлы записи — владельцу каталога, иначе их не убрать"
    assert record[-4:-1] == ["1", "2", "50"], "PID — внутри контейнера (NSpid), окно и частота"
    assert not any(board.board_tmp.iterdir()), "временный каталог на плате убран"
    assert "ros2@10.1.1.10" in (board.data / "ssh_calls").read_text(encoding="utf-8")


@needs_bash
def test_a_node_name_skips_its_ros2_run_wrapper(board) -> None:
    board.container("nav2", [
        (101, 11, "/bin/bash /scripts/start_nav2_direct.sh"),
        (102, 12, "/opt/robbox-venv/bin/python3 /opt/robbox-venv/bin/ros2 run nav2_planner planner_server --ros-args"),
        (103, 13, "/opt/ros/lyrical/lib/nav2_planner/planner_server --ros-args -r __node:=planner_server"),
    ])
    result = board("main", "nav2", "--node", "planner_server", "--seconds", "1")
    assert result.returncode == 0, result.stderr
    assert _record(board)[-4] == "13"


@needs_bash
def test_a_node_name_in_another_process_arguments_picks_the_program_itself(board) -> None:
    """Мотор 22.12: `--node odom_tf_ahead` ловил и `process_guard.py run rtabmap icp_odometry odom_tf_ahead`."""
    board.container("rtabmap", [
        (401, 41, "/bin/bash /scripts/start_rtabmap.sh ros2 launch rtabmap_launch rtabmap.launch.py"),
        (402, 42, "python3 /scripts/odom_tf_ahead.py run --guess-frame odom"),
        (403, 43, "python3 /ros_scripts/process_guard.py run rtabmap icp_odometry odom_tf_ahead"),
        (404, 44, "/opt/ros/lyrical/lib/rtabmap_odom/icp_odometry --ros-args"),
    ])
    result = board("main", "rtabmap", "--node", "odom_tf_ahead", "--seconds", "1")
    assert result.returncode == 0, result.stderr
    assert _record(board)[-4] == "42"
    # Модуль python (`-m`) — тоже программа.
    board.container("proximity-guard", [
        (501, 51, PYTHON_NODE),
        (502, 52, "python3 /scripts/watch.py --target proximity_guard_node"),
    ])
    assert board("main", "proximity-guard", "--node", "proximity_guard_node", "--seconds", "1").returncode == 0
    assert [args for args in board.docker_calls() if args[0] == "run"][-1][-4] == "51"


@needs_bash
@pytest.mark.parametrize("node", ["", "behavior"])
def test_no_process_or_several_are_refused_with_the_list(board, node: str) -> None:
    board.container("nav2", [
        (201, 21, "python3 /scripts/lifecycle_probe.py --supervise"),
        (202, 22, "/opt/robbox-venv/bin/python3 /scripts/lifecycle_probe.py --watch"),
    ])
    args = ["vision", "nav2", "--seconds", "1"] + (["--node", node] if node else [])
    result = board(*args)
    assert result.returncode == 4
    assert ("нашлось 2" if not node else "нашлось 0") in result.stderr and "lifecycle_probe.py --watch" in result.stderr
    assert not any(args[0] == "run" for args in board.docker_calls()), "без процесса записи нет"
    assert not any(board.board_tmp.iterdir()) and not any(board.out.iterdir())


@needs_bash
def test_a_missing_or_stopped_container_is_code_3(board) -> None:
    assert board("sound", "nope").returncode == 3
    board.container("voice-assistant", [(301, 1, "python3 /x.py")], state="exited")
    result = board("sound", "voice-assistant")
    assert result.returncode == 3 and "в состоянии exited" in result.stderr


@needs_bash
def test_a_wheel_that_does_not_match_pypi_is_not_run(board) -> None:
    board.pypi(sha256="0" * 64)
    result = board("main", "proximity-guard", "--seconds", "1")
    assert result.returncode == 5 and "sha256 не сходится" in result.stderr
    assert not any(args[0] == "run" for args in board.docker_calls())
    assert not any(board.board_tmp.iterdir())


@needs_bash
def test_a_failed_record_is_code_5_and_the_board_is_still_clean(board) -> None:
    (board.data / "record_fails").write_text("", encoding="utf-8")
    result = board("main", "proximity-guard", "--seconds", "1")
    assert result.returncode == 5 and "Failed to suspend process" in result.stderr
    assert not any(board.board_tmp.iterdir()) and not any(board.out.iterdir())


@needs_bash
@pytest.mark.parametrize(
    "args",
    [
        ["kitchen", "nav2"],
        ["main", "nav2; rm -rf /"],
        ["main", "nav2", "--seconds", "0"],
        ["main", "nav2", "--seconds", "301"],
        ["main", "nav2", "--rate", "1000"],
        ["main", "nav2", "--what", "x"],
    ],
)
def test_wrong_arguments_are_code_2_before_any_ssh(board, args: list[str]) -> None:
    assert board(*args).returncode == 2
    assert not (board.data / "ssh_calls").exists()


def test_summary_counts_shares_of_one_core_by_thread_leaf_and_inclusive(tmp_path: Path) -> None:
    raw = tmp_path / "profile.txt"
    raw.write_text(PROFILE_RAW, encoding="utf-8")
    result = subprocess.run(
        [sys.executable, str(SUMMARY), str(raw), "--seconds", "2", "--rate", "50"],
        capture_output=True, text=True, encoding="utf-8", timeout=30,
    )
    assert result.returncode == 0, result.stderr
    out = result.stdout
    assert "окно 2 с × 50 Гц = 100 снимков; всего активных 100.0 % ядра (100 снимков)" in out
    assert "| `thread (2): TransformListener` | 50.0 |" in out and "| `thread (1): MainThread` | 50.0 |" in out
    # Две строки одной функции (_on_scan :40 и :41) — одна функция; номер строки из имени убран.
    assert "| `_on_scan (node.py)` | 20.0 |" in out
    assert "| `spin (rclpy/__init__.py)` | 100.0 |" in out, "включительно: функция в каждом стеке"
    assert "thread (" not in out.split("лист")[1].split("включительно")[0], "кадр потока — не функция"


def test_summary_of_an_empty_profile_is_an_error(tmp_path: Path) -> None:
    raw = tmp_path / "empty.txt"
    raw.write_text("", encoding="utf-8")
    result = subprocess.run(
        [sys.executable, str(SUMMARY), str(raw), "--seconds", "1", "--rate", "1"],
        capture_output=True, text=True, encoding="utf-8", timeout=30,
    )
    assert result.returncode == 1 and "нет строк профиля" in result.stderr


@pytest.mark.skipif(shutil.which("shellcheck") is None, reason="нет shellcheck")
def test_shellcheck_is_clean() -> None:
    result = subprocess.run(
        ["shellcheck", "-S", "warning", str(PROFILE), str(DIAG / "pyspy_board.sh")],
        capture_output=True, text=True, timeout=60,
    )
    assert result.returncode == 0, result.stdout
