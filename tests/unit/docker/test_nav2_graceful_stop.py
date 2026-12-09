"""Штатная остановка Nav2 (#5321).

``docker stop nav2`` шлёт SIGTERM скрипту ``start_nav2_direct.sh`` — он PID 1 контейнера. Обработчика не было:
узлы работали до SIGKILL по сроку docker (HIL 09.12: ``hil.sh restart nav2`` ждал все 150 с) и не проходили
deactivate/cleanup.

Проверяется весь скрипт на подставном ``ros2``, без робота и без Docker:

* SIGTERM скрипту — каждый «узел» получил SIGTERM, закончил «остановку», и только потом скрипт вышел;
* сигнал идёт узлу, а не обёртке ``ros2 run``: обёртка Humble ребёнку его не передаёт;
* устройство обработчика в самом скрипте (эта часть идёт и на Windows).

Что настоящие узлы Nav2 по SIGTERM выходят за секунды, показывает ``time docker stop nav2`` на роботе.
"""

from __future__ import annotations

import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
START_SCRIPT = ROOT / "docker" / "main" / "scripts" / "nav2" / "start_nav2_direct.sh"
COMMON = ROOT / "docker" / "common"

BASH = shutil.which("bash")
linux_only = pytest.mark.skipif(sys.platform != "linux" or BASH is None, reason="нужны Linux /proc и bash")

#: Узлы, которые скрипт поднимает без зон скорости (имена исполняемых файлов из команд ``ros2 run``).
NODES = (
    "lifecycle_manager",
    "controller_server",
    "planner_server",
    "bt_navigator",
    "behavior_server",
    "waypoint_follower",
    "velocity_smoother",
    "smoother_server",
)

#: Подставной узел: по SIGTERM DUMMY_STOP_S секунд «проходит deactivate» и ставит метку, как rclcpp-узел.
#: SIGINT не слушает: фоновой задаче неинтерактивный bash ставит его в «игнорировать».
FAKE_NODE = r"""
import os, signal, sys, time
name = sys.argv[1]
stopped = []
signal.signal(signal.SIGTERM, lambda *_: stopped.append(1))
with open(os.path.join(os.environ["DUMMY_DIR"], name + ".pid"), "w") as handle:
    handle.write(str(os.getpid()))
while not stopped:
    time.sleep(0.02)
time.sleep(float(os.environ.get("DUMMY_STOP_S", "0")))
with open(os.path.join(os.environ["DUMMY_DIR"], name + ".stopped"), "w") as handle:
    handle.write("stopped\n")
"""

#: Подставной ``ros2``. ``topic list`` отвечает, что /odom есть. ``run`` — как обёртка Humble: поднимает узел
#: ребёнком и ждёт его, сигналов ему не передаёт (SIGTERM самой обёртке убивает её, узел остаётся сиротой).
FAKE_ROS2 = r"""#!/usr/bin/env python3
import os, subprocess, sys
if sys.argv[1:3] == ["topic", "list"]:
    print("/odom")
    sys.exit(0)
if sys.argv[1] == "run":
    node = subprocess.Popen([sys.executable, "-c", os.environ["FAKE_NODE"], sys.argv[3]])
    sys.exit(node.wait())
sys.exit(2)
"""

#: Скрипт вне контейнера: setup.bash ROS не нужен, /ros_scripts берётся из репозитория, сторож healthcheck
#: (python3 /scripts/lifecycle_probe.py) заменён строкой в выводе.
PRELUDE = r"""
source() {
    case "$1" in
        /opt/ros/*) return 0 ;;
        /ros_scripts/*) builtin source "$REPO_COMMON/scripts/${1#/ros_scripts/}" ;;
        *) builtin source "$@" ;;
    esac
}
python3() {
    echo "RUN: python3 $*"
}
export PATH="$DUMMY_DIR/bin:$PATH"
. "$SCRIPT"
"""


def start_script(tmp_path: Path, stop_s: float) -> subprocess.Popen:
    fake_ros2 = tmp_path / "bin" / "ros2"
    fake_ros2.parent.mkdir()
    fake_ros2.write_text(FAKE_ROS2, encoding="utf-8")
    fake_ros2.chmod(0o755)
    env = {
        **os.environ,
        "SCRIPT": START_SCRIPT.as_posix(),
        "REPO_COMMON": COMMON.as_posix(),
        "FAKE_NODE": FAKE_NODE,
        "DUMMY_DIR": tmp_path.as_posix(),
        "DUMMY_STOP_S": str(stop_s),
    }
    for switch in ("USE_SIM_TIME", "NAV2_PARAMS_OVERLAYS", "NAV2_SPEED_MASK_YAML", "NAV2_SMOOTH_CMD_VEL"):
        env.pop(switch, None)
    return subprocess.Popen(
        [BASH, "-c", PRELUDE],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        encoding="utf-8",
    )


def node_pids(tmp_path: Path, timeout_s: float = 20.0) -> dict:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        files = {name: tmp_path / f"{name}.pid" for name in NODES}
        if all(path.exists() and path.read_text(encoding="utf-8").strip() for path in files.values()):
            return {name: int(path.read_text(encoding="utf-8")) for name, path in files.items()}
        time.sleep(0.05)
    raise AssertionError(f"узлы не поднялись: есть {sorted(path.name for path in tmp_path.glob('*.pid'))}")


def clean_up(tmp_path: Path, script: subprocess.Popen) -> None:
    for pid_file in tmp_path.glob("*.pid"):
        try:
            os.kill(int(pid_file.read_text(encoding="utf-8")), signal.SIGKILL)
        except (ProcessLookupError, ValueError):
            pass
    if script.poll() is None:
        script.kill()
        script.wait(timeout=10)


@linux_only
def test_docker_stop_lets_every_node_finish(tmp_path: Path) -> None:
    stop_s = 0.7
    script = start_script(tmp_path, stop_s)
    try:
        node_pids(tmp_path)
        time.sleep(0.5)  # скрипт дошёл до своего wait
        assert script.poll() is None, script.stdout.read()
        asked = time.monotonic()
        script.send_signal(signal.SIGTERM)  # docker stop: SIGTERM процессу PID 1 контейнера
        code = script.wait(timeout=20)
        took = time.monotonic() - asked
        stopped = sorted(path.stem for path in tmp_path.glob("*.stopped"))
        # Узлы, если остались, убрать до чтения вывода: сирота держал бы stdout теста открытым.
        clean_up(tmp_path, script)
        output = script.stdout.read()
        assert code == 143, output
        # Каждый узел получил SIGTERM и закончил остановку раньше, чем скрипт (а с ним контейнер) вышел.
        assert stopped == sorted(NODES), f"скрипт вышел за {took:.2f} с, остановились: {stopped}\n{output}"
        assert took >= stop_s, f"скрипт вышел за {took:.2f} с — не дождался остановки узлов ({stop_s} с)"
        assert "остановка: SIGTERM узлам Nav2" in output
        assert "узлы Nav2 вышли" in output
    finally:
        clean_up(tmp_path, script)


def test_stop_handler_signals_nodes_not_wrappers() -> None:
    """Устройство обработчика: сигнал — детям обёрток, обёртки ждёт ``wait``; ловушка стоит до первого узла."""
    text = START_SCRIPT.read_text(encoding="utf-8")
    code = "\n".join(line for line in text.splitlines() if not line.strip().startswith("#"))
    handler = code[code.index("stop_nodes() {"):code.index("trap stop_nodes TERM INT")]
    # Повторный сигнал во время остановки её не обрывает.
    assert "trap '' TERM INT" in handler
    assert 'pkill -TERM -P "$wrapper"' in handler
    assert "for wrapper in $(jobs -p); do" in handler
    # Обёртке сигнал уходит, только когда детей у неё нет: убитая раньше узла, она осиротила бы его.
    assert 'if ! pkill -TERM -P "$wrapper" 2>/dev/null; then' in handler
    assert handler.index('pkill -TERM -P "$wrapper"') < handler.index('kill -TERM "$wrapper"')
    assert handler.index("done") < handler.index("wait") < handler.index("exit 143")
    # Ловушка стоит до запуска первого узла, а узлы запускаются фоновыми задачами этого же скрипта.
    assert code.index("trap stop_nodes TERM INT") < code.index("ros2 run nav2_lifecycle_manager lifecycle_manager")
    # Сторож healthcheck по-прежнему снят с учёта: wait его не ждёт, сигнал ему не нужен.
    assert 'disown "$!"' in code
    assert code.rstrip().endswith("wait")
