"""Штатная остановка Nav2 (#5321).

``docker stop nav2`` шлёт SIGTERM скрипту ``start_nav2_direct.sh`` — он PID 1 контейнера. Обработчика не было:
узлы работали до SIGKILL по сроку docker (HIL 09.12: ``hil.sh restart nav2`` ждал все 150 с) и не проходили
deactivate/cleanup.

Проверяется весь скрипт на подставном ``ros2``, без робота и без Docker:

* SIGTERM скрипту — каждый «узел» получил SIGTERM, закончил «остановку», и только потом скрипт вышел;
* сигнал идёт узлу, а не обёртке ``ros2 run``: обёртка Humble ребёнку его не передаёт;
* узел, который по SIGTERM не выходит (#5360), получает SIGKILL по сроку самого скрипта, с именем в журнале;
* устройство обработчика в самом скрипте (эта часть идёт и на Windows).

Что настоящие узлы Nav2 по SIGTERM выходят за секунды, показывает ``time docker stop nav2`` на роботе.
"""

from __future__ import annotations

import os
import re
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
#: SIGINT не слушает: фоновой задаче неинтерактивный bash ставит его в «игнорировать». Имя из DUMMY_DEAF —
#: узел, который SIGTERM получил, но не выходит: как controller_server, не закрывший сессию zenoh (#5360).
FAKE_NODE = r"""
import os, signal, sys, time
name = sys.argv[1]
stopped = []
signal.signal(signal.SIGTERM, lambda *_: stopped.append(1))
with open(os.path.join(os.environ["DUMMY_DIR"], name + ".pid"), "w") as handle:
    handle.write(str(os.getpid()))
while not stopped:
    time.sleep(0.02)
while name in os.environ.get("DUMMY_DEAF", "").split(","):
    time.sleep(0.02)
time.sleep(float(os.environ.get("DUMMY_STOP_S", "0")))
with open(os.path.join(os.environ["DUMMY_DIR"], name + ".stopped"), "w") as handle:
    handle.write("stopped\n")
"""

#: Подставной ``ros2``. ``topic list`` отвечает, что /odom есть, и пишет свой вызов в graph_calls.log.
#: ``run`` — как обёртка Humble: поднимает узел
#: ребёнком и ждёт его, сигналов ему не передаёт (SIGTERM самой обёртке убивает её, узел остаётся сиротой).
#: Узел запускается под своим именем (ссылка на интерпретатор): у настоящего узла первое слово командной
#: строки — путь к исполняемому файлу, по нему скрипт и называет того, кто не вышел.
FAKE_ROS2 = r"""#!/usr/bin/env python3
import os, subprocess, sys
if sys.argv[1:3] == ["topic", "list"]:
    with open(os.path.join(os.environ["DUMMY_DIR"], "graph_calls.log"), "a", encoding="utf-8") as log:
        log.write(os.environ.get("VIA_ROS_TOOL", "мимо ros_tool.sh") + ": ros2 " + " ".join(sys.argv[1:]) + "\n")
    if os.environ.get("DUMMY_GRAPH_FAIL"):
        print("Error opening session: Unable to connect", file=sys.stderr)
        sys.exit(1)
    print("/rosout" if os.environ.get("DUMMY_NO_ODOM") else "/odom")
    sys.exit(0)
if sys.argv[1] == "run":
    link = os.path.join(os.environ["DUMMY_DIR"], "lib", sys.argv[3])
    os.makedirs(os.path.dirname(link), exist_ok=True)
    if not os.path.lexists(link):
        os.symlink(sys.executable, link)
    node = subprocess.Popen([link, "-c", os.environ["FAKE_NODE"], sys.argv[3]])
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
# Команда-инструмент вне контейнера: сессия zenoh не нужна, команда идёт как есть. bash вне режима POSIX ищет
# функцию и для имени с косой чертой.
function /ros_scripts/ros_tool.sh { VIA_ROS_TOOL="через ros_tool.sh" "$@"; }
export PATH="$DUMMY_DIR/bin:$PATH"
. "$SCRIPT"
"""


def start_script(tmp_path: Path, stop_s: float, **extra: str) -> subprocess.Popen:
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
    for switch in (
        "USE_SIM_TIME",
        "NAV2_PARAMS_OVERLAYS",
        "NAV2_SPEED_MASK_YAML",
        "NAV2_SMOOTH_CMD_VEL",
        "NAV2_BEHAVIOR_BARE_FOOTPRINT",
        "NAV2_SPEED_OVERLAY",
        "TOF_SENSORS",
        "NAV2_STOP_WAIT_S",
        "NAV2_ODOM_WAIT_S",
        "DUMMY_DEAF",
        "DUMMY_NO_ODOM",
        "DUMMY_GRAPH_FAIL",
    ):
        env.pop(switch, None)
    env.update(extra)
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


@linux_only
def test_odom_wait_reads_the_graph_once_through_the_tool_and_without_the_ros2_daemon(tmp_path: Path) -> None:
    """Ожидание /odom не запускает демон ros2 в контейнере nav2 (#5516).

    Простой ``ros2 topic list`` запускал демон: он жил до пересоздания контейнера. Команда идёт через ros_tool.sh
    (режим client, без своих /parameter_events) и с ключом --no-daemon. Тема есть — вызов один.
    """
    script = start_script(tmp_path, 0.0)
    try:
        node_pids(tmp_path)
        calls = (tmp_path / "graph_calls.log").read_text(encoding="utf-8").splitlines()
        assert calls == ["через ros_tool.sh: ros2 topic list --no-daemon"], calls
    finally:
        clean_up(tmp_path, script)


@linux_only
def test_missing_odom_delays_the_start_by_the_deadline_and_no_longer(tmp_path: Path) -> None:
    """Темы /odom нет: скрипт ждёт свой срок по часам, предупреждает и поднимает узлы."""
    started = time.monotonic()
    script = start_script(tmp_path, 0.0, DUMMY_NO_ODOM="1", NAV2_ODOM_WAIT_S="2")
    try:
        node_pids(tmp_path)
        waited = time.monotonic() - started
        calls = (tmp_path / "graph_calls.log").read_text(encoding="utf-8").splitlines()
        clean_up(tmp_path, script)
        output = script.stdout.read()
        assert "WARNING: /odom topic not found after 2s — starting Nav2 anyway" in output, output
        assert "✓ /odom topic found" not in output
        assert "список тем не прочитан" not in output, "список прочитан, темы в нём нет — это другой случай"
        assert 2.0 <= waited < 12.0, f"узлы поднялись через {waited:.1f} с при сроке 2 с"
        assert len(calls) >= 2 and set(calls) == {"через ros_tool.sh: ros2 topic list --no-daemon"}, calls
    finally:
        clean_up(tmp_path, script)


@linux_only
def test_graph_that_cannot_be_read_is_named_apart_from_a_missing_topic(tmp_path: Path) -> None:
    """Инструмент не прочитал граф (роутер платы недоступен): журнал говорит это, а не только «темы нет».

    stderr пробы закрыт, чтобы строка ошибки zenoh не попала в журнал службы: проверка журналов деплоя считает её
    критической. Поэтому отказ инструмента скрипт называет сам.
    """
    script = start_script(tmp_path, 0.0, DUMMY_GRAPH_FAIL="1", NAV2_ODOM_WAIT_S="2")
    try:
        node_pids(tmp_path)
        clean_up(tmp_path, script)
        output = script.stdout.read()
        assert "WARNING: /odom topic not found after 2s — starting Nav2 anyway" in output, output
        assert "WARNING: список тем не прочитан" in output, output
        assert "Unable to connect" not in output, "ошибка zenoh из пробы в журнал службы не идёт"
    finally:
        clean_up(tmp_path, script)


def process_is_gone(pid: int, timeout_s: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return True
        # Зомби (родитель — тестовый процесс не бывает, но сирота ждёт init) тоже считается ушедшим.
        try:
            if Path(f"/proc/{pid}/stat").read_text(encoding="utf-8").split(")")[-1].split()[0] == "Z":
                return True
        except OSError:
            return True
        time.sleep(0.05)
    return False


@linux_only
def test_node_that_does_not_exit_is_killed_by_the_script_own_deadline_and_named(tmp_path: Path) -> None:
    # #5360: в двух деплоях controller_server получил SIGTERM, но не закрыл сессию zenoh и не вышел. Скрипт ждал
    # его без срока, контейнер убивал docker через 10–20 с, и кто не вышел — в журнале не было.
    wait_s = 2
    script = start_script(tmp_path, 0.2, NAV2_STOP_WAIT_S=str(wait_s), DUMMY_DEAF="controller_server")
    try:
        pids = node_pids(tmp_path)
        time.sleep(0.5)  # скрипт дошёл до своего wait
        assert script.poll() is None, script.stdout.read()
        asked = time.monotonic()
        script.send_signal(signal.SIGTERM)
        code = script.wait(timeout=20)
        took = time.monotonic() - asked
        stopped = sorted(path.stem for path in tmp_path.glob("*.stopped"))
        deaf_is_gone = process_is_gone(pids["controller_server"])
        clean_up(tmp_path, script)
        output = script.stdout.read()
        assert code == 143, output
        # Остальные семь узлов остановились штатно, глухой — убит.
        assert stopped == sorted(set(NODES) - {"controller_server"}), output
        assert deaf_is_gone, output
        assert f"не вышли за {wait_s} с после SIGTERM: controller_server — SIGKILL" in output
        assert "узлы Nav2 вышли" not in output
        # Ждали свой срок, а не срок docker: целые секунды bash дают до секунды сверху.
        assert wait_s - 1 <= took < wait_s + 3, f"скрипт вышел за {took:.2f} с\n{output}"
    finally:
        clean_up(tmp_path, script)


def test_script_own_deadline_is_shorter_than_docker_stop_and_longer_than_a_normal_stop() -> None:
    yaml = pytest.importorskip("yaml")
    text = START_SCRIPT.read_text(encoding="utf-8")
    default = re.search(r'^NAV2_STOP_WAIT_S="\$\{NAV2_STOP_WAIT_S:-(\d+)\}"$', text, flags=re.MULTILINE)
    assert default, "срок ожидания узлов задан одной строкой с переопределением из окружения"
    wait_s = int(default.group(1))
    # Обычная остановка — 0.7–1.3 с (Loki, 17 остановок 09–10.12.2026): срок с запасом в несколько раз.
    assert wait_s >= 4
    # У сервиса nav2 своего stop_grace_period нет — docker stop даёт 10 с. Скрипт обязан успеть сам, с запасом
    # на SIGKILL и выход.
    compose = yaml.safe_load((ROOT / "docker/main/docker-compose.yaml").read_text(encoding="utf-8"))
    grace = compose["services"]["nav2"].get("stop_grace_period", "10s")
    assert grace.endswith("s") and wait_s + 2 <= int(grace[:-1])


def test_stop_handler_signals_nodes_not_wrappers() -> None:
    """Устройство обработчика: сигнал — детям обёрток, обёртки ждёт ``wait``; ловушка стоит до первого узла."""
    text = START_SCRIPT.read_text(encoding="utf-8")
    code = "\n".join(line for line in text.splitlines() if not line.strip().startswith("#"))
    handler = code[code.index("stop_nodes() {") : code.index("trap stop_nodes TERM INT")]
    # Повторный сигнал во время остановки её не обрывает.
    assert "trap '' TERM INT" in handler
    assert 'pkill -TERM -P "$wrapper"' in handler
    assert "for wrapper in $(jobs -p); do" in handler
    # Обёртке сигнал уходит, только когда детей у неё нет: убитая раньше узла, она осиротила бы его.
    assert 'if ! pkill -TERM -P "$wrapper" 2>/dev/null; then' in handler
    assert handler.index('pkill -TERM -P "$wrapper"') < handler.index('kill -TERM "$wrapper"')
    # Сначала сигнал всем, потом ожидание со сроком, и только по сроку — SIGKILL тем, кто остался.
    assert handler.index('pkill -TERM -P "$wrapper"') < handler.index("jobs -pr") < handler.index("SIGKILL")
    assert handler.index('pkill -KILL -P "$wrapper"') > handler.index('echo "[start_nav2_direct.sh] не вышли за')
    assert handler.count("exit 143") == 2 and handler.rstrip().endswith("exit 143\n}")
    # Ловушка стоит до запуска первого узла, а узлы запускаются фоновыми задачами этого же скрипта.
    assert code.index("trap stop_nodes TERM INT") < code.index("ros2 run nav2_lifecycle_manager lifecycle_manager")
    # Сторож healthcheck по-прежнему снят с учёта: wait его не ждёт, сигнал ему не нужен.
    assert 'disown "$!"' in code
    assert code.rstrip().endswith("wait")
