"""Узел консоли создаётся целиком под настоящим rclpy (#5660), а его процесс работает и чисто выходит (#2618).

13.12.2026 образ ``quest`` ушёл на робота с конструктором, который падал на старте:
``AttributeError: 'QuestNode' object has no attribute 'bridge'`` - мост брался раньше, чем создан.
Контейнер ``rob-box-quest`` перезапускался по кругу, консоль робота не работала, пока не выкатили правку.
CI при этом был зелёный: ни один тест не вызывал ``QuestNode()``. Тесты узла работают поверх заглушек ROS
из ``conftest.py`` (у заглушки ``Node`` нет ни одного метода) и до конструктора не доходят.

Тестов два, оба - в отдельном процессе Python, под настоящим ``rclpy``:

* конструктор исполняется целиком, а колбэки всех таймеров узла - без параметров: колбэку с параметром
  ``EventsExecutor`` передаёт ``TimerInfo``;
* ``python3 -m rob_box_quest.quest_node`` - та самая ``main()`` с её исполнителем: сервер отвечает, одометрия
  «робота» из соседнего процесса до узла доходит, таймеры узел не роняют, по SIGTERM процесс выходит с кодом 0
  (так контейнер останавливает ``docker stop``).

В CI они идут в задании «Unit Tests (ROS2 Lyrical)»: там собрано рабочее пространство и подключён
``install/setup.bash``.

Рядом лежит ``test_quest_node_init_order.py``: он по исходнику ловит чтение атрибута до его создания и идёт
на любой машине. Тесты здесь ловят любое исключение, но только там, где есть ROS.

Пропуск разрешён только без окружения ROS (нет переменной ``ROS_DISTRO``). В окружении ROS пропуска нет:
если там не импортируется ``rclpy``, сообщения или сам пакет, тест падает и показывает причину.

Запуск вручную, в окружении с ROS и собранным пакетом::

    python3 -m pytest src/rob_box_quest/test/unit/test_quest_node_constructs.py -q
"""

import http.client
import json
import os
import re
import signal
import socket
import subprocess
import sys
import time

import pytest

CONSTRUCTED_MARK = "QUEST_NODE_CONSTRUCTED"
DESTROYED_MARK = "QUEST_NODE_DESTROYED"
TIMER_MARK = "TIMER_CALLBACK_WITH_PARAMETERS"
CONSTRUCT_TIMEOUT_S = 90
ANSI_COLOUR = re.compile(r"\x1b\[[0-9;]*m")

# Процесс консоли: сколько ждём ответа сервера вместе с одометрией «робота» и сколько - выхода по SIGTERM.
HEARD_TIMEOUT_S = 60.0
STOP_TIMEOUT_S = 15.0
# Сколько узел живёт после этого: таймеры с периодом 1 с успевают сработать дважды.
TIMERS_RUN_S = 2.5

CONSTRUCT_SCRIPT = f"""
import inspect

import rclpy

from rob_box_quest.quest_node import QuestNode

rclpy.init()
try:
    node = QuestNode()
    print("{CONSTRUCTED_MARK}", flush=True)
    for timer in node.timers:
        if inspect.signature(timer.callback).parameters:
            print("{TIMER_MARK}", timer.callback, flush=True)
    node.destroy_node()
    print("{DESTROYED_MARK}", flush=True)
finally:
    rclpy.shutdown()
"""

# «Робот» для процесса консоли: шлёт одометрию, пока его не остановят.
ROBOT_SCRIPT = """
import time

import rclpy
from nav_msgs.msg import Odometry

rclpy.init()
node = rclpy.create_node("quest_test_robot")
publisher = node.create_publisher(Odometry, "/odom", 10)
while rclpy.ok():
    publisher.publish(Odometry())
    time.sleep(0.05)
"""


def _require_ros() -> None:
    if not os.environ.get("ROS_DISTRO"):
        pytest.skip("нет окружения ROS (переменная ROS_DISTRO не задана): узел проверяет задание CI с ROS")


def _as_text(captured) -> str:
    """Вывод из TimeoutExpired: байты, строка или None - зависит от платформы."""
    if captured is None:
        return ""
    if isinstance(captured, bytes):
        return captured.decode("utf-8", "replace")
    return captured


def _shown(output: str, limit: int = 40) -> str:
    """Хвост вывода для сообщения об ошибке. Строку с PIN сеанса в журнал CI не несём."""
    lines = [ANSI_COLOUR.sub("", line) for line in output.splitlines() if "PIN" not in line]
    return "\n".join(lines[-limit:])


def test_quest_node_constructs_and_shuts_down_under_real_rclpy():
    _require_ros()

    try:
        result = subprocess.run(
            [sys.executable, "-c", CONSTRUCT_SCRIPT],
            capture_output=True,
            text=True,
            timeout=CONSTRUCT_TIMEOUT_S,
            check=False,
        )
    except subprocess.TimeoutExpired as error:
        output = _as_text(error.stdout) + _as_text(error.stderr)
        pytest.fail(
            f"QuestNode() не создался за {CONSTRUCT_TIMEOUT_S} с. Хвост вывода:\n{_shown(output)}", pytrace=False
        )

    output = result.stdout + result.stderr
    if CONSTRUCTED_MARK not in result.stdout:
        pytest.fail(
            f"конструктор QuestNode упал (код выхода {result.returncode}). Хвост вывода:\n{_shown(output)}",
            pytrace=False,
        )
    if DESTROYED_MARK not in result.stdout:
        pytest.fail(
            f"QuestNode создался, но destroy_node() упал (код выхода {result.returncode}). "
            f"Хвост вывода:\n{_shown(output)}",
            pytrace=False,
        )
    if result.returncode != 0:
        pytest.fail(
            f"узел создан и разобран, но процесс вышел с кодом {result.returncode}. Хвост вывода:\n{_shown(output)}",
            pytrace=False,
        )
    with_parameters = [line for line in result.stdout.splitlines() if line.startswith(TIMER_MARK)]
    if with_parameters:
        pytest.fail(
            "EventsExecutor передаст в эти колбэки таймеров TimerInfo, сделайте их без параметров:\n"
            + "\n".join(with_parameters),
            pytrace=False,
        )


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def _robot_age_ms(port: int):
    """Как давно консоль слышала робота, по её ``/healthz``. ``None`` - сервер ещё не отвечает, ``-1`` - не слышала."""
    connection = http.client.HTTPConnection("127.0.0.1", port, timeout=2.0)
    try:
        connection.request("GET", "/healthz")
        return json.loads(connection.getresponse().read())["robot"]["age_ms"]
    except OSError:
        return None
    finally:
        connection.close()


def test_quest_node_process_hears_the_robot_and_stops_on_sigterm(tmp_path):
    _require_ros()
    port = _free_port()
    # Свой домен ROS: соседние тесты CI идут одновременно, и чужую одометрию этот узел слышать не должен.
    environment = dict(os.environ, ROS_DOMAIN_ID=str(os.getpid() % 100 + 1))
    command = [sys.executable, "-m", "rob_box_quest.quest_node", "--ros-args"]
    command += ["-p", "ws_host:=127.0.0.1", "-p", f"ws_port:={port}"]
    journal = tmp_path / "quest_node.log"

    age_ms = None
    alive = False
    exit_code = None
    with journal.open("wb") as sink:
        console = subprocess.Popen(
            command, env=environment, stdin=subprocess.DEVNULL, stdout=sink, stderr=subprocess.STDOUT
        )
        robot = subprocess.Popen(
            [sys.executable, "-c", ROBOT_SCRIPT],
            env=environment,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        try:
            deadline = time.monotonic() + HEARD_TIMEOUT_S
            while console.poll() is None and time.monotonic() < deadline:
                age_ms = _robot_age_ms(port)
                if age_ms is not None and age_ms >= 0:
                    break
                time.sleep(0.2)
            time.sleep(TIMERS_RUN_S)
            alive = console.poll() is None
            if alive:
                console.send_signal(signal.SIGTERM)
            try:
                exit_code = console.wait(timeout=STOP_TIMEOUT_S)
            except subprocess.TimeoutExpired:
                exit_code = None
        finally:
            for process in (robot, console):
                if process.poll() is None:
                    process.kill()
                process.wait()

    tail = f"Хвост вывода:\n{_shown(journal.read_text(encoding='utf-8', errors='replace'))}"
    if not alive:
        pytest.fail(f"процесс консоли вышел сам с кодом {exit_code}. {tail}", pytrace=False)
    if age_ms is None:
        pytest.fail(f"сервер консоли не ответил за {HEARD_TIMEOUT_S:.0f} с. {tail}", pytrace=False)
    if age_ms < 0:
        pytest.fail(f"одометрия робота не дошла до узла за {HEARD_TIMEOUT_S:.0f} с. {tail}", pytrace=False)
    if exit_code is None:
        pytest.fail(f"по SIGTERM консоль не вышла за {STOP_TIMEOUT_S:.0f} с. {tail}", pytrace=False)
    if exit_code != 0:
        pytest.fail(f"по SIGTERM консоль вышла с кодом {exit_code}, а не 0. {tail}", pytrace=False)
