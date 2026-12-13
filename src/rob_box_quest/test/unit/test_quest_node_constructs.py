"""Узел консоли создаётся целиком под настоящим rclpy (#5660).

13.12.2026 образ ``quest`` ушёл на робота с конструктором, который падал на старте:
``AttributeError: 'QuestNode' object has no attribute 'bridge'`` - мост брался раньше, чем создан.
Контейнер ``rob-box-quest`` перезапускался по кругу, консоль робота не работала, пока не выкатили правку.
CI при этом был зелёный: ни один тест не вызывал ``QuestNode()``. Тесты узла работают поверх заглушек ROS
из ``conftest.py`` (у заглушки ``Node`` нет ни одного метода) и до конструктора не доходят.

Этот тест вызывает конструктор целиком, в отдельном процессе Python, под настоящим ``rclpy``. В CI он идёт
в задании «Unit Tests (ROS2 Humble)»: там собрано рабочее пространство и подключён ``install/setup.bash``.

Рядом лежит ``test_quest_node_init_order.py``: он по исходнику ловит чтение атрибута до его создания и идёт
на любой машине. Этот тест исполняет конструктор и ловит любое исключение в нём, но только там, где есть ROS.

Пропуск разрешён только без окружения ROS (нет переменной ``ROS_DISTRO``). В окружении ROS пропуска нет:
если там не импортируется ``rclpy``, сообщения или сам пакет, тест падает и показывает причину.

Запуск вручную, в окружении с ROS и собранным пакетом::

    python3 -m pytest src/rob_box_quest/test/unit/test_quest_node_constructs.py -q
"""

import os
import re
import subprocess
import sys

import pytest

CONSTRUCTED_MARK = "QUEST_NODE_CONSTRUCTED"
DESTROYED_MARK = "QUEST_NODE_DESTROYED"
CONSTRUCT_TIMEOUT_S = 90
ANSI_COLOUR = re.compile(r"\x1b\[[0-9;]*m")

CONSTRUCT_SCRIPT = f"""
import rclpy

from rob_box_quest.quest_node import QuestNode

rclpy.init()
try:
    node = QuestNode()
    print("{CONSTRUCTED_MARK}", flush=True)
    node.destroy_node()
    print("{DESTROYED_MARK}", flush=True)
finally:
    rclpy.shutdown()
"""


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
    if not os.environ.get("ROS_DISTRO"):
        pytest.skip("нет окружения ROS (переменная ROS_DISTRO не задана): конструктор проверяет задание CI с ROS")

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
