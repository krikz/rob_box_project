#!/usr/bin/env python3
# Copyright 2026 krikz (Rob Box Project)
#
# Licensed under the MIT License. See LICENSE for details.
"""Pytest configuration for the top-level ``test/`` directory.

Тесты пакета лежат в ``test/unit/**`` и идут без ROS, на общих заглушках (``ros_stubs.py``).

До 21.12.2026 корень ``test/`` держал ещё 18 файлов ``test_*.py`` на настоящем ``rclpy``, и этот conftest выключал
их сбор (``collect_ignore_glob``: «гонять на роботе»). На роботе их никто не гонял, CI их не видел, и они гнили
(опись ``docs/research/2026-12-20-lyrical-cleanup-inventory.md``, §4.4). Живое перенесено в ``test/unit``, мёртвое
удалено, запрет сбора снят: файл, положенный в корень ``test/``, CI теперь соберёт и запустит, как любой другой.
"""

import os
import sys
from pathlib import Path

# Каталог тулов - данные продукта (#4932 шаг 3): хосты на роботе читают /config/tool_catalog.json (env
# ROB_BOX_TOOL_CATALOG в compose), тесты - тот же файл из чекаута (CI test_ws: ROB_BOX_REPO_ROOT). Ставится ДО
# импорта ядра: rob_box_core.tool_catalog читает каталог на импорте. Заданный снаружи env не трогаем; файла нет -
# каталог пакета ядра.
_TOOL_CATALOG = (
    Path(os.environ.get("ROB_BOX_REPO_ROOT") or Path(__file__).resolve().parents[3])
    / "docker" / "sound" / "config" / "tool_catalog.json"
)
if _TOOL_CATALOG.is_file():
    os.environ.setdefault("ROB_BOX_TOOL_CATALOG", str(_TOOL_CATALOG))

# ``from ros_stubs import ...`` должно работать из любого каталога тестов.
sys.path.insert(0, str(Path(__file__).resolve().parent))

# ADR-0150 PR-2: ``rob_box_dialog_msgs`` (rosidl) без ROS не собирается;
# заглушка строится из настоящих ``.msg`` и ставится до импорта любых нод.
from rob_box_core.msg_stub import install_dialog_msgs_stub  # noqa: E402

install_dialog_msgs_stub()

# ADR-0167 Ш1б: хосты робота (dialog_node, stt_node) грузят профиль продукта строго (``robot_profile.path()``,
# в контейнере /config/assistant.yaml). В тестах - тот же профиль из чекаута; заданный снаружи env не трогаем.
import os as _os  # noqa: E402

_ROBOT_PROFILE = Path(__file__).resolve().parents[3] / "docker" / "sound" / "config" / "assistant.yaml"
_os.environ.setdefault("ROB_BOX_PROFILE", str(_ROBOT_PROFILE))

import pytest  # noqa: E402

from rob_box_dialog import knowledge as _kn  # noqa: E402
from rob_box_dialog import owners as _ow  # noqa: E402
from voice_robot_wake import ROBOT_OWNERS as _ROBOT_OWNERS  # noqa: E402
from voice_robot_wake import ROBOT_WAKE as _ROBOT_WAKE  # noqa: E402


@pytest.fixture(autouse=True)
def _robot_wake_table(monkeypatch):
    """Правила ядра без таблицы - на вейках и владельцах тулов робота, как у хоста робота, который всегда передаёт
    их из профиля (ядро без профиля нейтрально, ADR-0167 §2.4, Ш1в)."""
    monkeypatch.setattr(_kn, "WAKE_WORDS_WITHOUT_PROFILE", _ROBOT_WAKE)
    monkeypatch.setattr(_ow, "OWNERS_WITHOUT_PROFILE", _ROBOT_OWNERS)
