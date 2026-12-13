"""Тесты ядра диалога без ROS: пакеты импортируются прямо из src.

Путь к пакетам даёт каталог, а не соседний файл: каждый файл собирается и один
(``pytest tests/unit/dialog/<файл>``), в каком бы порядке pytest ни обходил каталог.
"""

import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
for _package in ("rob_box_core", "rob_box_dialog"):
    _path = str(REPO_ROOT / "src" / _package)
    if _path not in sys.path:
        sys.path.insert(0, _path)
