"""``rob_box_mcp_tools`` робота из чекаута - только на время импорта.

tests/unit идёт на пакете ядра диалога (#4932), а он тоже ставит ``rob_box_mcp_tools`` - без ``core/``. Кто импортирован
первым, тот и остаётся в ``sys.modules``. Поэтому остальные тесты каталога видят тот же пакет, что и без стенда.
"""

from __future__ import annotations

import sys
from contextlib import contextmanager
from pathlib import Path
from typing import Iterator

PACKAGE = "rob_box_mcp_tools"
SOURCE = str(Path(__file__).resolve().parents[3] / "src" / PACKAGE)


def _loaded() -> list[str]:
    return [name for name in sys.modules if name.partition(".")[0] == PACKAGE]


@contextmanager
def robot_tools() -> Iterator[None]:
    others = {name: sys.modules.pop(name) for name in _loaded()}
    sys.path.insert(0, SOURCE)
    try:
        yield
    finally:
        sys.path.remove(SOURCE)
        for name in _loaded():
            del sys.modules[name]
        sys.modules.update(others)
