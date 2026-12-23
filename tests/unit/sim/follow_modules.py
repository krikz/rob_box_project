"""Модули стенда слежения (#6080) вместе с расчётом цели тула ``follow_person`` - из чекаута.

tests/unit идёт на пакете ядра диалога (#4932), а он тоже ставит ``rob_box_mcp_tools`` - без ``core/``. Кто импортирован
первым, тот и остаётся в ``sys.modules``. Поэтому пакет робота подставлен только на время импорта: остальные тесты
каталога видят тот же ``rob_box_mcp_tools``, что и без стенда.
"""

from __future__ import annotations

import sys
from pathlib import Path

PACKAGE = "rob_box_mcp_tools"
SOURCE = str(Path(__file__).resolve().parents[3] / "src" / PACKAGE)


def _loaded() -> list[str]:
    return [name for name in sys.modules if name.partition(".")[0] == PACKAGE]


_others = {name: sys.modules.pop(name) for name in _loaded()}
sys.path.insert(0, SOURCE)
try:
    from rob_box_mcp_tools.core import approach, follow  # noqa: F401
    from rob_box_sim import follow_bench, follow_scene  # noqa: F401
finally:
    sys.path.remove(SOURCE)
    for _name in _loaded():
        del sys.modules[_name]
    sys.modules.update(_others)
