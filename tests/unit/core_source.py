"""Исходники ядра диалога для сверок тестов tests/unit с кодом робота (#4932).

Робот говорит пакетом ядра по пину Dockerfile голоса (``rob-box-dialog-core``). Копии
``src/rob_box_{llm,harness,dialog,dialog_host,music}`` в монорепо нет (#4932); ``src/rob_box_core`` пока остаётся
для образов Main. Тест, который сверяет что-то с исходником ядра (фразы, маркеры журнала, константы), берёт файл из
поставленного пакета; без пакета - путь в чекауте (для удалённой копии чтение упадёт с понятным путём). Файлы робота -
всегда из чекаута.

Импорт из любого теста каталога: ``from tests.unit.core_source import core_source`` (корень репо в ``sys.path``
кладёт сам pytest, собирая ``tests/unit/conftest.py`` пакета ``tests.unit``).
"""

from __future__ import annotations

import importlib.util
from pathlib import Path
from typing import Union

REPO_ROOT = Path(__file__).resolve().parents[2]

#: Пакеты ядра (pyproject.toml krikz/rob_box_dialog_core). Из rob_box_mcp_tools в ядре - поштучные модули, а пакет
#: робота остаётся в монорепо: его файлы - из чекаута.
CORE_PACKAGES = frozenset(
    {"rob_box_core", "rob_box_llm", "rob_box_harness", "rob_box_dialog", "rob_box_dialog_host", "rob_box_music"}
)


def core_source(rel: Union[str, Path]) -> Path:
    """Путь от корня репо (``src/rob_box_dialog/rob_box_dialog/knowledge.py``) → файл или каталог.

    Код пакета ядра (``src/<пакет>/<пакет>/...``) - из поставленного пакета, если он стоит (``find_spec``, без
    импорта); иначе, и для любого другого пути, - ``REPO_ROOT / rel``.
    """
    parts = Path(rel).parts
    if len(parts) >= 3 and parts[0] == "src" and parts[1] in CORE_PACKAGES and parts[2] == parts[1]:
        spec = importlib.util.find_spec(parts[1])
        locations = list(spec.submodule_search_locations or []) if spec else []
        for location in locations:
            candidate = Path(location).joinpath(*parts[3:])
            if candidate.exists():
                return candidate
    return REPO_ROOT / rel
