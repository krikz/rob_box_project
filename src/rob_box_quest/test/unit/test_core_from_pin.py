"""Тесты консоли идут на ядре из пакета пина, а не на копии src/rob_box_core (#4932).

Образ quest ставит ``rob-box-dialog-core`` по пину (docker/site/quest/Dockerfile), CI — тем же тегом
(scripts/testing/install_dialog_core.sh). conftest каталога раньше всегда вставлял копию ``src/rob_box_core`` первой в
``sys.path``: тесты консоли шли на копии и в CI, хотя пакет пина стоял. Копии в монорепо больше нет (#4932): без
пакета ядро не найдётся вовсе, на dev-машине его ставит тот же скрипт.
"""

from importlib import metadata
from pathlib import Path

import pytest

CORE_DISTRIBUTION = "rob-box-dialog-core"


def test_rob_box_core_is_imported_from_the_pinned_package_when_it_is_installed() -> None:
    try:
        distribution = metadata.distribution(CORE_DISTRIBUTION)
    except metadata.PackageNotFoundError:
        pytest.skip(f"{CORE_DISTRIBUTION} в окружении нет: поставь scripts/testing/install_dialog_core.sh")
    import rob_box_core

    expected = Path(str(distribution.locate_file("rob_box_core/__init__.py"))).resolve()
    assert Path(rob_box_core.__file__).resolve() == expected, (
        f"rob_box_core импортирован из {rob_box_core.__file__}, а не из пакета {CORE_DISTRIBUTION} "
        f"{distribution.version} ({expected})"
    )
