"""Тесты rob_box_mcp_tools идут на ядре из пакета пина, а не на копии src/ (#4932).

Образ голоса ставит ``rob-box-dialog-core`` по пину (docker/sound/voice_assistant/Dockerfile), CI — тем же тегом
(scripts/testing/install_dialog_core.sh). conftest пакета раньше всегда вставлял копию ядра из ``src/`` первой в
``sys.path``: тесты шли на копии и в CI, хотя пакет пина стоял (находка ``vector`` на #5966, 16.12.2026: ``KeyError:
motion.rejected.localization_guard`` при ядре 0.7.87 в окружении). Теперь копия — запасной путь только для окружения
без пакета.
"""

import importlib
from importlib import metadata
from pathlib import Path

import pytest

CORE_DISTRIBUTION = "rob-box-dialog-core"
CORE_PACKAGES = ("rob_box_core", "rob_box_dialog", "rob_box_dialog_host", "rob_box_harness", "rob_box_llm")


@pytest.mark.parametrize("package", CORE_PACKAGES)
def test_core_package_is_imported_from_the_pin_when_it_is_installed(package: str) -> None:
    try:
        distribution = metadata.distribution(CORE_DISTRIBUTION)
    except metadata.PackageNotFoundError:
        pytest.skip(f"{CORE_DISTRIBUTION} в окружении нет (dev-машина): тесты идут на копии ядра из src/")
    module = importlib.import_module(package)

    expected = Path(str(distribution.locate_file(f"{package}/__init__.py"))).resolve()
    assert Path(module.__file__).resolve() == expected, (
        f"{package} импортирован из {module.__file__}, а не из пакета {CORE_DISTRIBUTION} "
        f"{distribution.version} ({expected})"
    )
