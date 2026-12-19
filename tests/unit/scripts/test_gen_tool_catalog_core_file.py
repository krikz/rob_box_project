"""Генератор каталога тулов читает модули ядра из копии, а без неё - из пакета пина (#4932 шаг 3).

``tools/gen_tool_catalog.py`` берёт из ядра диалога словари для схем тулов (``KNOWN_ANIMATIONS`` - enum
``play_animation``/``speak_text``, схема лица, ``GEN_KINDS``, предложение Химеры). Пока копия ``src/<пакет>/<пакет>``
(= тег пина) есть - из неё: каталог не зависит от того, какое ядро стоит у разработчика. Копия уйдёт - из поставленного
пакета ``rob-box-dialog-core``, и только той версии, что в пине Dockerfile голоса: иначе каталог разошёлся бы с CI.
"""

from __future__ import annotations

import importlib.util
from importlib import metadata
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
GENERATOR = REPO / "tools" / "gen_tool_catalog.py"


@pytest.fixture(scope="module")
def gen():
    spec = importlib.util.spec_from_file_location("_gen_tool_catalog_core_file", GENERATOR)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class _Distribution:
    def __init__(self, root: Path, version: str) -> None:
        self.root, self.version = root, version

    def locate_file(self, relative) -> Path:
        return self.root / relative


def _no_copy(gen, monkeypatch, tmp_path: Path, pin: str = "0.7.95") -> Path:
    dockerfile = tmp_path / "docker" / "sound" / "voice_assistant" / "Dockerfile"
    dockerfile.parent.mkdir(parents=True)
    dockerfile.write_text(f'RUN pip install "rob-box-dialog-core @ git+https://github.com/krikz/rob_box_dialog_core@v{pin}"\n')
    monkeypatch.setattr(gen, "REPO_ROOT", tmp_path)
    monkeypatch.setattr(gen, "CORE_PIN_DOCKERFILE", dockerfile)
    site = tmp_path / "site-packages"
    (site / "rob_box_dialog").mkdir(parents=True)
    (site / "rob_box_dialog" / "knowledge.py").write_text("KNOWN_ANIMATIONS = ()\n")
    return site


def test_the_copy_comes_first_while_it_exists(gen):
    copy = REPO / "src" / "rob_box_dialog" / "rob_box_dialog" / "knowledge.py"
    if not copy.exists():
        pytest.skip("копии ядра в чекауте уже нет")
    assert gen.core_file("rob_box_dialog", "knowledge.py") == copy


def test_without_the_copy_the_pinned_package_is_read(gen, monkeypatch, tmp_path):
    site = _no_copy(gen, monkeypatch, tmp_path)
    monkeypatch.setattr(metadata, "distribution", lambda name: _Distribution(site, "0.7.95"))

    assert gen.core_file("rob_box_dialog", "knowledge.py") == site / "rob_box_dialog" / "knowledge.py"


def test_another_core_version_is_refused(gen, monkeypatch, tmp_path):
    site = _no_copy(gen, monkeypatch, tmp_path)
    monkeypatch.setattr(metadata, "distribution", lambda name: _Distribution(site, "0.7.80"))

    with pytest.raises(gen.ToolSourceError, match=r"0\.7\.80.*0\.7\.95"):
        gen.core_file("rob_box_dialog", "knowledge.py")


def test_no_copy_and_no_package_names_the_fix(gen, monkeypatch, tmp_path):
    _no_copy(gen, monkeypatch, tmp_path)

    def missing(name):
        raise metadata.PackageNotFoundError(name)

    monkeypatch.setattr(metadata, "distribution", missing)
    with pytest.raises(gen.ToolSourceError, match="install_dialog_core.sh"):
        gen.core_file("rob_box_dialog", "knowledge.py")
