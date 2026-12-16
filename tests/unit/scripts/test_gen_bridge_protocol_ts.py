"""Где генератор TS-зеркала моста берёт каталог (#4932): пакет ядра по пину, а не копия src/rob_box_core.

Пакет ядра здесь не ставится: ``importlib.metadata.distribution`` подменяется, сеть не нужна.
"""

import importlib.util
import sys
from importlib import metadata
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
GENERATOR = REPO / "tools" / "gen_bridge_protocol_ts.py"


@pytest.fixture(scope="module")
def generator():
    spec = importlib.util.spec_from_file_location("gen_bridge_protocol_ts_under_test", GENERATOR)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    yield module
    sys.modules.pop(spec.name, None)


class _FakeDistribution:
    def __init__(self, version: str, root: Path) -> None:
        self.version = version
        self._root = root

    def locate_file(self, relative: str) -> Path:
        return self._root / relative


def _installed(monkeypatch, version: str, root: Path) -> None:
    def distribution(name: str):
        assert name == "rob-box-dialog-core"
        return _FakeDistribution(version, root)

    monkeypatch.setattr(metadata, "distribution", distribution)


def test_pin_is_the_tag_from_the_voice_dockerfile(generator) -> None:
    pin = generator.core_pin()
    dockerfile = (REPO / "docker" / "sound" / "voice_assistant" / "Dockerfile").read_text(encoding="utf-8")
    assert pin.startswith("v")
    assert f"rob_box_dialog_core@{pin}" in dockerfile


def test_dockerfile_without_pin_is_an_error_not_a_guess(generator, tmp_path) -> None:
    dockerfile = tmp_path / "Dockerfile"
    dockerfile.write_text("FROM python:3.11\n", encoding="utf-8")
    with pytest.raises(generator.CatalogNotFound, match="пин"):
        generator.core_pin(dockerfile)


def test_catalog_comes_from_the_installed_package_of_the_pinned_version(generator, monkeypatch, tmp_path) -> None:
    catalog = tmp_path / "rob_box_core" / "bridge_protocol.py"
    catalog.parent.mkdir()
    catalog.write_text("COMMANDS = ()\n", encoding="utf-8")
    _installed(monkeypatch, "0.7.86", tmp_path)
    assert generator.installed_catalog_file("v0.7.86") == catalog


def test_package_of_another_version_is_refused(generator, monkeypatch, tmp_path) -> None:
    (tmp_path / "rob_box_core").mkdir()
    (tmp_path / "rob_box_core" / "bridge_protocol.py").write_text("", encoding="utf-8")
    _installed(monkeypatch, "0.7.80", tmp_path)
    with pytest.raises(generator.CatalogNotFound, match=r"0\.7\.80.*v0\.7\.86"):
        generator.installed_catalog_file("v0.7.86")


def test_missing_package_says_what_to_install(generator, monkeypatch) -> None:
    def distribution(name: str):
        raise metadata.PackageNotFoundError(name)

    monkeypatch.setattr(metadata, "distribution", distribution)
    with pytest.raises(generator.CatalogNotFound, match="install_dialog_core.sh"):
        generator.installed_catalog_file("v0.7.86")


def test_package_without_catalog_file_is_refused(generator, monkeypatch, tmp_path) -> None:
    _installed(monkeypatch, "0.7.86", tmp_path)
    with pytest.raises(generator.CatalogNotFound, match="bridge_protocol.py"):
        generator.installed_catalog_file("v0.7.86")


def test_check_without_core_package_fails_with_code_2(generator, monkeypatch, capsys) -> None:
    def distribution(name: str):
        raise metadata.PackageNotFoundError(name)

    monkeypatch.setattr(metadata, "distribution", distribution)
    assert generator.main(["--check"]) == 2
    assert "install_dialog_core.sh" in capsys.readouterr().err


def test_generated_mirror_names_the_pinned_package_not_the_copy(generator) -> None:
    mirror = (REPO / "src" / "rob_box_quest" / "webxr_client" / "src" / "wire" / "protocol_generated.ts").read_text(
        encoding="utf-8"
    )
    assert generator.HEADER.rstrip() in mirror
    assert "src/rob_box_core/rob_box_core/bridge_protocol.py" not in mirror
    assert "rob-box-dialog-core" in mirror
