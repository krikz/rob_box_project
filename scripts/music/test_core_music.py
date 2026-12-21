"""Помощник ``core_music`` (#4932, шаг 1): откуда офлайн-скрипты музыки берут ``rob_box_music`` без копии ядра.

``python -m pytest scripts/music/test_core_music.py -v`` — нужен пакет ``rob_box_music`` (пин или чекаут ядра).
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

import core_music  # noqa: E402

pytest.importorskip("rob_box_music")


def _fake_package(root: Path, checkout: bool) -> Path:
    package = root / "src" / "rob_box_music" / "rob_box_music"
    (package / "data").mkdir(parents=True)
    (package / "__init__.py").write_text("", encoding="utf-8")
    if checkout:
        (package.parent / "pytest.ini").write_text("[pytest]\n", encoding="utf-8")
        (package.parent / "test" / "data").mkdir(parents=True)
    return package


def test_installed_package_is_not_a_checkout_and_refuses_writes(tmp_path, monkeypatch):
    package = _fake_package(tmp_path, checkout=False)
    monkeypatch.setattr(core_music, "package_dir", lambda: package)
    assert core_music.checkout_dir() is None
    assert core_music.data_dir() == package / "data"
    with pytest.raises(SystemExit, match="чекаут ядра"):
        core_music.data_dir(write=True)
    with pytest.raises(SystemExit, match="music_requests.yaml"):
        core_music.test_data("music_requests.yaml")


def test_core_checkout_on_the_path_is_writable(tmp_path, monkeypatch):
    package = _fake_package(tmp_path, checkout=True)
    monkeypatch.setattr(core_music, "package_dir", lambda: package)
    assert core_music.checkout_dir() == package.parent
    assert core_music.data_dir(write=True) == package / "data"
    assert core_music.test_data("x.yaml") == package.parent / "test" / "data" / "x.yaml"


def test_scripts_no_longer_reach_for_the_core_copy_in_src():
    """Ни один офлайн-скрипт музыки не кладёт ``src/rob_box_music`` в ``sys.path``: копия ядра уходит (#4932)."""
    here = Path(__file__).resolve()
    needles = ('"src" / "rob_box_music"', '"src", "rob_box_music"')
    offenders = [p for p in here.parent.rglob("*.py")
                 if p != here and any(n in p.read_text(encoding="utf-8") for n in needles)]
    assert offenders == []
