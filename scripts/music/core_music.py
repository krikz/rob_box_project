"""Пакет ``rob_box_music`` для офлайн-скриптов музыки (#4932, шаг 1): копии ядра в ``src/`` больше нет.

Код и данные пакета — из окружения: пин робота (``scripts/testing/install_dialog_core.sh``, так же в CI) или
чекаут ядра krikz/rob_box_dialog_core на пути: ``PYTHONPATH=<чекаут ядра>/src/rob_box_music`` (так правят ядро).
Таблицы данных (``data/*.json``) и тестовые наборы пакета пишутся и читаются только в чекауте ядра: запись в
site-packages пропала бы при следующей установке пина, а тестовых данных в установленном пакете нет.
"""

from __future__ import annotations

import pathlib
from typing import Optional

#: Подсказка в отказах: где взять чекаут и как его подключить.
HOW = "PYTHONPATH=<чекаут krikz/rob_box_dialog_core>/src/rob_box_music"


def package_dir() -> pathlib.Path:
    """Каталог импортированного пакета ``rob_box_music`` (установленного или из чекаута на ``PYTHONPATH``)."""
    import rob_box_music

    return pathlib.Path(rob_box_music.__file__).resolve().parent


def checkout_dir() -> Optional[pathlib.Path]:
    """``src/rob_box_music`` чекаута ядра, если пакет импортирован оттуда (рядом ``pytest.ini`` и ``test/``)."""
    root = package_dir().parent
    return root if (root / "pytest.ini").is_file() and (root / "test").is_dir() else None


def data_dir(write: bool = False) -> pathlib.Path:
    """``rob_box_music/data``; для записи — только чекаут ядра, иначе понятный отказ."""
    if write and checkout_dir() is None:
        raise SystemExit(f"таблицы rob_box_music пишутся в чекаут ядра, а пакет взят из {package_dir()}: {HOW}")
    return package_dir() / "data"


def test_data(name: str) -> pathlib.Path:
    """Файл тестовых данных пакета (``test/data/<name>``) — есть только в чекауте ядра."""
    root = checkout_dir()
    if root is None:
        raise SystemExit(f"{name}: тестовые данные rob_box_music есть только в чекауте ядра: {HOW}")
    return root / "test" / "data" / name
