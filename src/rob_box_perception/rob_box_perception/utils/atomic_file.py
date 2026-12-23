"""Запись файла целиком или никак: плата теряет питание в любой момент, а половины файла под его именем не бывает."""

from __future__ import annotations

import os
from pathlib import Path


def write_atomically(path: Path, data: bytes) -> None:
    """Записать рядом, дождаться диска и подменить. Папку создаёт, если её нет."""
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    with open(temporary, "wb") as handle:
        handle.write(data)
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(temporary, path)
