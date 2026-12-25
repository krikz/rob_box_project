"""Снимки Предметов: какими робот увидел их вблизи (ADR-0169 §5, #4369).

По файлу на Предмет, в папке рядом с файлом слоя той же карты: ``home.1797957123500.json`` — слой,
``home.1797957123500/<id>.jpg`` — снимки.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Callable, NamedTuple, Optional

from rob_box_perception.map_layer import naming
from rob_box_perception.map_layer.model import MapItem
from rob_box_perception.utils.atomic_file import write_atomically


class Photo(NamedTuple):
    """Снимок Предмета — поля ответа ``MapItemPhoto.srv``."""

    ok: bool
    #: Снимка нет — почему, готовой фразой человеку.
    message: str = ""
    jpeg: bytes = b""


class Album:
    """Снимки Предметов одной карты. Диск не дал — слой живёт и без них, ошибка идёт в журнал.

    ``layer_file`` — файл слоя этой карты; карта неизвестна — ``None``, и снимков нет.
    """

    def __init__(self, layer_file: Optional[Path], log: Callable[[str, str], None]) -> None:
        self._folder = None if layer_file is None else layer_file.with_suffix("")
        self._log = log

    def show(self, item: Optional[MapItem]) -> Photo:
        """Снимок — человеку, а нет его — почему. ``None`` — нет и самого Предмета."""
        if item is None:
            return Photo(False, "Такого предмета на карте уже нет")
        jpeg = self._on_disk(_load, item.item_id)
        if jpeg:
            return Photo(True, jpeg=jpeg)
        if naming.is_described(item.portrait):
            return Photo(False, "Снимка нет: предмет я описал, но снимок не сохранился")
        return Photo(False, "Снимка нет: вблизи я этот предмет ещё не рассмотрел")

    def save(self, item_id: str, jpeg: bytes) -> None:
        """Записать снимок Предмета, прежний заменить."""
        self._on_disk(_save, item_id, jpeg)

    def merge(self, kept_id: str, extra_id: str) -> None:
        """Два Предмета оказались одним: остаётся его собственный снимок, а нет своего — снимок второго."""
        self._on_disk(_merge, kept_id, extra_id)

    def _on_disk(self, action: Callable[..., Any], *args: Any) -> Any:
        if self._folder is None:
            return None
        try:
            return action(self._folder, *args)
        except OSError as error:
            self._log("error", f"снимки предметов: {error}")
            return None


def _file(folder: Path, item_id: str) -> Path:
    return folder / f"{item_id}.jpg"


def _load(folder: Path, item_id: str) -> bytes:
    try:
        return _file(folder, item_id).read_bytes()
    except FileNotFoundError:
        return b""


def _save(folder: Path, item_id: str, jpeg: bytes) -> None:
    write_atomically(_file(folder, item_id), jpeg)


def _merge(folder: Path, kept_id: str, extra_id: str) -> None:
    kept, extra = _file(folder, kept_id), _file(folder, extra_id)
    if kept.exists():
        extra.unlink(missing_ok=True)
    elif extra.exists():
        extra.replace(kept)
