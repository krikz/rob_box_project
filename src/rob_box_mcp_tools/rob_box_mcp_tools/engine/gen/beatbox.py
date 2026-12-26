"""Битбокс (#5542): исполнитель. Номер и петлю под рэп робот поёт себе сам, без сети и денег, дальше играет с диска.

Рисунки и ноты раскладывает ядро (``rob_box_music.arrange.beatbox``), поёт и сводит тот же дочерний процесс, что и хор
(:mod:`.choir_render`). Готовое — записи библиотеки генераций двух видов: номера (:data:`KIND`) и петли
(:data:`LOOP_KIND`), первый тег после вида — стиль.
"""

from __future__ import annotations

import shutil
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Tuple

from .audio import LOOP_KIND, SERVER_WAV
from .choir import ChoirMaker

KIND = "beatbox"  # ``generated_tracks.kind`` номера, первый тег записи и ``pending`` ответа тула
VERSION = 1  # рисунки или сведение изменились на слух — прибавить: прежние записи больше не берутся
_VERSION_MARK = f":v{VERSION}"
#: Стиль ядра → как он зовётся у робота.
TITLES: Mapping[str, str] = {"groove": "Качающий битбокс", "house": "Бутсы и кошки", "fast": "Быстрый битбокс"}
#: Стиль петли под рэп: строка рэпа робота ложится в такт хип-хопа, а не хауса.
LOOP_STYLE = "groove"
LOOP_TITLE = "Битбокс под рэп"


@dataclass(frozen=True)
class BeatPiece:
    """Что спеть: стиль, зерно случая и сколько секунд; ``loop`` — петля под рэп вместо номера. Поля — те, что ждёт
    :class:`.choir.ChoirMaker` от песни."""

    style: str
    seed: int
    seconds: Optional[float] = None
    loop: bool = False
    work = ""
    lyrics = ""
    theme = ()

    @property
    def title(self) -> str:
        return LOOP_TITLE if self.loop else TITLES.get(self.style, "Битбокс")

    @property
    def track_title(self) -> str:
        return self.title

    @property
    def names(self) -> Tuple[str, ...]:
        return (self.style,)

    @property
    def source_id(self) -> str:
        return f"{self.style}:{self.seed}" + (f":{self.seconds:g}" if self.seconds else "")

    @property
    def request_key(self) -> str:
        return f"{LOOP_KIND if self.loop else KIND}:{self.source_id}{_VERSION_MARK}"

    def order(self, out: Path) -> Dict[str, Any]:
        """Заказ для :mod:`.choir_render`; петле — ещё и wav деки рядом с mp3."""
        asked: Dict[str, Any] = {"style": self.style, "seed": self.seed, "loop": self.loop}
        if self.seconds:
            asked["seconds"] = self.seconds
        return {"title": self.title, "out": str(out), "beatbox": asked,
                **({"wav": str(out.with_name(SERVER_WAV))} if self.loop else {})}


class BeatMaker(ChoirMaker):
    """Номера битбокса."""

    kind = KIND
    version_mark = _VERSION_MARK


class LoopMaker(BeatMaker):
    """Петли под рэп: рядом с mp3 лежит wav деки — в нём такты ровно, и повтор стоит встык."""

    kind = LOOP_KIND

    def keep(self, folder: Path, mp3: Path) -> None:
        shutil.copyfile(folder / SERVER_WAV, mp3.with_name(SERVER_WAV))


__all__ = ["BeatMaker", "BeatPiece", "KIND", "LOOP_KIND", "LOOP_STYLE", "LoopMaker", "TITLES", "VERSION"]
