"""Русские песни для заказов по имени: ``data/rtttl_ru.jsonl`` (#3609).

Архив рингтонов русских песен почти не знает: 24.12.2026 хор четырнадцать раз ответил «не нашёл ноты» — на «Маленькой
ёлочке холодно зимой», «Голубой вагон», «Кабы не было зимы». Песни лежат отдельным файлом, по строке на песню:

    {"names": ["Крылатые качели", "В юном месяце апреле"], "words": "…", "from": ["Приключения Электроника"],
     "artist": "Евгений Крылатов", "tags": ["movie", "kids"], "meter": "4/4", "notes": "d=4,o=5,b=145:c,a,a,g,…"}

* ``names`` — как песню называют; первое имя робот говорит вслух;
* ``words`` — что ещё говорят рядом с именем: строчку песни («Антошка, пойдём копать картошку»);
* ``from`` — фильм или мультфильм, как его называют; нет его — нет и поля;
* ``tags`` — к каким заказам песня подходит: ``christmas``, ``kids``, ``war``, ``folk``, ``movie``, ``tv`` (мультфильм);
  ``world`` — не русская («Утиные истории»);
* ``meter`` — размер нот, 4/4 или 3/4: по нему хор кладёт песню в такт (``gen.choir_notes.order_song``);
* ``notes`` — RTTTL с начала такта: затакт пишется паузой перед ним (``2p.,g,4e`` — «в» на четвёртой доле, «ле-» на
  первой), и сет ставит его на место.

Песня — такая же запись, как у архива (:func:`records`), но живёт она в памяти, а не в базе: слова русских названий не
попадают в словарь архива и не меняют разбор чужих заказов. Узнаёт песню указатель имён (:mod:`.ru_song_names`),
заказ любой из группы («новогоднюю песню») — :mod:`.ru_song_groups`, отдаёт — ``RtttlLibrary.get`` по точному ``name``.
"""

from __future__ import annotations

import json
from functools import lru_cache
from importlib.resources import files
from pathlib import Path
from typing import Any, Dict, Tuple

from .translit_ru import transliterate_ru

__all__ = ["SOURCE", "records", "slug", "songs"]

#: ``source`` записей этого файла: по нему они отличаются от архивных.
SOURCE = "rtttl_ru"
_FILE_NAME = "rtttl_ru.jsonl"


def _file() -> Any:
    """Ресурс пакета; не установлен — дерево исходников (как ``rtttl_library._default_archive``)."""
    try:
        resource = files("rob_box_mcp_tools.data").joinpath(_FILE_NAME)
        if resource.is_file():
            return resource
    except (ModuleNotFoundError, TypeError):
        pass
    return Path(__file__).resolve().parent.parent / "data" / _FILE_NAME


@lru_cache(maxsize=1)
def songs() -> Tuple[Dict[str, Any], ...]:
    """Песни файла, как записаны."""
    lines = _file().read_text(encoding="utf-8").splitlines()
    return tuple(json.loads(line) for line in lines if line.strip())


def slug(name: str) -> str:
    """Имя записи: «Чунга-Чанга» — ``chunga_changa``."""
    latin = transliterate_ru(name.lower())
    return "_".join("".join(ch if ch.isalnum() else " " for ch in latin).split())


def _record(song: Dict[str, Any]) -> Dict[str, Any]:
    """Запись архива; размер сказан и в заголовке нот (``m=4/4``): по нему хук сета знает, что пауза в начале — это место
    первой ноты в такте (``hook.from_rtttl`` ядра)."""
    title = song["names"][0]
    settings, notes = song["notes"].split(":", 1)
    return {"name": slug(title), "title": title, "artist": song["artist"], "source": SOURCE, "tags": song["tags"],
            "rtttl_name": title, "rtttl": f"{title}:{settings},m={song['meter']}:{notes}", "meter": song["meter"]}


def records() -> Dict[str, Dict[str, Any]]:
    """Песни записями архива: ``{name: запись}``."""
    return {record["name"]: record for record in map(_record, songs())}
