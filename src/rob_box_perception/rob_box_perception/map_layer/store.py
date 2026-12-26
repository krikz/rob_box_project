"""Файл слоя карты: Предметы и надписи одной карты в JSON (ADR-0169 §5, #4369, #7302).

По файлу на карту: координаты верны только в кадре той карты, по которой сняты. Узнаём её, как раскладка меток потолка,
— по штампу первого узла: пересняли под тем же именем — файл уже другой, а вернули прежнюю карту — вернулся и её слой.
"""

from __future__ import annotations

import json
from dataclasses import asdict
from pathlib import Path
from typing import Callable, Iterable, NamedTuple, Tuple

from rob_box_perception.active_map import MapId, map_name_for
from rob_box_perception.map_layer.model import MapItem, item_from
from rob_box_perception.map_layer.signs import Sign, sign_from
from rob_box_perception.utils.atomic_file import write_atomically

VERSION = 1


class Stored(NamedTuple):
    """Что лежит в файле слоя. Записан до надписей — их в нём нет."""

    items: Tuple[MapItem, ...] = ()
    signs: Tuple[Sign, ...] = ()


def layer_path(root: Path, map_id: MapId) -> Path:
    """Файл слоя этой карты: ``<имя>.<штамп первого узла, мс>.json``."""
    return root / f"{map_name_for(map_id.db)}.{round(map_id.first_node * 1000)}.json"


def save(path: Path, items: Iterable[MapItem], signs: Iterable[Sign] = ()) -> None:
    """Записать слой целиком; диск не дал — ``OSError``, на месте прежний файл."""
    body = {"v": VERSION, "items": [asdict(item) for item in items], "signs": [asdict(sign) for sign in signs]}
    write_atomically(path, json.dumps(body, ensure_ascii=False, indent=1).encode("utf-8"))


def load(path: Path, log: Callable[[str, str], None]) -> Stored:
    """Слой из файла; файла нет — пусто. Не разобрали — откладываем его в ``.broken`` и тоже начинаем с пустого."""
    try:
        data = path.read_bytes()
    except FileNotFoundError:
        return Stored()
    try:
        body = json.loads(data)
        if body["v"] != VERSION:
            raise ValueError(f"версия {body['v']}, а нужна {VERSION}")
        return Stored(tuple(map(item_from, body["items"])), tuple(map(sign_from, body.get("signs", ()))))
    except (AttributeError, KeyError, TypeError, ValueError) as error:
        broken = path.with_suffix(".broken")
        path.replace(broken)
        log("error", f"слой карты {path.name} не разобран ({error!r}): отложен в {broken.name}, начинаю пустой")
        return Stored()
