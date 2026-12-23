"""Файл слоя карты: Предметы одной карты в JSON (ADR-0169 §5, #4369).

По файлу на карту: координаты верны только в кадре той карты, по которой сняты. Узнаём её, как раскладка меток потолка, —
по штампу первого узла: пересняли под тем же именем — файл уже другой, а вернули прежнюю карту — вернулся и её слой.
"""

from __future__ import annotations

import json
from dataclasses import asdict
from pathlib import Path
from typing import Any, Callable, Dict, Iterable, Tuple

from rob_box_perception.active_map import MapId, map_name_for
from rob_box_perception.map_layer.model import MapItem, Pose
from rob_box_perception.utils.atomic_file import write_atomically

VERSION = 1


def layer_path(root: Path, map_id: MapId) -> Path:
    """Файл слоя этой карты: ``<имя>.<штамп первого узла, мс>.json``."""
    return root / f"{map_name_for(map_id.db)}.{round(map_id.first_node * 1000)}.json"


def save(path: Path, items: Iterable[MapItem]) -> None:
    """Записать слой целиком; диск не дал — ``OSError``, на месте прежний файл."""
    body = {"v": VERSION, "items": [asdict(item) for item in items]}
    write_atomically(path, json.dumps(body, ensure_ascii=False, indent=1).encode("utf-8"))


def load(path: Path, log: Callable[[str, str], None]) -> Tuple[MapItem, ...]:
    """Предметы из файла; файла нет — пусто. Не разобрали — откладываем его в ``.broken`` и тоже начинаем с пустого."""
    try:
        data = path.read_bytes()
    except FileNotFoundError:
        return ()
    try:
        body = json.loads(data)
        if body["v"] != VERSION:
            raise ValueError(f"версия {body['v']}, а нужна {VERSION}")
        return tuple(map(_item, body["items"]))
    except (KeyError, TypeError, ValueError) as error:
        broken = path.with_suffix(".broken")
        path.replace(broken)
        log("error", f"слой карты {path.name} не разобран ({error!r}): отложен в {broken.name}, начинаю пустой")
        return ()


def _item(body: Dict[str, Any]) -> MapItem:
    return MapItem(**{**body, "seen_from": tuple(Pose(**pose) for pose in body["seen_from"])})
