"""О каком Предмете говорит человек: «этот диван» — тот, что перед камерой (ADR-0169 §3, #4369)."""

from __future__ import annotations

import math
from collections import Counter
from typing import Iterable, Optional, Sequence, Tuple

from rob_box_nav_common.map_item_words import item_word
from rob_box_perception.map_layer import matching
from rob_box_perception.map_layer.model import GONE, MapFrame, MapItem, MapObservation, Pose, wrap
from rob_box_perception.map_layer.params import MapLayerParams


def item_in_front(
    frames: Iterable[MapFrame], items: Sequence[MapItem], class_name: str, params: MapLayerParams
) -> Tuple[Optional[MapItem], str]:
    """Предмет перед камерой, кандидат тоже, и пусто — либо ``None`` и готовая фраза, почему не скажешь.

    ``frames`` — последние кадры, свежие первыми: каждый голосует за то, что ближе к оси камеры. ``class_name`` — какой
    вещь назвал человек; пусто — просто «это».
    """
    votes = Counter(_seen_in(frame, items, class_name, params) for frame in frames)
    del votes[("", "")]
    if not votes:
        what = f": {item_word(class_name)}" if class_name else " ничего из того, что отмечаю на карте"
        return None, f"Не вижу перед собой{what}"
    # Голосов поровну — верим кадру свежее.
    (seen_class, item_id), _ = votes.most_common(1)[0]
    if not item_id:
        return None, f"Вижу, но на карте ещё не отметил: {item_word(seen_class)}"
    return next(item for item in items if item.item_id == item_id), ""


def _seen_in(frame: MapFrame, items: Sequence[MapItem], class_name: str, params: MapLayerParams) -> Tuple[str, str]:
    """Класс вещи перед камерой и id её Предмета. На карте её нет — пустой id, не видно ничего — и класс пуст."""
    whole, partial = matching.whole_and_partial(frame.observations, params)
    fits = [obs for obs in (*whole, *partial) if class_name in ("", obs.class_name)]
    if not fits:
        return "", ""
    seen = min(fits, key=lambda obs: (_off_axis(obs, frame.camera), obs.distance_m))
    is_item = matching.may_be_part if seen in partial else _is_same
    found = [item for item in items if item.state != GONE and is_item(item, seen, params)]
    nearest = min(found, key=lambda item: math.hypot(item.x - seen.x, item.y - seen.y), default=None)
    return seen.class_name, nearest.item_id if nearest is not None else ""


def _is_same(item: MapItem, seen: MapObservation, params: MapLayerParams) -> bool:
    return matching.distance(item, seen, params) is not None


def _off_axis(seen: MapObservation, camera: Pose) -> float:
    """Угол от оси камеры до края вещи, рад; ось проходит через неё — ноль."""
    bearing = wrap(math.atan2(seen.y - camera.y, seen.x - camera.x) - camera.yaw)
    return max(0.0, abs(bearing) - math.atan2(seen.extent_m / 2.0, seen.distance_m))
